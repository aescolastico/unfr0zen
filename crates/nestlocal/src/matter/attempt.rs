//! A pairing the user started from the settings menu, followed until it ends:
//! a new controller committed, its provisional credentials rolled back, the
//! window closing or timing out, or the user cancelling.

use std::time::{Duration, Instant};

use rs_matter::sc::pase::CommWindowState;

/// How long a window the menu opens stays open.
pub const TIMEOUT: Duration = Duration::from_secs(10 * 60);

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Outcome {
    Paired,
    Failed,
    TimedOut,
    Cancelled,
}

impl Outcome {
    /// Finish only the local window this attempt could own. Successful
    /// commissioning already closed its window; a controller may have opened
    /// another for sharing before the menu observes that success.
    pub fn finish(
        self,
        matter: &rs_matter::Matter<'_>,
        revoke: impl FnOnce() -> Result<(), rs_matter::error::Error>,
    ) -> Result<(), rs_matter::error::Error> {
        if self != Outcome::Paired && matches!(matter.comm_window_state(), CommWindowState::Open { opener: None }) {
            revoke()?;
        }
        Ok(())
    }

    /// The settings menu's status line once the attempt has ended.
    pub fn status(self) -> &'static str {
        match self {
            Outcome::Paired => "Paired. New controller added.",
            Outcome::Failed => "Pairing failed. Enable pairing to try again.",
            Outcome::TimedOut => "Pairing timed out. Enable pairing to try again.",
            Outcome::Cancelled => "Pairing cancelled.",
        }
    }
}

/// A controller's sharing code belongs to its window, independently of the
/// last local attempt and the thermostat's original setup code.
pub fn status(window: CommWindowState, local_attempt: bool, outcome: Option<Outcome>, paired: bool) -> &'static str {
    if matches!(window, CommWindowState::Open { opener: Some(_) }) {
        // The native UI uses the Paired prefix to leave the original QR page.
        "Paired. Sharing open; use the code from your controller."
    } else if let (false, Some(outcome)) = (local_attempt, outcome) {
        outcome.status()
    } else if matches!(window, CommWindowState::Closed) {
        if paired {
            "Paired. Enable pairing to replace the controller."
        } else {
            "Ready to pair."
        }
    } else if paired {
        "Pairing open. Already paired; scan to replace the controller."
    } else {
        "Pairing open. Scan in your Matter app."
    }
}

/// What Matter looks like at one tick of the loop.
pub struct Seen<'a> {
    /// A commissioning window is open.
    pub open: bool,
    /// The fail-safe is armed or an exchange is under way.
    pub busy: bool,
    /// The fail-safe is armed: a commissioner is still pairing.
    pub armed: bool,
    /// Every fabric, its credentials committed or not yet.
    pub fabrics: &'a [u8],
    /// The fabrics whose credentials are committed.
    pub committed: &'a [u8],
}

pub struct Attempt {
    started: Instant,
    before: Vec<u8>,
    added: bool,
}

impl Attempt {
    pub fn new(now: Instant, committed: &[u8]) -> Self {
        Attempt { started: now, before: committed.to_vec(), added: false }
    }

    /// The outcome, once there is one. rs-matter commits a fabric only on
    /// CommissioningComplete and closes the window then, so a new committed
    /// fabric is the one success. A provisional fabric disappearing after
    /// the fail-safe disarms is a failure. Bluetooth connections and PASE
    /// sessions may come and go during discovery and retries, so their
    /// absence does not end an open commissioning window.
    pub fn step(&mut self, now: Instant, seen: &Seen, cancel: bool) -> Option<Outcome> {
        if seen.committed.iter().any(|index| !self.before.contains(index)) {
            return Some(Outcome::Paired);
        }
        if cancel {
            return Some(Outcome::Cancelled);
        }
        let added = seen.fabrics.iter().any(|index| !self.before.contains(index));
        let rolled_back = self.added && !added;
        self.added |= added;
        if rolled_back && !seen.busy {
            return Some(Outcome::Failed);
        }
        let elapsed = now.saturating_duration_since(self.started);
        if !seen.open && !seen.busy {
            return Some(if elapsed + Duration::from_secs(2) >= TIMEOUT { Outcome::TimedOut } else { Outcome::Failed });
        }
        (elapsed >= TIMEOUT + Duration::from_secs(5) && !seen.armed).then_some(Outcome::TimedOut)
    }
}

#[cfg(test)]
pub(super) mod tests {
    use super::*;

    struct Notify;
    impl rs_matter::dm::AttrChangeNotifier for Notify {
        fn notify_attr_changed(&self, _: u16, _: u32, _: u32) {}
        fn notify_cluster_changed(&self, _: u16, _: u32) {}
        fn notify_endpoint_changed(&self, _: u16) {}
        fn notify_all_changed(&self) {}
    }

    fn credentials() -> rs_matter::BasicCommData {
        use rs_matter::sc::pase::{Spake2pVerifierPassword, Spake2pVerifierPasswordRef};
        rs_matter::BasicCommData {
            password: Spake2pVerifierPassword::new_from_ref(Spake2pVerifierPasswordRef::new(
                &20202021u32.to_le_bytes(),
            )),
            discriminator: 3840,
        }
    }

    fn seen(open: bool, busy: bool, committed: &[u8]) -> Seen<'_> {
        Seen { open, busy, armed: false, fabrics: committed, committed }
    }

    /// Exercise the actual administrator handler on a CASE session. The
    /// supplied discriminator selects an enhanced window; None opens basic.
    pub(in crate::matter) fn open_shared_window(
        matter: &rs_matter::Matter<'_>,
        kv: impl rs_matter::persist::KvBlobStoreAccess,
        fabric: std::num::NonZeroU8,
        discriminator: Option<u16>,
    ) -> rs_matter::sc::pase::CommWindowOpener {
        use rs_matter::crypto::default_crypto;
        use rs_matter::dm::clusters::adm_comm::{AdminCommHandler, ClusterHandler as _};
        use rs_matter::dm::devices::test::DAC_PRIVKEY;
        use rs_matter::dm::{Async, CmdDetails, Dataver, Node};
        use rs_matter::im::invoker::HandlerInvoker;
        use rs_matter::im::{InteractionModel, InteractionModelState};
        use rs_matter::sc::pase::CommWindowOpener;
        use rs_matter::tlv::{TLVElement, TLVTag, TLVWrite};
        use rs_matter::transport::exchange::Exchange;
        use rs_matter::transport::network::Address;
        use rs_matter::transport::session::{ReservedSession, SessionMode};
        use rs_matter::transport::MatterBuffers;
        use rs_matter::utils::storage::WriteBuf;

        let crypto = default_crypto(rand::rng(), DAC_PRIVKEY);
        let mut session = ReservedSession::reserve_now(matter.transport(), &crypto).unwrap();
        session
            .update(
                1,
                2,
                1,
                1,
                Address::new(),
                SessionMode::Case { fab_idx: fabric, cat_ids: Default::default() },
                None,
                None,
                None,
                None,
            )
            .unwrap();
        session.complete();
        let (session_id, vendor_id) = matter.with_state(|state| {
            (state.sessions.iter().last().unwrap().id(), state.fabrics.get(fabric).unwrap().vendor_id())
        });
        let opener = CommWindowOpener { fab_idx: fabric, vendor_id };
        let mut exchange = Exchange::initiate_for_session(matter.transport(), &crypto, session_id).unwrap();
        let buffers: MatterBuffers = MatterBuffers::new();
        let state: InteractionModelState = InteractionModelState::new();
        let endpoints = [rs_matter::dm::Endpoint::new(0, &[], &[AdminCommHandler::CLUSTER])];
        let im = InteractionModel::new(
            matter,
            &crypto,
            &buffers,
            (Node::new(&endpoints), Async(AdminCommHandler::new(Dataver::new(0), matter).adapt())),
            kv,
            &state,
        );
        let mut request = [0; 160];
        let mut data = WriteBuf::new(&mut request);
        data.start_struct(&TLVTag::Anonymous).unwrap();
        data.u16(&TLVTag::Context(0), 300).unwrap();
        if let Some(discriminator) = discriminator {
            // Opening the window validates this verifier's length; no
            // PASE handshake uses its test contents here.
            data.str(&TLVTag::Context(1), &[0; 97]).unwrap();
            data.u16(&TLVTag::Context(2), discriminator).unwrap();
            data.u32(&TLVTag::Context(3), 1000).unwrap();
            data.str(&TLVTag::Context(4), &[0; 16]).unwrap();
        }
        data.end_container().unwrap();
        let len = data.get_tail();
        let cmd = CmdDetails::new(0, 0x003c, if discriminator.is_some() { 0 } else { 1 }, fabric.get(), false, None);
        let mut response = [0; 128];
        futures_lite::future::block_on(HandlerInvoker::new(&mut exchange, &im).invoke(
            &cmd,
            &TLVElement::new(&request[..len]),
            &mut WriteBuf::new(&mut response),
        ))
        .unwrap();
        opener
    }

    #[test]
    fn a_new_committed_fabric_pairs_and_an_old_one_does_not() {
        let start = Instant::now();
        let mut attempt = Attempt::new(start, &[1]);
        assert_eq!(attempt.step(start, &seen(true, false, &[1]), false), None);
        assert_eq!(attempt.step(start, &seen(true, true, &[1]), false), None);
        assert_eq!(attempt.step(start, &seen(false, false, &[1, 2]), false), Some(Outcome::Paired));
    }

    #[test]
    fn bluetooth_probes_and_retries_can_complete_the_same_pairing_window() {
        let start = Instant::now();
        let mut attempt = Attempt::new(start, &[]);
        // Transport presence is deliberately absent from Seen. Only these
        // commissioning observations reach the attempt as the phone retries.
        for (tick, (stage, busy)) in [
            ("unauthenticated Bluetooth connection", false),
            ("disconnected before PASE", false),
            ("reconnected for PASE", true),
            ("transient disconnect after PASE", false),
            ("reconnected to continue commissioning", true),
        ]
        .into_iter()
        .enumerate()
        {
            assert_eq!(
                attempt.step(start + Duration::from_secs(tick as u64), &seen(true, busy, &[]), false),
                None,
                "{stage} must not close the pairing window"
            );
        }
        let added = Seen { open: true, busy: true, armed: false, fabrics: &[1], committed: &[] };
        assert_eq!(attempt.step(start + Duration::from_secs(5), &added, false), None);
        // The Bluetooth link can close while CASE completes over IP.
        let completing = Seen { busy: false, ..added };
        assert_eq!(attempt.step(start + Duration::from_secs(6), &completing, false), None);
        assert_eq!(
            attempt.step(start + Duration::from_secs(7), &seen(false, false, &[1]), false),
            Some(Outcome::Paired)
        );
    }

    #[test]
    fn provisional_credentials_rolled_back_fail_once_nothing_is_busy() {
        let start = Instant::now();
        let mut attempt = Attempt::new(start, &[1]);
        let added = Seen { open: true, busy: true, armed: false, fabrics: &[1, 2], committed: &[1] };
        assert_eq!(attempt.step(start, &added, false), None);
        let rolling_back = seen(true, true, &[1]);
        assert_eq!(attempt.step(start, &rolling_back, false), None);
        let gone = seen(true, false, &[1]);
        assert_eq!(attempt.step(start, &gone, false), Some(Outcome::Failed));
    }

    #[test]
    fn a_commissioner_leaving_before_adding_credentials_can_retry_until_timeout() {
        let start = Instant::now();
        let mut attempt = Attempt::new(start, &[]);
        assert_eq!(attempt.step(start, &seen(true, true, &[]), false), None);
        assert_eq!(attempt.step(start + Duration::from_secs(1), &seen(true, false, &[]), false), None);
        assert_eq!(attempt.step(start + TIMEOUT / 2, &seen(true, false, &[]), false), None);
        assert_eq!(attempt.step(start + TIMEOUT, &seen(false, false, &[]), false), Some(Outcome::TimedOut));
    }

    #[test]
    fn the_window_running_out_times_out_and_cancelling_cancels() {
        let start = Instant::now();
        let mut attempt = Attempt::new(start, &[]);
        assert_eq!(attempt.step(start + TIMEOUT / 2, &seen(true, false, &[]), false), None);
        assert_eq!(attempt.step(start + TIMEOUT, &seen(false, false, &[]), false), Some(Outcome::TimedOut));
        let mut attempt = Attempt::new(start, &[]);
        assert_eq!(attempt.step(start, &seen(true, false, &[]), true), Some(Outcome::Cancelled));
        let mut attempt = Attempt::new(start, &[]);
        assert_eq!(
            attempt.step(start + Duration::from_secs(5), &seen(false, false, &[]), false),
            Some(Outcome::Failed)
        );
    }

    #[test]
    fn a_new_controller_window_survives_observing_local_completion() {
        use rs_matter::crypto::default_crypto;
        use rs_matter::dm::clusters::basic_info::BasicInfoConfig;
        use rs_matter::dm::devices::test::{DAC_PRIVKEY, TEST_DEV_ATT};
        use rs_matter::fabric::FabricPersist;
        use rs_matter::persist::DirKvBlobStore;
        use rs_matter::transport::network::MatterLocalService;
        use rs_matter::Matter;

        for enhanced in [false, true] {
            let dir = tempfile::tempdir().unwrap();
            let info = BasicInfoConfig::new();
            let matter = Matter::new(&info, credentials().into(), &TEST_DEV_ATT, 5540);
            let kv = matter.kv(DirKvBlobStore::new(dir.path().into()));
            let start = Instant::now();
            let mut attempt = Attempt::new(start, &[]);
            matter.open_basic_comm_window(600, default_crypto(rand::rng(), DAC_PRIVKEY), &Notify).unwrap();
            // CommissioningComplete commits the first fabric and closes its
            // window before the periodic menu observer runs again.
            let first = matter.with_state(|state| {
                let fabric = state.fabrics.add_with_post_init(|_| Ok(())).unwrap();
                FabricPersist::new(&kv).store(fabric).unwrap();
                fabric.fab_idx()
            });
            matter.close_comm_window(&Notify).unwrap();
            let opener = open_shared_window(&matter, &kv, first, enhanced.then_some(1234));

            let committed = crate::matter::pairing::committed_fabrics(&matter, &kv).unwrap();
            let end = attempt.step(start, &seen(true, false, &committed), false).unwrap();
            assert_eq!(end, Outcome::Paired);
            for outcome in [end, Outcome::Failed, Outcome::Cancelled, Outcome::TimedOut] {
                outcome.finish(&matter, || matter.close_comm_window(&Notify).map(|_| ())).unwrap();
                assert_eq!(matter.comm_window_state(), CommWindowState::Open { opener: Some(opener) });
                assert!(!matter.comm_window_state().is_open_on_all_transports());
                assert_eq!(crate::matter::pairing::committed_fabrics(&matter, &kv).unwrap(), [first.get()]);
                assert_eq!(matter.with_state(|state| state.fabrics.iter().count()), 1);
                assert_eq!(
                    status(matter.comm_window_state(), false, Some(outcome), true),
                    "Paired. Sharing open; use the code from your controller."
                );
            }
            let mut advertised = false;
            matter
                .mdns_services(|service| {
                    if let MatterLocalService::Commissionable { discriminator, enhanced: actual, .. } = service {
                        assert_eq!(actual, enhanced);
                        assert_eq!(discriminator, if enhanced { 1234 } else { 3840 });
                        advertised = true;
                    }
                    Ok(())
                })
                .unwrap();
            assert!(advertised, "sharing still advertises its own commissioning parameters");
        }
    }

    #[test]
    fn unsuccessful_local_outcomes_close_only_the_local_window() {
        use rs_matter::crypto::default_crypto;
        use rs_matter::dm::clusters::basic_info::BasicInfoConfig;
        use rs_matter::dm::devices::test::{DAC_PRIVKEY, TEST_DEV_ATT};
        let info = BasicInfoConfig::new();
        let matter = rs_matter::Matter::new(&info, credentials().into(), &TEST_DEV_ATT, 5540);
        for outcome in [Outcome::Failed, Outcome::Cancelled, Outcome::TimedOut] {
            matter.open_basic_comm_window(600, default_crypto(rand::rng(), DAC_PRIVKEY), &Notify).unwrap();
            outcome.finish(&matter, || matter.close_comm_window(&Notify).map(|_| ())).unwrap();
            assert_eq!(matter.comm_window_state(), CommWindowState::Closed);
        }
        matter.open_basic_comm_window(600, default_crypto(rand::rng(), DAC_PRIVKEY), &Notify).unwrap();
        Outcome::Paired.finish(&matter, || matter.close_comm_window(&Notify).map(|_| ())).unwrap();
        assert_eq!(matter.comm_window_state(), CommWindowState::Open { opener: None });
    }
    #[test]
    fn an_exchange_left_open_ends_the_attempt_after_the_window_but_an_armed_fail_safe_does_not() {
        let start = Instant::now();
        let late = start + TIMEOUT + Duration::from_secs(5);
        let mut attempt = Attempt::new(start, &[]);
        assert_eq!(attempt.step(start + TIMEOUT / 2, &seen(true, true, &[]), false), None);
        assert_eq!(attempt.step(late, &seen(false, true, &[]), false), Some(Outcome::TimedOut));
        let mut attempt = Attempt::new(start, &[]);
        let armed = Seen { armed: true, ..seen(false, true, &[]) };
        assert_eq!(attempt.step(late, &armed, false), None);
        assert_eq!(attempt.step(late, &seen(false, false, &[]), false), Some(Outcome::TimedOut));
    }
}
