//! Keeps the real BLE chip unavailable to Matter until its sleep uploader exits.

use std::io;
use std::process::{Child, ExitStatus};
use std::time::{Duration, Instant};

// Leave time for the stand-in to acknowledge a lease within Matter's 15 s wait.
const TIMEOUT: Duration = Duration::from_secs(10);

struct Upload {
    child: Child,
    started: Instant,
    timed_out: bool,
    killed: bool,
}

impl Upload {
    fn poll(&mut self, now: Instant) -> io::Result<Option<ExitStatus>> {
        let status = self.child.try_wait();
        if matches!(status, Ok(Some(_))) {
            return status;
        }
        if now.saturating_duration_since(self.started) >= TIMEOUT && !self.killed {
            self.timed_out = true;
            self.child.kill()?;
            self.killed = true;
        }
        status
    }
}

impl Drop for Upload {
    fn drop(&mut self) {
        let _ = self.child.kill();
        let _ = self.child.wait();
    }
}

/// The stand-in owns the uploader and polls it between turns answering nlclient.
/// A returned lease starts another upload before a later request can be granted.
pub(super) struct SleepUpload {
    upload: Option<Upload>,
    needs_sleep: bool,
    lent: bool,
}

impl SleepUpload {
    pub(super) fn new() -> Self {
        Self { upload: None, needs_sleep: true, lent: false }
    }

    pub(super) fn turn(
        &mut self,
        requested: bool,
        now: Instant,
        start: impl FnOnce() -> io::Result<Child>,
        mut report: impl FnMut(io::Result<()>),
    ) -> bool {
        if self.lent && !requested {
            self.lent = false;
            self.needs_sleep = true;
        }
        if self.needs_sleep {
            self.needs_sleep = false;
            match start() {
                Ok(child) => self.upload = Some(Upload { child, started: now, timed_out: false, killed: false }),
                Err(e) => report(Err(e)),
            }
        }
        if let Some(upload) = &mut self.upload {
            match upload.poll(now) {
                Ok(Some(status)) => {
                    let result = if upload.timed_out {
                        Err(io::Error::new(io::ErrorKind::TimedOut, "DA14580 sleep firmware upload timed out"))
                    } else if status.success() {
                        Ok(())
                    } else {
                        Err(io::Error::other(format!("DA14580 sleep firmware upload failed: {status}")))
                    };
                    self.upload = None;
                    report(result);
                }
                Ok(None) => {}
                // An unknown child status must not allow another owner onto its UART.
                Err(e) => report(Err(e)),
            }
        }
        if self.upload.is_none() && requested {
            self.lent = true;
        }
        self.lent
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::{BufRead, BufReader, Write};
    use std::process::{ChildStdin, Command, Stdio};

    fn held_upload() -> (Child, ChildStdin) {
        let mut child = Command::new("sh")
            .args(["-c", "printf 'ready\\n'; read done"])
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .spawn()
            .unwrap();
        let mut ready = String::new();
        BufReader::new(child.stdout.take().unwrap()).read_line(&mut ready).unwrap();
        assert_eq!(ready, "ready\n");
        let input = child.stdin.take().unwrap();
        (child, input)
    }

    fn finish(chip: &mut SleepUpload, now: Instant, report: impl FnMut(io::Result<()>)) {
        let deadline = Instant::now() + Duration::from_secs(3);
        let mut report = report;
        while !chip.turn(true, now, || panic!("unexpected new upload"), &mut report) {
            assert!(Instant::now() < deadline, "uploader did not exit");
            std::thread::yield_now();
        }
    }

    #[test]
    fn pairing_waits_for_startup_and_returned_lease_uploads() {
        let mut chip = SleepUpload::new();
        let now = Instant::now();
        for _ in 0..2 {
            let (child, mut input) = held_upload();
            assert!(!chip.turn(false, now, || Ok(child), |result| result.unwrap()));
            for _ in 0..3 {
                assert!(!chip.turn(true, now, || panic!("uploader already running"), |result| result.unwrap()));
            }
            writeln!(input, "done").unwrap();
            finish(&mut chip, now, |result| result.unwrap());
            assert!(chip.turn(true, now, || panic!("upload during Matter's lease"), |result| result.unwrap()));
        }
    }

    #[test]
    fn timed_out_uploader_is_reaped_before_pairing_gets_the_chip() {
        let mut chip = SleepUpload::new();
        let now = Instant::now();
        let (child, _input) = held_upload();
        assert!(!chip.turn(false, now, || Ok(child), |_| panic!("uploader has not finished")));
        let deadline = now + TIMEOUT;
        assert!(!chip.turn(true, deadline, || panic!("uploader already running"), |_| panic!("not reaped yet")));
        let mut timed_out = false;
        finish(&mut chip, deadline, |result| {
            assert_eq!(result.unwrap_err().kind(), io::ErrorKind::TimedOut);
            timed_out = true;
        });
        assert!(timed_out);
    }
}
