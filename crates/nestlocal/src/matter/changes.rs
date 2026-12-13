//! Which attributes a change reaches. Readings the unit takes on its own
//! change every few minutes (its battery, humidity, backplate and room
//! temperatures) and each would otherwise mark every attribute of every
//! cluster changed, so every subscription would carry the whole node over
//! Wi-Fi. A change to those alone marks only the clusters that read them,
//! once it reaches thermostat/report.rs's step from the value last
//! reported, and a change to nothing Matter reads marks nothing. Anything
//! else marks everything, as before. Setpoint and relay changes reach their
//! thermostat and fan attributes; unused native telemetry marks nothing.
//!
//! A cluster outside these tables reads none of the fields in them: Humidity
//! reads device.current_humidity, Backplate the state's backplate_temperature
//! (on its own endpoint), Battery device.battery_level, Thermostat's
//! LocalTemperature the state's current_temperature, and ExternalTemperature
//! the stand-in sensor's reading. The test `the_narrowed_fields_are_read_only_where_listed`
//! holds the clusters to that. What the unit's front sensors show
//! (thermostat/occupancy.rs) reaches the Thermostat's Occupancy and the
//! sensor endpoints alone, the light once it moves past its step.

use std::collections::BTreeMap;

use rs_matter::dm::clusters::decl::fan_control::{self, ClusterHandler as _};

use rs_matter::dm::clusters::decl::bridged_device_basic_information::ClusterHandler as _;
use rs_matter::dm::clusters::decl::illuminance_measurement::ClusterHandler as _;
use rs_matter::dm::clusters::decl::mode_select::ClusterHandler as _;
use rs_matter::dm::clusters::decl::occupancy_sensing::ClusterHandler as _;
use rs_matter::dm::clusters::decl::power_source::ClusterHandler as _;
use rs_matter::dm::clusters::decl::relative_humidity_measurement::ClusterHandler as _;
use rs_matter::dm::clusters::decl::temperature_measurement::ClusterHandler as _;
use rs_matter::dm::clusters::decl::thermostat::{self as thermostat_cluster, ClusterHandler as _};
use rs_matter::dm::{AttrChangeNotifier, AttrId, ClusterId, EndptId};

use super::extras::{
    Approach, Backplate, Battery, ExternalTemperature, Fan, Humidity, Light, Motion, APPROACH_SENSOR, BACKPLATE,
    BATTERY, EXTERNAL_TEMPERATURE, FAN, LIGHT_SENSOR, MOTION_SENSOR,
};
use super::thermostat::Thermostat;
use super::{Nest, THERMOSTAT};
use crate::cloud::json::Fields;
use crate::thermostat::bridge::{COOL_STAGES, HEAT_STAGES};
use crate::thermostat::occupancy::light_moved;
use crate::thermostat::report::{held, moved};

/// What changed, as rs-matter takes it: an attribute, or a whole cluster.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Path {
    Attr(EndptId, ClusterId, AttrId),
    Cluster(EndptId, ClusterId),
}

#[derive(Debug, PartialEq, Eq)]
pub enum Changed {
    Paths(Vec<Path>),
    All,
}

/// A device bucket field the unit changes on its own, and what reads it:
/// the backplate's reading is read rounded, through the state.
fn device_field(field: &str) -> Option<Vec<Path>> {
    Some(match field {
        "current_humidity" => vec![Path::Cluster(THERMOSTAT, Humidity::CLUSTER.id)],
        "backplate_temperature" => vec![],
        "battery_level" => vec![Path::Cluster(BATTERY, Battery::CLUSTER.id)],
        "leaf" | "fan_current_speed" | "time_to_target" => vec![],
        _ => return None,
    })
}

fn local_temperature() -> Path {
    Path::Attr(THERMOSTAT, Thermostat::CLUSTER.id, thermostat_cluster::AttributeId::LocalTemperature as AttrId)
}

fn occupied_setpoints() -> Vec<Path> {
    [thermostat_cluster::AttributeId::OccupiedCoolingSetpoint, thermostat_cluster::AttributeId::OccupiedHeatingSetpoint]
        .into_iter()
        .map(|a| Path::Attr(THERMOSTAT, Thermostat::CLUSTER.id, a as AttrId))
        .collect()
}

fn running_state() -> Path {
    Path::Attr(THERMOSTAT, Thermostat::CLUSTER.id, thermostat_cluster::AttributeId::ThermostatRunningState as AttrId)
}

fn fan_current() -> Path {
    Path::Attr(FAN, Fan::CLUSTER.id, fan_control::AttributeId::PercentCurrent as AttrId)
}

/// What the front sensors' clusters read.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
struct Sensed {
    occupied: bool,
    approached: bool,
    light: Option<u32>,
}

/// A state field, and what reads it. The state copies the device fields
/// above under their own names (no cluster reads those copies but the
/// rounded backplate_temperature), and shows the regulating sensor's
/// temperature as current_temperature.
fn state_field(field: &str) -> Option<Vec<Path>> {
    match field {
        "current_temperature" => Some(vec![local_temperature()]),
        // Clamping and the dead band can move both reported setpoints.
        "target" | "target_low" | "target_high" => Some(occupied_setpoints()),
        "action" | "heat_stage_2" | "cool_stage_2" => Some(vec![running_state()]),
        "fan_running" => Some(vec![running_state(), fan_current()]),
        "heating" | "cooling" => Some(vec![]),
        f if HEAT_STAGES.iter().chain(COOL_STAGES).any(|stage| stage.0 == f) => Some(vec![]),

        "backplate_temperature" => Some(vec![Path::Cluster(BACKPLATE, Backplate::CLUSTER.id)]),
        "current_humidity" | "battery_level" | "battery" | "leaf" | "time_to_target" => Some(vec![]),
        _ => None,
    }
}

/// Local controls kept outside a bucket's cloud-visible values.
#[derive(Clone, Debug, Default, PartialEq)]
struct LocalState {
    schedules: Option<crate::thermostat::schedule::Catalog>,
    paired_modes: Vec<crate::sensor::paired::Slot>,
    backplate_selected: bool,
    restored_learning: Option<crate::cloud::store::RestoredLearning>,
}

/// What Matter reads, as of the last change it was told of.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Seen {
    /// Every bucket, by key.
    objects: BTreeMap<String, Fields>,
    local: BTreeMap<String, LocalState>,
    /// The state the clusters read (Nest::view).
    state: Fields,
    external: Option<f64>,
    source: Option<&'static str>,
    sensed: Sensed,
    /// Each paired sensor's endpoint, name, temperature and battery (sensors.rs).
    sensors: Vec<(u16, Option<SensorSeen>)>,
}

/// A paired sensor's name, temperature and battery.
type SensorSeen = (String, Option<f64>, Option<i64>);

impl Seen {
    pub fn of(nest: &Nest) -> Self {
        Seen {
            objects: nest.bridge.store.all().into_iter().map(|o| (o.key.clone(), o.shown().clone())).collect(),
            local: nest
                .bridge
                .store
                .all()
                .into_iter()
                .filter_map(|object| {
                    let state = LocalState {
                        schedules: object.local_schedules,
                        paired_modes: object.paired_modes,
                        backplate_selected: object.backplate_selected,
                        restored_learning: object.restored_learning,
                    };
                    (state != LocalState::default()).then_some((object.key, state))
                })
                .collect(),
            state: nest.view().state,
            external: nest.external_reading(),
            source: nest.temperature_source(),
            sensed: {
                let seen = nest.bridge.occupancy.seen();
                Sensed { occupied: seen.occupied, approached: seen.approached, light: seen.light }
            },
            sensors: super::sensors::endpoints(nest)
                .into_iter()
                .map(|e| {
                    let sensor = super::sensors::sensor(nest, e);
                    (e, sensor.map(|s| (s.label, s.reading.map(|r| r.temperature), s.reading.and_then(|r| r.battery))))
                })
                .collect(),
        }
    }

    /// Takes `now` as what Matter reads, its readings that moved less than
    /// their step held at what was last reported, and says what changed.
    pub fn advance(&mut self, mut now: Seen, serial: &str) -> Changed {
        let live = now.clone();
        for key in [format!("device.{serial}"), format!("shared.{serial}")] {
            if let (Some(before), Some(after)) = (self.objects.get(&key), now.objects.get(&key)) {
                let after = held(before, after);
                now.objects.insert(key, after);
            }
        }
        now.state = held(&self.state, &now.state);
        let as_number = |v: Option<f64>| v.map(serde_json::Value::from);
        if !moved("external_temperature", as_number(self.external).as_ref(), as_number(now.external).as_ref()) {
            now.external = self.external;
        }
        if !light_moved(self.sensed.light, now.sensed.light) {
            now.sensed.light = self.sensed.light;
        }
        let changed = self.changes(&now, serial);
        // A full report reads live values, including readings held above.
        *self = if changed == Changed::All { live } else { now };
        changed
    }

    /// What changed from `self` to `now`, on the unit `serial`.
    fn changes(&self, now: &Seen, serial: &str) -> Changed {
        let mut paths = Vec::new();
        if self.source != now.source || self.local != now.local {
            return Changed::All;
        }
        if self.external != now.external {
            paths.push(Path::Cluster(EXTERNAL_TEMPERATURE, ExternalTemperature::CLUSTER.id));
        }
        if self.sensed.occupied != now.sensed.occupied {
            let occupancy = thermostat_cluster::AttributeId::Occupancy as AttrId;
            paths.push(Path::Attr(THERMOSTAT, Thermostat::CLUSTER.id, occupancy));
            paths.push(Path::Cluster(MOTION_SENSOR, Motion::CLUSTER.id));
        }
        if self.sensed.approached != now.sensed.approached {
            paths.push(Path::Cluster(APPROACH_SENSOR, Approach::CLUSTER.id));
        }
        if self.sensed.light != now.sensed.light {
            paths.push(Path::Cluster(LIGHT_SENSOR, Light::CLUSTER.id));
        }
        let (before, after): (BTreeMap<_, _>, BTreeMap<_, _>) =
            (self.sensors.iter().cloned().collect(), now.sensors.iter().cloned().collect());
        for endpoint in before.keys().chain(after.keys()) {
            if before.get(endpoint) != after.get(endpoint) {
                for cluster in [
                    super::sensors::Info::CLUSTER.id,
                    super::sensors::Temperature::CLUSTER.id,
                    super::sensors::Battery::CLUSTER.id,
                ] {
                    paths.push(Path::Cluster(*endpoint, cluster));
                }
            }
        }
        let (device, shared) = (format!("device.{serial}"), format!("shared.{serial}"));
        let empty = Fields::new();
        for key in self.objects.keys().chain(now.objects.keys()) {
            let (before, after) = (self.objects.get(key), now.objects.get(key));
            if before == after {
                continue;
            }
            let (before, after) = (before.unwrap_or(&empty), after.unwrap_or(&empty));
            if *key == device {
                for field in differing(before, after) {
                    match device_field(field) {
                        Some(reached) => paths.extend(reached),
                        None => return Changed::All,
                    }
                }
            } else if *key == shared {
                // Read through the state's temperatures, setpoints and relays.
                if differing(before, after).any(|f| {
                    !matches!(
                        f,
                        "current_temperature"
                            | "target_temperature"
                            | "target_temperature_low"
                            | "target_temperature_high"
                            | "hvac_fan_state"
                    ) && !HEAT_STAGES.iter().chain(COOL_STAGES).any(|stage| stage.1 == f)
                }) {
                    return Changed::All;
                }
            } else if !key.starts_with("kryptonite.") {
                // A paired sensor's bucket: Matter reads its temperature
                // through the state alone.
                return Changed::All;
            }
        }
        for field in differing(&self.state, &now.state) {
            match state_field(field) {
                Some(reached) => paths.extend(reached),
                None => return Changed::All,
            }
        }
        paths.sort();
        paths.dedup();
        Changed::Paths(paths)
    }
}

fn differing<'a>(before: &'a Fields, after: &'a Fields) -> impl Iterator<Item = &'a str> {
    let changed = |k: &&'a String| before.get(k.as_str()) != after.get(k.as_str());
    let gone = before.keys().filter(move |k| !after.contains_key(k.as_str()));
    after.keys().filter(changed).chain(gone).map(String::as_str)
}

/// Tells the subscriptions what changed.
pub fn notify(notifier: &impl AttrChangeNotifier, changed: &Changed) {
    match changed {
        Changed::All => notifier.notify_all_changed(),
        Changed::Paths(paths) => {
            for path in paths {
                match *path {
                    Path::Attr(e, c, a) => notifier.notify_attr_changed(e, c, a),
                    Path::Cluster(e, c) => notifier.notify_cluster_changed(e, c),
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::fields;
    use std::cell::{Cell, RefCell};

    #[derive(Default)]
    struct Notified {
        paths: RefCell<Vec<Path>>,
        all: Cell<usize>,
    }

    impl AttrChangeNotifier for Notified {
        fn notify_attr_changed(&self, e: EndptId, c: ClusterId, a: AttrId) {
            self.paths.borrow_mut().push(Path::Attr(e, c, a));
        }
        fn notify_cluster_changed(&self, e: EndptId, c: ClusterId) {
            self.paths.borrow_mut().push(Path::Cluster(e, c));
        }
        fn notify_endpoint_changed(&self, _: EndptId) {
            panic!("readings must identify the affected cluster or attribute");
        }
        fn notify_all_changed(&self) {
            self.all.set(self.all.get() + 1);
        }
    }

    fn seen(dev: Fields, sh: Fields, state: Fields) -> Seen {
        let mut objects = BTreeMap::new();
        objects.insert("device.S".to_string(), dev);
        objects.insert("shared.S".to_string(), sh);
        Seen {
            objects,
            local: BTreeMap::new(),
            state,
            external: None,
            source: Some("backplate"),
            sensed: Sensed::default(),
            sensors: vec![],
        }
    }

    fn base() -> Seen {
        seen(
            fields! {"current_humidity" => 41, "battery_level" => 3.9, "backplate_temperature" => 22.1, "target_temperature" => 20},
            fields! {"current_temperature" => 21.0, "target_temperature" => 20},
            fields! {"current_temperature" => 21.0, "current_humidity" => 41, "battery" => 90, "mode" => "heat"},
        )
    }

    #[test]
    fn a_paired_sensors_reading_reaches_its_own_endpoint_alone() {
        let mut before = base();
        before.sensors = vec![(101, Some(("Hall".into(), Some(20.8), Some(100)))), (102, None)];
        let mut now = before.clone();
        now.sensors[0] = (101, Some(("Hall".into(), Some(20.9), Some(100))));
        use super::super::sensors::{Battery, Info, Temperature};
        assert_eq!(
            before.changes(&now, "S"),
            Changed::Paths(vec![
                Path::Cluster(101, Battery::CLUSTER.id),
                Path::Cluster(101, Info::CLUSTER.id),
                Path::Cluster(101, Temperature::CLUSTER.id),
            ])
        );
    }

    #[test]
    fn nothing_changed_reaches_nothing() {
        assert_eq!(base().changes(&base(), "S"), Changed::Paths(vec![]));
    }

    #[test]
    fn dial_and_range_targets_report_only_occupied_setpoints() {
        for (field, state) in [
            ("target_temperature", "target"),
            ("target_temperature_low", "target_low"),
            ("target_temperature_high", "target_high"),
        ] {
            let mut before = base();
            before.objects.get_mut("shared.S").unwrap().insert(field.into(), 20.into());
            before.state.insert(state.into(), 20.into());
            let mut after = before.clone();
            after.objects.get_mut("shared.S").unwrap().insert(field.into(), 21.into());
            after.state.insert(state.into(), 21.into());
            assert_eq!(before.advance(after, "S"), Changed::Paths(occupied_setpoints()));
        }
    }

    #[test]
    fn native_dial_telemetry_does_not_expand_setpoint_reports() {
        let mut before = base();
        let mut after = before.clone();
        after.objects.get_mut("shared.S").unwrap().insert("target_temperature".into(), 24.into());
        after.state.insert("target".into(), 24.into());
        after.objects.get_mut("device.S").unwrap().extend(fields! {
            "leaf" => false, "fan_current_speed" => 0, "time_to_target" => 1_800_000_000
        });
        after.state.extend(fields! {"leaf" => false, "time_to_target" => "2027-01-15T08:00:00Z"});
        assert_eq!(before.advance(after.clone(), "S"), Changed::Paths(occupied_setpoints()));
        after.objects.get_mut("device.S").unwrap().insert("time_to_target".into(), 1_800_000_060.into());
        after.state.insert("time_to_target".into(), "2027-01-15T08:01:00Z".into());
        assert_eq!(before.advance(after, "S"), Changed::Paths(vec![]));
    }

    #[test]
    fn relay_changes_report_only_running_state_and_fan_current() {
        for field in HEAT_STAGES.iter().chain(COOL_STAGES).map(|stage| stage.1).chain(["hvac_fan_state"]) {
            let mut before = base();
            before.objects.get_mut("shared.S").unwrap().insert("target_temperature_type".into(), "heat".into());
            before.state = crate::thermostat::bridge::state(&before.objects["device.S"], &before.objects["shared.S"]);
            let mut after = before.clone();
            after.objects.get_mut("shared.S").unwrap().insert(field.into(), true.into());
            after.state = crate::thermostat::bridge::state(&after.objects["device.S"], &after.objects["shared.S"]);
            let changed = before.advance(after, "S");
            let mut expected = vec![running_state()];
            if field == "hvac_fan_state" {
                expected.push(fan_current());
            }
            expected.sort();
            assert_eq!(changed, Changed::Paths(expected), "{field}");
        }
    }

    #[test]
    fn the_units_own_readings_reach_only_their_clusters() {
        let mut now = base();
        now.objects.get_mut("device.S").unwrap().insert("battery_level".into(), 3.93.into());
        now.state.insert("battery".into(), 91.into());
        assert_eq!(base().changes(&now, "S"), Changed::Paths(vec![Path::Cluster(BATTERY, Battery::CLUSTER.id)]));

        let mut now = base();
        now.objects.get_mut("device.S").unwrap().insert("current_humidity".into(), 46.into());
        now.state.insert("current_humidity".into(), 46.into());
        assert_eq!(base().changes(&now, "S"), Changed::Paths(vec![Path::Cluster(THERMOSTAT, Humidity::CLUSTER.id)]));

        let mut now = base();
        now.objects.get_mut("shared.S").unwrap().insert("current_temperature".into(), 21.5.into());
        now.state.insert("current_temperature".into(), 21.5.into());
        assert_eq!(base().changes(&now, "S"), Changed::Paths(vec![local_temperature()]));
    }

    #[test]
    fn the_front_sensors_reach_only_their_clusters_and_the_light_past_its_step() {
        let occupancy =
            Path::Attr(THERMOSTAT, Thermostat::CLUSTER.id, thermostat_cluster::AttributeId::Occupancy as AttrId);
        let mut seen = base();
        let mut now = base();
        now.sensed.occupied = true;
        assert_eq!(
            seen.advance(now.clone(), "S"),
            Changed::Paths(vec![occupancy, Path::Cluster(MOTION_SENSOR, Motion::CLUSTER.id)])
        );
        now.sensed.approached = true;
        now.sensed.light = Some(200);
        assert_eq!(
            seen.advance(now.clone(), "S"),
            Changed::Paths(vec![
                Path::Cluster(APPROACH_SENSOR, Approach::CLUSTER.id),
                Path::Cluster(LIGHT_SENSOR, Light::CLUSTER.id)
            ])
        );
        now.sensed.light = Some(210);
        assert_eq!(seen.advance(now.clone(), "S"), Changed::Paths(vec![]), "under a tenth");
        now.sensed.light = Some(230);
        assert_eq!(seen.advance(now, "S"), Changed::Paths(vec![Path::Cluster(LIGHT_SENSOR, Light::CLUSTER.id)]));
    }

    #[test]
    fn a_paired_sensors_bucket_reaches_what_its_temperature_does() {
        let mut before = base();
        before.objects.insert("kryptonite.A".into(), fields! {"current_temperature" => 22.3, "last_updated_at" => 1});
        let mut now = before.clone();
        now.objects.insert("kryptonite.A".into(), fields! {"current_temperature" => 22.2, "last_updated_at" => 2});
        assert_eq!(before.changes(&now, "S"), Changed::Paths(vec![]), "not regulating: no attribute moves");
        now.state.insert("current_temperature".into(), 22.2.into());
        assert_eq!(before.changes(&now, "S"), Changed::Paths(vec![local_temperature()]));
    }

    #[test]
    fn the_external_sensor_reaches_its_endpoint_and_a_new_source_everything() {
        let mut now = base();
        now.external = Some(22.3);
        assert_eq!(
            base().changes(&now, "S"),
            Changed::Paths(vec![Path::Cluster(EXTERNAL_TEMPERATURE, ExternalTemperature::CLUSTER.id)])
        );
        now.source = Some("external");
        assert_eq!(base().changes(&now, "S"), Changed::All);
    }

    #[test]
    fn readings_reach_their_cluster_once_past_their_step_from_the_last_report() {
        let mut seen = base();
        let step = |seen: &mut Seen, humidity: f64, volts: f64| {
            let mut now = seen.clone();
            now.objects.get_mut("device.S").unwrap().insert("current_humidity".into(), humidity.into());
            now.objects.get_mut("device.S").unwrap().insert("battery_level".into(), volts.into());
            seen.advance(now, "S")
        };
        let humidity = Changed::Paths(vec![Path::Cluster(THERMOSTAT, Humidity::CLUSTER.id)]);
        assert_eq!(step(&mut seen, 41.5, 3.901), Changed::Paths(vec![]));
        assert_eq!(step(&mut seen, 41.8, 3.902), Changed::Paths(vec![]), "a drift counts from 41");
        assert_eq!(step(&mut seen, 42.0, 3.903), humidity);
        assert_eq!(seen.objects["device.S"]["current_humidity"], serde_json::json!(42.0));
        assert_eq!(seen.objects["device.S"]["battery_level"], serde_json::json!(3.9), "held as reported");
        let mut now = seen.clone();
        now.external = Some(20.0);
        assert_eq!(
            seen.advance(now.clone(), "S"),
            Changed::Paths(vec![Path::Cluster(EXTERNAL_TEMPERATURE, ExternalTemperature::CLUSTER.id)])
        );
        now.external = Some(20.04);
        assert_eq!(seen.advance(now, "S"), Changed::Paths(vec![]));
    }

    #[test]
    fn the_backplate_reaches_its_cluster_through_its_shown_half_degree() {
        let mut before = base();
        before.state.insert("backplate_temperature".into(), 22.0.into());
        let mut now = before.clone();
        now.objects.get_mut("device.S").unwrap().insert("backplate_temperature".into(), 22.2.into());
        assert_eq!(before.changes(&now, "S"), Changed::Paths(vec![]), "the bucket's reading alone");
        now.state.insert("backplate_temperature".into(), 22.5.into());
        assert_eq!(before.changes(&now, "S"), Changed::Paths(vec![Path::Cluster(BACKPLATE, Backplate::CLUSTER.id)]));
    }

    #[test]
    fn anything_else_reaches_everything() {
        let mut now = base();
        now.objects.get_mut("device.S").unwrap().insert("target_temperature".into(), 21.into());
        assert_eq!(base().changes(&now, "S"), Changed::All, "another device field");
        let mut now = base();
        now.objects.get_mut("device.S").unwrap().insert("battery_level".into(), 3.8.into());
        now.state.insert("battery_low".into(), true.into());
        assert_eq!(base().changes(&now, "S"), Changed::All, "a state field derived from a reading");
        let mut now = base();
        now.objects.get_mut("device.S").unwrap().remove("current_humidity");
        now.objects.get_mut("shared.S").unwrap().insert("target_temperature_type".into(), "cool".into());
        assert_eq!(base().changes(&now, "S"), Changed::All, "another shared field");
        let mut now = base();
        now.objects.insert("schedule.S".into(), fields! {"days" => 1});
        assert_eq!(base().changes(&now, "S"), Changed::All, "another bucket");
        let mut now = base();
        now.state.insert("mode".into(), "cool".into());
        assert_eq!(base().changes(&now, "S"), Changed::All, "the state alone");
    }

    /// The clusters' code, before its tests: each narrowed field is read
    /// only by the cluster the tables above give it.
    #[test]
    fn the_narrowed_fields_are_read_only_where_listed() {
        let sources = [
            ("extras", include_str!("extras.rs")),
            ("thermostat", include_str!("thermostat.rs")),
            ("water_heater", include_str!("water_heater.rs")),
            ("boiler", include_str!("boiler.rs")),
            ("schedules", include_str!("schedules.rs")),
            ("mod", include_str!("mod.rs")),
        ];
        let code = |text: &'static str| text.split("\nmod tests {").next().unwrap();
        // Where each one is read: the cluster's impl, by its first line.
        let readers = [
            ("\"current_humidity\"", "impl relative_humidity_measurement::ClusterHandler for Humidity"),
            ("\"backplate_temperature\"", "impl temperature_measurement::ClusterHandler for Backplate"),
            ("\"battery_level\"", "impl power_source::ClusterHandler for Battery"),
            ("\"current_temperature\"", "impl ClusterHandler for Thermostat<'_>"),
            // The state's copy of battery_level: read by no cluster.
            ("\"battery\"", "no cluster"),
            ("\"leaf\"", "no cluster"),
            ("\"fan_current_speed\"", "no cluster"),
            ("\"time_to_target\"", "no cluster"),
            ("external_reading()", "impl mode_select::ClusterHandler for ExternalTemperature"),
        ];
        for (needle, reader) in readers {
            for (file, text) in sources {
                let code = code(text);
                for (at, _) in code.match_indices(needle) {
                    let enclosing = code[..at].rfind("\nimpl ").map(|i| code[i + 1..].lines().next().unwrap());
                    assert_eq!(
                        enclosing.map(|l| l.trim_end_matches(" {")),
                        Some(reader),
                        "{needle} read in matter/{file}.rs outside the cluster changes.rs gives it"
                    );
                }
            }
        }
    }
    #[test]
    fn a_full_report_advances_the_baseline_to_its_live_readings() {
        let mut seen = base();
        seen.state.insert("current_temperature".into(), 20.0.into());
        seen.objects.get_mut("shared.S").unwrap().insert("current_temperature".into(), 20.0.into());
        let mut now = seen.clone();
        now.state.insert("current_temperature".into(), 20.09.into());
        now.objects.get_mut("shared.S").unwrap().insert("current_temperature".into(), 20.09.into());
        now.state.insert("mode".into(), "cool".into());
        assert_eq!(seen.advance(now, "S"), Changed::All);

        let mut now = seen.clone();
        now.state.insert("current_temperature".into(), 19.99.into());
        now.objects.get_mut("shared.S").unwrap().insert("current_temperature".into(), 19.99.into());
        assert_eq!(seen.advance(now, "S"), Changed::Paths(vec![local_temperature()]));
    }

    #[test]
    fn renaming_a_paired_sensor_reports_its_new_mode_label() {
        let unit = crate::matter::tests::nest(fields! {}, fields! {"can_heat" => true});
        let id = "18B4300000000001";
        crate::sensor::paired::offer(&unit.bridge, &[(id, "Before")]);
        let mut seen = Seen::of(&unit);
        let settings = unit.bridge.store.get("rcs_settings.S").unwrap().value;
        assert_eq!(unit.bridge.paired_menu().choices[0].label, "Before");

        crate::sensor::paired::offer(&unit.bridge, &[(id, "After")]);
        assert_eq!(unit.bridge.paired_menu().choices[0].label, "After");
        assert_eq!(unit.bridge.store.get("rcs_settings.S").unwrap().value, settings);
        let now = Seen::of(&unit);
        assert_eq!(seen.state, now.state, "a rename does not change thermostat state");
        assert_eq!(seen.source, now.source);
        let changed = seen.advance(now, "S");
        assert_eq!(changed, Changed::All);
        let notified = Notified::default();
        notify(&notified, &changed);
        assert_eq!(notified.all.get(), 1);
    }

    #[test]
    fn a_schedule_catalog_edit_reports_even_when_cloud_values_do_not_change() {
        use crate::matter::thermostat::Equipment;
        use crate::thermostat::schedule::{Catalog, SavedWeek};
        use rs_matter::dm::{ArrayAttributeRead, Dataver};
        use rs_matter::tlv::{TLVArray, TLVElement, TLVTag, TLVWriteParent};
        use rs_matter::utils::storage::WriteBuf;

        let info = rs_matter::dm::clusters::basic_info::BasicInfoConfig::new();
        let matter = rs_matter::Matter::new(
            &info,
            rs_matter::dm::devices::test::TEST_DEV_COMM.into(),
            &rs_matter::dm::devices::test::TEST_DEV_ATT,
            5540,
        );
        let unit = crate::matter::tests::nest(fields! {}, fields! {"can_heat" => true});
        let week = fields! {"schedule_mode" => "HEAT", "days" => serde_json::json!({})};
        unit.bridge.store.merge("schedule.S", &week, 0, 0, false);
        unit.bridge
            .store
            .update("schedule.S", 0, 0, false, |_, o| {
                o.local_schedules = Some(Catalog {
                    named: BTreeMap::from([("s1".into(), SavedWeek { name: Some("Before".into()), bucket: week })]),
                    ..Default::default()
                });
                Ok(())
            })
            .unwrap();
        let names = || {
            let thermostat = Thermostat::new(Dataver::new(0), &matter, unit.clone(), Equipment::Heat);
            let mut buf = [0; 2048];
            let mut wb = WriteBuf::new(&mut buf);
            let array = thermostat_cluster::ScheduleStructArrayBuilder::new(
                TLVWriteParent::new("test", &mut wb),
                &TLVTag::Anonymous,
            )
            .unwrap();
            thermostat.schedules(crate::matter::tests::ctx(1), ArrayAttributeRead::ReadAll(array)).unwrap();
            let len = wb.get_tail();
            let list: TLVArray<'_, thermostat_cluster::ScheduleStruct<'_>> =
                TLVArray::new(TLVElement::new(&buf[..len])).unwrap();
            list.iter().filter_map(|s| s.unwrap().name().unwrap().map(str::to_owned)).collect::<Vec<_>>()
        };
        let mut seen = Seen::of(&unit);
        assert_eq!(names(), ["Before"]);

        unit.bridge
            .store
            .update("schedule.S", 0, 0, false, |_, o| {
                o.local_schedules.as_mut().unwrap().named.get_mut("s1").unwrap().name = Some("After".into());
                Ok(())
            })
            .unwrap();
        assert_eq!(names(), ["After"], "the actual Matter attribute changed");
        let now = Seen::of(&unit);
        assert_eq!(seen.objects, now.objects, "only local metadata changed");
        assert_eq!(seen.state, now.state);
        let changed = seen.advance(now, "S");
        assert_eq!(changed, Changed::All);
        let notified = Notified::default();
        notify(&notified, &changed);
        assert_eq!(notified.all.get(), 1);
    }
}
