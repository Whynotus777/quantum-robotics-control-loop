//! A versioned joint and bus layout file (one line per joint: vendor, mode, bus, id, rate, slot, gains, limits, drive model), checked at load against the bus budget, the queuing tolerances of every stream in every cycle of its slot schedule and the stop bound, so an overloaded or late layout is refused with the number that breaks before any drive is touched.
//!
//! ```text
//! layout 2                          # format version; version 1 files are read and migrated (see below)
//! loop_hz 1000
//! detection fast1k                  # odrive | fast | fast1k: how fast ODrive faults must be seen
//! bus 0 fd 1000000 5000000          # bus I classic BITRATE | fd ARBITRATION DATA
//! joint 0 odrive id=1 mode=torque bus=0 hz=1000 kp=40 kd=2 torque=3
//! joint 4 ak id=2 mode=position bus=1 hz=250 slot=1 model=AK60-6 position=3
//! ```
//!
//! Vendors are `odrive`, `ak` (MIT mode), `ak-servo`, `rmd`, `cia402` and `generic`; modes are `torque`, `velocity` and `position`.
//! `hz` is the rate a joint is commanded at, a whole divisor of `loop_hz` (version 2): a joint at `loop_hz / k` is commanded in
//! every `k`th cycle, in the cycle `slot` of `k` (spread over the cycles when not given). `kp` and `kd` are the host PD gains of a torque joint; `torque`, `speed` or
//! `position` is the clamp of the joint's command channel, the one that matches its mode (N m, rad/s or rad); `model` names the CubeMars AK
//! model of an `ak` or `ak-servo` joint (default AK70-10) and `pole_pairs` the servo drive's pole pairs where the model's are not known.
//! A `cia402` joint needs `rated` (the drive's rated torque, N m, object 0x6076) and takes `pos_scale` and `vel_scale` (the drive's user units per rad and per rad/s, default 10000) and `guard` (its consumer heartbeat time in ms, default 100): the units must be finite and above zero,
//! the joint's limits must fit the PDO fields at those units, and the joint is refused on a bus with an ODrive or RMD joint whose CAN ids overlap the CANopen ones.
//! Calibration (see [`crate::calibration`]): `offset` is the encoder reading at joint zero (rad), `dir` is `1` or `-1`, and `min` and `max` are soft position limits in joint
//! radians. Homing (see [`crate::homing`]): `home=current|stop` (`index` is accepted for 'odrive' only: it opts the joint into the drive's own index search and the homed-state gate, see 'odrive_index'), with `home_dir`, `home_speed` (rad/s), `home_torque` (N m, hard stop) and `home_timeout` (s).
//!
//! A version 1 file has no slots, gains or limits and every joint at `loop_hz`: it loads as the same layout in version 2 ([`Layout::source_version`]
//! says it was migrated) and [`Layout::to_text`] writes it out as version 2.

use std::fmt::{self, Write as _};
use std::time::Duration;

use super::ak_servo::{AkServo, ServoScale, STATUS_HZ};
use super::bus_load::{AxisTraffic, BusBudget, BusLoad, Framing, Stream};
use super::cia402::{cob_ids, Cia402, Guard, Units, COUNTS, DEFAULT_GUARD_MS, GLOBAL_IDS};
use super::cubemars::{Ak, Gains, Model, Range};
use super::detection::Detection;
use super::myactuator::{Rmd, RMD_X8_NM_PER_A};
use super::odrive::ODrive;
use super::queuing::{QueuingError, Responses};
use super::scenarios::MAX_BUS_UTILISATION;
use super::schedule::{hyperperiod, spread, Schedule, MAX_HYPERPERIOD};
use super::ControlMode;
use crate::calibration::Calibration;
use crate::controller::{ModeController, PdController, MAX_POSITION_RAD, MAX_SPEED_RAD_S};
use crate::homing::{self, Method};
use crate::safety::{Channel, SafetyConfig};

/// The layout format this build writes, and reads together with every version down to [`OLDEST`].
pub const VERSION: u32 = 2;
pub const OLDEST: u32 = 1;
/// Every fault class must be seen and the drives stopped within this (the repo's 20 ms bound).
pub const STOP_BOUND: Duration = Duration::from_millis(20);
/// Host PD gains of a torque joint that gives none (the arm scenarios' gains).
const DEFAULT_KP: f64 = 4.0;
const DEFAULT_KD: f64 = 0.4;
/// Replies a command-driven drive's silence limit must span before silence is called a fault: one lost reply must not stop the rig.
const MIN_REPLIES_IN_SILENCE: f64 = 2.0;

/// The shipped presets, also readable as files under `layouts/`.
pub const PRESETS: [(&str, &str); 3] = [
    ("mixed-6", include_str!("../../layouts/mixed-6.layout")),
    ("fd-24x3", include_str!("../../layouts/fd-24x3.layout")),
    (
        "mixed-rate",
        include_str!("../../layouts/mixed-rate.layout"),
    ),
];

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Vendor {
    Odrive,
    Ak,
    AkServo,
    Rmd,
    /// A CANopen CiA 402 servo (see cia402.rs).
    Cia402,
    Generic,
}

/// How fast ODrive faults must be seen (`detection` in the file).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DetectionPreset {
    Odrive,
    Fast,
    Fast1k,
}

impl DetectionPreset {
    fn parse(s: &str) -> Option<Self> {
        Some(match s {
            "odrive" => Self::Odrive,
            "fast" => Self::Fast,
            "fast1k" => Self::Fast1k,
            _ => return None,
        })
    }

    fn name(self) -> &'static str {
        match self {
            Self::Odrive => "odrive",
            Self::Fast => "fast",
            Self::Fast1k => "fast1k",
        }
    }

    pub fn detection(self) -> Detection {
        match self {
            Self::Odrive => Detection::ODRIVE_DEFAULT,
            Self::Fast => Detection::FAST,
            Self::Fast1k => Detection::FAST_1KHZ,
        }
    }
}

/// Clamps of a joint's command channel; only the one matching the joint's mode applies.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Limits {
    pub torque_nm: Option<f64>,
    pub speed_rad_s: Option<f64>,
    pub position_rad: Option<f64>,
}

/// Calibration and homing fields of a joint, all optional in the file: encoder offset and direction sign, soft position limits (joint frame), and how the joint finds its zero.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Setup {
    pub offset_rad: Option<f64>,
    /// +1 or -1.
    pub dir: Option<f64>,
    pub min_rad: Option<f64>,
    pub max_rad: Option<f64>,
    pub home: Option<Method>,
    /// +1 or -1, in the joint frame.
    pub home_dir: Option<f64>,
    pub home_speed_rad_s: Option<f64>,
    pub home_torque_nm: Option<f64>,
    pub home_timeout_s: Option<f64>,
    /// CiA 402 homing method (object 0x6098) for 'cia402' joints.
    pub home_method: Option<i8>,
    /// How far a hard-stop home backs off the stop (rad), and how far it may turn looking for it.
    pub home_backoff_rad: Option<f64>,
    pub home_travel_rad: Option<f64>,
    /// How long (ms) a hard-stop approach must stay stalled at the torque cap to count the stop.
    pub home_dwell_ms: Option<f64>,
}

impl Setup {
    const HOME_SPEED: f64 = 0.2;
    const HOME_TORQUE: f64 = 0.5;
    const HOME_TIMEOUT_S: f64 = 10.0;
    const HOME_BACKOFF_RAD: f64 = 0.05;
    const HOME_TRAVEL_RAD: f64 = 2.0;
    const HOME_DWELL_MS: f64 = 250.0;

    /// How long an index search may take before it fails: 'home_timeout=' or its default.
    pub fn index_timeout(&self) -> Duration {
        Duration::from_secs_f64(self.home_timeout_s.unwrap_or(Self::HOME_TIMEOUT_S))
    }

    fn calibration(&self) -> Calibration {
        Calibration {
            offset_rad: self.offset_rad.unwrap_or(0.0),
            sign: self.dir.unwrap_or(1.0),
            min_rad: self.min_rad.unwrap_or(f64::NEG_INFINITY),
            max_rad: self.max_rad.unwrap_or(f64::INFINITY),
        }
    }

    pub fn homing(&self) -> Option<homing::Spec> {
        Some(homing::Spec {
            method: self.home?,
            direction: self.home_dir.unwrap_or(1.0),
            speed_rad_s: self.home_speed_rad_s.unwrap_or(Self::HOME_SPEED),
            torque_nm: self.home_torque_nm.unwrap_or(Self::HOME_TORQUE),
            timeout: Duration::from_secs_f64(self.home_timeout_s.unwrap_or(Self::HOME_TIMEOUT_S)),
            backoff_rad: self.home_backoff_rad.unwrap_or(Self::HOME_BACKOFF_RAD),
            travel_rad: self.home_travel_rad.unwrap_or(Self::HOME_TRAVEL_RAD),
            dwell: Duration::from_secs_f64(self.home_dwell_ms.unwrap_or(Self::HOME_DWELL_MS) / 1e3),
        })
    }

    fn check(&self, vendor: Vendor, safety: &SafetyConfig) -> Result<(), String> {
        for (key, dir) in [("dir", self.dir), ("home_dir", self.home_dir)] {
            if dir.is_some_and(|d| d.abs() != 1.0) {
                return Err(format!("{key}= must be 1 or -1"));
            }
        }
        if self
            .min_rad
            .zip(self.max_rad)
            .is_some_and(|(lo, hi)| lo >= hi)
        {
            return Err("min= must be below max=".into());
        }
        if self.home_method.is_some() && vendor != Vendor::Cia402 {
            return Err(
                "home_method= is the CiA 402 homing method (0x6098) and needs a cia402 joint"
                    .into(),
            );
        }
        if self.home_method.is_some() && self.home.is_none() {
            // A CiA 402 drive homes by its own method; only the time it may take is ours to bound.
            return match self.home_timeout_s {
                Some(t) if !(t > 0.0 && t <= 60.0) => {
                    Err("home_timeout= must be above 0 and at most 60 s".into())
                }
                _ => Ok(()),
            };
        }
        let Some(method) = self.home else {
            let given = [
                self.home_dir,
                self.home_speed_rad_s,
                self.home_torque_nm,
                self.home_timeout_s,
                self.home_backoff_rad,
                self.home_travel_rad,
                self.home_dwell_ms,
            ];
            return match given.iter().any(Option::is_some) {
                true => Err("home_dir=, home_speed=, home_torque= and home_timeout= need home=current or stop".into()),
                false => Ok(()),
            };
        };
        if method == Method::Index && !vendor.reports_index() {
            return Err(format!(
                "home=index needs a drive that reports its encoder index, and {vendor:?} does not: use home=stop or home=current"
            ));
        }
        let (speed, torque, timeout) = (
            self.home_speed_rad_s.unwrap_or(Self::HOME_SPEED),
            self.home_torque_nm.unwrap_or(Self::HOME_TORQUE),
            self.home_timeout_s.unwrap_or(Self::HOME_TIMEOUT_S),
        );
        if !(0.0 < speed && speed <= MAX_SPEED_RAD_S) {
            return Err(format!(
                "home_speed= must be above 0 and at most {MAX_SPEED_RAD_S} rad/s"
            ));
        }
        if !(0.0 < torque && torque <= safety.max_command) {
            return Err(format!(
                "home_torque= must be above 0 and at most the {} N m command clamp",
                safety.max_command
            ));
        }
        if !(20.0..=5000.0).contains(&self.home_dwell_ms.unwrap_or(Self::HOME_DWELL_MS)) {
            return Err("home_dwell= must be from 20 to 5000 ms".into());
        }
        if !(0.0..=1.0).contains(&self.home_backoff_rad.unwrap_or(Self::HOME_BACKOFF_RAD)) {
            return Err("home_backoff= must be from 0 to 1 rad".into());
        }
        if !(0.0 < self.home_travel_rad.unwrap_or(Self::HOME_TRAVEL_RAD)
            && self.home_travel_rad.unwrap_or(Self::HOME_TRAVEL_RAD) <= 10.0)
        {
            return Err("home_travel= must be above 0 and at most 10 rad".into());
        }
        if !(0.0 < timeout && timeout <= 60.0) {
            return Err("home_timeout= must be above 0 and at most 60 s".into());
        }
        Ok(())
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Joint {
    pub vendor: Vendor,
    pub id: u8,
    pub mode: ControlMode,
    pub bus: usize,
    pub hz: f64,
    /// The cycle within its period this joint is commanded in.
    pub slot: u32,
    /// AK model (of an `ak` or `ak-servo` joint).
    pub model: Option<Model>,
    pub pole_pairs: Option<f64>,
    /// cia402 only: rated torque (N m, object 0x6076), position and velocity user units per rad and rad/s, and the consumer heartbeat time (ms).
    pub rated_nm: Option<f64>,
    pub pos_scale: Option<f64>,
    pub vel_scale: Option<f64>,
    pub guard_ms: Option<f64>,
    /// Host PD gains of a torque joint.
    pub kp: Option<f64>,
    pub kd: Option<f64>,
    pub limits: Limits,
    pub setup: Setup,
}

#[derive(Debug, Clone)]
pub struct Layout {
    /// The version the file was written in; below [`VERSION`] it was migrated.
    pub source_version: u32,
    pub loop_hz: f64,
    pub detection: DetectionPreset,
    /// Nominal-rate budget of each bus, indexed by bus number.
    pub buses: Vec<BusBudget>,
    pub joints: Vec<Joint>,
}

/// Why a layout was refused.
#[derive(Debug, Clone, PartialEq)]
pub enum LayoutError {
    Syntax {
        line: usize,
        what: String,
    },
    Version {
        found: u32,
    },
    Invalid(String),
    Overloaded {
        bus: usize,
        load: f64,
        limit: f64,
        fits: usize,
        joints: usize,
    },
    Queuing {
        bus: usize,
        joint: usize,
        source: QueuingError,
    },
    StopBound {
        bus: usize,
        bound: Duration,
    },
}

impl fmt::Display for LayoutError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let ms = |d: &Duration| d.as_secs_f64() * 1e3;
        match self {
            Self::Syntax { line, what } => write!(f, "line {line}: {what}"),
            Self::Version { found } => write!(
                f,
                "layout version {found}, but this build reads versions {OLDEST} to {VERSION}"
            ),
            Self::Invalid(what) => f.write_str(what),
            Self::Overloaded {
                bus,
                load,
                limit,
                fits,
                joints,
            } => write!(
                f,
                "bus {bus} is overloaded: {joints} joints need {:.1} % of the bus worst case, over the {:.0} % allowed; the first {fits} of them would fit. Move joints to another bus, lower loop_hz or hz, or use CAN FD",
                load * 100.0,
                limit * 100.0
            ),
            Self::Queuing { bus, joint, source } => {
                write!(f, "bus {bus}, joint {joint}: {source}")
            }
            Self::StopBound { bus, bound } => write!(
                f,
                "bus {bus}: a fault takes up to {:.2} ms to reach an e-stop, over the {:.0} ms bound",
                ms(bound),
                ms(&STOP_BOUND)
            ),
        }
    }
}

impl std::error::Error for LayoutError {}

fn syntax(line: usize, what: impl Into<String>) -> LayoutError {
    LayoutError::Syntax {
        line,
        what: what.into(),
    }
}

impl Vendor {
    /// Whether the drive can find its own encoder index on request. Only ODrive can (axis state ENCODER_INDEX_SEARCH, see 'odrive_index'); no codec decodes an index flag for a host-driven search.
    const fn reports_index(self) -> bool {
        matches!(self, Self::Odrive)
    }

    fn parse(s: &str) -> Option<Self> {
        Some(match s {
            "odrive" => Self::Odrive,
            "ak" => Self::Ak,
            "ak-servo" => Self::AkServo,
            "rmd" => Self::Rmd,
            "cia402" => Self::Cia402,
            "generic" => Self::Generic,
            _ => return None,
        })
    }

    fn name(self) -> &'static str {
        match self {
            Self::Odrive => "odrive",
            Self::Ak => "ak",
            Self::AkServo => "ak-servo",
            Self::Rmd => "rmd",
            Self::Cia402 => "cia402",
            Self::Generic => "generic",
        }
    }

    /// Whether the vendor's codec accepts `id` (its own range check).
    fn check_id(self, id: u8) -> Result<(), String> {
        match self {
            Self::Odrive => ODrive::<1>::new([id]).map(drop).map_err(String::from),
            Self::Ak => Ak::<1>::new([id], Range::AK70_10, Gains::default())
                .map(drop)
                .map_err(String::from),
            Self::AkServo => AkServo::<1>::new([id], ServoScale::default())
                .map(drop)
                .map_err(String::from),
            Self::Rmd => Rmd::<1>::new([id], RMD_X8_NM_PER_A, 0)
                .map(drop)
                .map_err(String::from),
            Self::Cia402 => Cia402::<1>::new(
                [id],
                [Units::new(1.0)],
                Guard {
                    consumer_ms: DEFAULT_GUARD_MS,
                },
                1e3,
            )
            .map(drop),
            Self::Generic => Ok(()),
        }
    }

    /// Whether the drive answers each command (its silence is then judged by the sensor timeout) rather than streaming on its own clock.
    fn command_driven(self) -> bool {
        matches!(self, Self::Ak | Self::Rmd | Self::Cia402 | Self::Generic)
    }

    /// What one joint commanded at `hz` puts on the bus, and the detector that watches its drive.
    fn traffic(self, hz: f64, preset: &Detection) -> (AxisTraffic, Detection) {
        match self {
            Self::Odrive => (
                ODrive::<1>::new([1]).expect("node 1").traffic(hz, preset),
                *preset,
            ),
            Self::AkServo => (
                AkServo::<1>::new([1], ServoScale::default())
                    .expect("node 1")
                    .traffic(hz, STATUS_HZ),
                Detection::AK_SERVO,
            ),
            Self::Ak | Self::Rmd | Self::Cia402 | Self::Generic => {
                let stream = Stream {
                    len: 8,
                    hz,
                    extended: false,
                };
                let period = hz.recip();
                let tolerance = SafetyConfig::default().sensor_timeout.as_secs_f64() / period;
                let period = Duration::from_secs_f64(period);
                // CiA 402: the TPDO1 status, the 4-byte TPDO2 velocity and the SYNC (counted per drive, though one serves a bus).
                let background = match self {
                    Self::Cia402 => vec![
                        stream,
                        Stream { len: 4, ..stream },
                        Stream { len: 0, ..stream },
                    ],
                    _ => vec![stream],
                };
                (
                    AxisTraffic {
                        command: stream,
                        background,
                    },
                    Detection {
                        estimate_period: period,
                        heartbeat_period: period,
                        estimate_tolerance: tolerance,
                        heartbeat_tolerance: tolerance,
                    },
                )
            }
        }
    }
}

impl Joint {
    /// Whether the joint opted into the drive's own encoder-index search and the homed gate ('home=index').
    pub fn homes_by_index(&self) -> bool {
        self.setup.home == Some(Method::Index)
    }

    /// The drive-side scaling of a cia402 joint; its rated torque has no safe default, so 'rated=' is required.
    pub fn cia_units(&self) -> Result<Units, String> {
        let rated_nm = self
            .rated_nm
            .ok_or("a cia402 joint needs rated=<N m>, the drive's rated torque (object 0x6076)")?;
        Ok(Units {
            rated_nm,
            pos_per_rad: self.pos_scale.unwrap_or(COUNTS),
            vel_per_rad_s: self.vel_scale.unwrap_or(COUNTS),
        })
    }

    /// The host-death protection of a cia402 joint: the drive's consumer heartbeat time, whole ms.
    pub fn cia_guard(&self) -> Result<Guard, String> {
        let ms = self.guard_ms.unwrap_or(f64::from(DEFAULT_GUARD_MS));
        if ms.fract() != 0.0 || !(1.0..=65535.0).contains(&ms) {
            return Err(format!(
                "guard= is a whole number of ms from 1 to 65535, got {ms}"
            ));
        }
        Ok(Guard {
            consumer_ms: ms as u16,
        })
    }

    /// A cia402 joint's units must be sane, its limits must fit the PDO fields at those units, and its heartbeat time must span two cycles.
    fn cia_checks(&self, safety: &SafetyConfig) -> Result<(), String> {
        let units = self.cia_units()?;
        units.check()?;
        let guard = self.cia_guard()?;
        if f64::from(guard.consumer_ms) * self.hz / 1e3 < 2.0 {
            return Err(format!(
                "guard={} ms is under two cycles at {} Hz",
                guard.consumer_ms, self.hz
            ));
        }
        units.check_limits(
            self.limits.position_rad.unwrap_or(MAX_POSITION_RAD),
            self.limits.speed_rad_s.unwrap_or(MAX_SPEED_RAD_S),
            self.limits.torque_nm.unwrap_or(safety.max_command),
        )
    }

    /// The clamp of this joint's command channel: its limit if given, else the channel's default for its mode.
    fn limit(&self, safety: &SafetyConfig) -> f64 {
        match self.mode {
            ControlMode::Torque => self.limits.torque_nm.unwrap_or(safety.max_command),
            ControlMode::Velocity => self.limits.speed_rad_s.unwrap_or(MAX_SPEED_RAD_S),
            ControlMode::Position => self.limits.position_rad.unwrap_or(MAX_POSITION_RAD),
        }
    }

    /// The AK MIT-mode range of this joint's model.
    fn range(&self) -> Range {
        self.model.unwrap_or(Model::Ak70_10).range()
    }

    /// The servo scale of an `ak-servo` joint: its model's gear ratio and pole pairs.
    fn servo_scale(&self) -> Result<ServoScale, String> {
        let model = self.model.unwrap_or(Model::Ak70_10);
        let pairs = self.pole_pairs.or(model.pole_pairs()).ok_or_else(|| {
            format!(
                "the {}'s pole pairs are not in this build's table: give pole_pairs=N",
                model.name()
            )
        })?;
        Ok(ServoScale::of(model, pairs))
    }

    /// What is wrong with the joint's own fields, whatever the rest of the layout is.
    fn check(&self, safety: &SafetyConfig) -> Result<(), String> {
        let key = match self.mode {
            ControlMode::Torque => "torque",
            ControlMode::Velocity => "speed",
            ControlMode::Position => "position",
        };
        for (other, value) in [
            ("torque", self.limits.torque_nm),
            ("speed", self.limits.speed_rad_s),
            ("position", self.limits.position_rad),
        ] {
            if value.is_some() && other != key {
                return Err(format!(
                    "{other}= does not apply to a {} joint: only {key}= clamps its command",
                    mode_name(self.mode)
                ));
            }
            if value.is_some_and(|v| v <= 0.0) {
                return Err(format!("{other}= must be above zero"));
            }
        }
        if self.mode != ControlMode::Torque && (self.kp.is_some() || self.kd.is_some()) {
            return Err(
                "kp= and kd= are host PD gains of a torque joint; a velocity or position joint is tracked by its drive"
                    .into(),
            );
        }
        if self.kp.is_some_and(|v| v < 0.0) || self.kd.is_some_and(|v| v < 0.0) {
            return Err("kp= and kd= must not be negative".into());
        }
        if self.model.is_some() && !matches!(self.vendor, Vendor::Ak | Vendor::AkServo) {
            return Err(
                "model= names a CubeMars AK model: only ak and ak-servo joints take it".into(),
            );
        }
        if self.vendor == Vendor::Cia402 {
            self.cia_checks(safety)?;
        } else if self.rated_nm.is_some()
            || self.pos_scale.is_some()
            || self.vel_scale.is_some()
            || self.guard_ms.is_some()
        {
            return Err(
                "rated=, pos_scale=, vel_scale= and guard= only apply to a cia402 joint".into(),
            );
        }
        self.setup.check(self.vendor, safety)?;
        if self.pole_pairs.is_some() && self.vendor != Vendor::AkServo {
            return Err("pole_pairs= only applies to an ak-servo joint".into());
        }
        match self.vendor {
            Vendor::Ak => {
                let (range, limit) = (self.range(), self.limit(safety));
                let (what, max) = match self.mode {
                    ControlMode::Torque => ("torque", range.torque_nm),
                    ControlMode::Velocity => ("speed", range.speed_rad_s),
                    ControlMode::Position => ("position", range.position_rad),
                };
                if limit > max {
                    return Err(format!(
                        "the {} limit of {limit} is over the {}'s +-{max} range (set {what}= within it)",
                        what,
                        self.model.unwrap_or(Model::Ak70_10).name()
                    ));
                }
            }
            Vendor::AkServo => {
                self.servo_scale()?;
            }
            _ => {}
        }
        Ok(())
    }
}

/// What a valid layout costs on each bus it uses.
#[derive(Debug, Clone)]
pub struct Plan {
    pub buses: Vec<BusPlan>,
}

#[derive(Debug, Clone, Copy)]
pub struct BusPlan {
    pub bus: usize,
    pub joints: usize,
    pub load: BusLoad,
    /// Cycles in one repeat of the bus's slot schedule, and the most commands any of them carries.
    pub cycles: u32,
    pub peak_commands: usize,
    /// Longest a command waits behind other traffic in its cycle. Reported, not enforced: a command later than its period is allowed (see the one-period deadline rule in the README).
    pub command_response: Duration,
    /// Whether that is within one loop period.
    pub within_period: bool,
    /// Longest from a fault to the e-stop frame, over every joint on the bus.
    pub stop_bound: Duration,
}

impl fmt::Display for Plan {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        writeln!(
            f,
            "| Bus | Joints | Worst-case load | Peak commands per cycle | Worst command response | Within one period | Fault to e-stop |"
        )?;
        writeln!(f, "|---|---|---|---|---|---|---|")?;
        for b in &self.buses {
            writeln!(
                f,
                "| {} | {} | {:.1} % | {} | {:.2} ms | {} | {:.2} ms |",
                b.bus,
                b.joints,
                b.load.utilisation * 100.0,
                b.peak_commands,
                b.command_response.as_secs_f64() * 1e3,
                if b.within_period { "yes" } else { "no" },
                b.stop_bound.as_secs_f64() * 1e3
            )?;
        }
        Ok(())
    }
}

/// Everything a run needs from a validated layout of `N` joints, in the types the loop takes.
#[derive(Debug, Clone, Copy)]
pub struct Runtime<const N: usize> {
    pub modes: [ControlMode; N],
    /// PD on the torque joints, the setpoint passed through on the others.
    pub controller: ModeController<N, PdController<N>>,
    /// Clamp and slew of every command channel, for the watchdog.
    pub channels: [Channel; N],
    pub schedule: Schedule<N>,
    /// The model range of each `ak` joint and the scale of each `ak-servo` joint (the AK70-10's where a joint is another vendor).
    pub ak_ranges: [Range; N],
    pub servo_scales: [ServoScale; N],
    /// Encoder offset, direction and soft limits of each joint, for [`crate::calibration::CalibratedSensor`] and [`crate::calibration::CalibratedMotor`].
    pub calibration: [Calibration; N],
    /// How each joint homes, if the file says.
    pub homing: [Option<homing::Spec>; N],
}

impl Layout {
    /// Bit i set: joint i has home=index, so its codec must be gated on a completed index search ('ODrive::requiring_index').
    pub fn index_joints(&self) -> u64 {
        self.joints
            .iter()
            .enumerate()
            .filter(|(_, j)| j.homes_by_index())
            .fold(0, |m, (i, _)| m | (1 << i))
    }

    /// A shipped preset by name (`mixed-6`, `fd-24x3`, `mixed-rate`), parsed and validated.
    pub fn preset(name: &str) -> Option<Result<Self, LayoutError>> {
        PRESETS
            .iter()
            .find(|p| p.0 == name)
            .map(|p| Self::parse(p.1))
    }

    /// Reads, parses and validates the file at `path`.
    pub fn load(path: &str) -> Result<Self, LayoutError> {
        let text = std::fs::read_to_string(path)
            .map_err(|e| LayoutError::Invalid(format!("{path}: {e}")))?;
        Self::parse(&text)
    }

    /// The layout as a version 2 file with every default written out: a version 1 file migrates by loading it and calling this.
    pub fn to_text(&self) -> String {
        let mut out = format!(
            "layout {VERSION}\nloop_hz {}\ndetection {}\n",
            self.loop_hz,
            self.detection.name()
        );
        for (i, b) in self.buses.iter().enumerate() {
            let _ = match b.framing {
                Framing::Classic => writeln!(out, "bus {i} classic {}", b.bitrate_bps),
                Framing::Fd { data_bitrate_bps } => {
                    writeln!(out, "bus {i} fd {} {data_bitrate_bps}", b.bitrate_bps)
                }
            };
        }
        for (i, j) in self.joints.iter().enumerate() {
            let _ = write!(
                out,
                "joint {i} {} id={} mode={} bus={} hz={} slot={}",
                j.vendor.name(),
                j.id,
                mode_name(j.mode),
                j.bus,
                j.hz,
                j.slot
            );
            if let Some(m) = j.model {
                let _ = write!(out, " model={}", m.name());
            }
            for (key, value) in [
                ("pole_pairs", j.pole_pairs),
                ("rated", j.rated_nm),
                ("pos_scale", j.pos_scale),
                ("vel_scale", j.vel_scale),
                ("guard", j.guard_ms),
                ("kp", j.kp),
                ("kd", j.kd),
                ("torque", j.limits.torque_nm),
                ("speed", j.limits.speed_rad_s),
                ("position", j.limits.position_rad),
                ("offset", j.setup.offset_rad),
                ("dir", j.setup.dir),
                ("min", j.setup.min_rad),
                ("max", j.setup.max_rad),
                ("home_dir", j.setup.home_dir),
                ("home_speed", j.setup.home_speed_rad_s),
                ("home_torque", j.setup.home_torque_nm),
                ("home_timeout", j.setup.home_timeout_s),
                ("home_method", j.setup.home_method.map(f64::from)),
                ("home_backoff", j.setup.home_backoff_rad),
                ("home_travel", j.setup.home_travel_rad),
                ("home_dwell", j.setup.home_dwell_ms),
            ] {
                if let Some(v) = value {
                    let _ = write!(out, " {key}={v}");
                }
            }
            if let Some(method) = j.setup.home {
                let _ = write!(out, " home={}", method_name(method));
            }
            out.push('\n');
        }
        out
    }

    /// Parses `text` and validates it ([`Self::validate`]).
    pub fn parse(text: &str) -> Result<Self, LayoutError> {
        let mut version = None;
        let (mut loop_hz, mut detection) = (None, None);
        let mut buses: Vec<BusBudget> = Vec::new();
        let mut joints: Vec<Joint> = Vec::new();
        let mut explicit: Vec<Option<u32>> = Vec::new();
        for (n, raw) in text.lines().enumerate() {
            let line = n + 1;
            let words: Vec<&str> = raw
                .split('#')
                .next()
                .unwrap_or("")
                .split_whitespace()
                .collect();
            let number = |s: &str, what: &str| {
                s.parse::<u32>().map_err(|_| {
                    syntax(line, format!("{what} must be a whole number, found {s:?}"))
                })
            };
            match words.as_slice() {
                [] => {}
                ["layout", v] => version = Some(number(v, "the version")?),
                _ if version.is_none() => {
                    return Err(syntax(line, "the first line must be `layout <version>`"))
                }
                ["loop_hz", v] => {
                    loop_hz = Some(
                        v.parse::<f64>()
                            .ok()
                            .filter(|h| *h > 0.0)
                            .ok_or_else(|| syntax(line, "loop_hz must be a positive number"))?,
                    )
                }
                ["detection", d] => {
                    detection = Some(DetectionPreset::parse(d).ok_or_else(|| {
                        syntax(
                            line,
                            format!("detection {d:?}: expected odrive, fast or fast1k"),
                        )
                    })?)
                }
                ["bus", i, kind, rates @ ..] => {
                    if number(i, "the bus number")? as usize != buses.len() {
                        return Err(syntax(
                            line,
                            format!(
                                "buses are numbered 0, 1, ... in order; expected bus {}",
                                buses.len()
                            ),
                        ));
                    }
                    buses.push(match (*kind, rates) {
                        ("classic", [bps]) => {
                            BusBudget::new(number(bps, "the bitrate")?, MAX_BUS_UTILISATION)
                        }
                        ("fd", [arb, data]) => BusBudget::fd(
                            number(arb, "the arbitration bitrate")?,
                            number(data, "the data bitrate")?,
                            MAX_BUS_UTILISATION,
                        ),
                        _ => {
                            return Err(syntax(
                                line,
                                "expected `bus I classic BITRATE` or `bus I fd ARBITRATION DATA`",
                            ))
                        }
                    });
                }
                ["joint", i, vendor, fields @ ..] => {
                    if number(i, "the joint number")? as usize != joints.len() {
                        return Err(syntax(
                            line,
                            format!(
                                "joints are numbered 0, 1, ... in order; expected joint {}",
                                joints.len()
                            ),
                        ));
                    }
                    let vendor = Vendor::parse(vendor).ok_or_else(|| {
                        syntax(
                            line,
                            format!(
                                "vendor {vendor:?}: expected odrive, ak, ak-servo, rmd, cia402 or generic"
                            ),
                        )
                    })?;
                    let (joint, slot) =
                        parse_joint(vendor, fields, version.unwrap_or(VERSION), line)?;
                    joints.push(joint);
                    explicit.push(slot);
                }
                [word, ..] => {
                    return Err(syntax(line, format!("unknown line starting with {word:?}")))
                }
            }
        }
        let source_version = match version {
            Some(v @ OLDEST..=VERSION) => v,
            Some(found) => return Err(LayoutError::Version { found }),
            None => {
                return Err(LayoutError::Invalid(
                    "the file is empty: it needs a `layout <version>` line".into(),
                ))
            }
        };
        let mut layout = Self {
            source_version,
            loop_hz: loop_hz.ok_or_else(|| LayoutError::Invalid("loop_hz is missing".into()))?,
            detection: detection.unwrap_or(DetectionPreset::Fast),
            buses,
            joints,
        };
        layout.assign_slots(&explicit);
        layout.validate()?;
        Ok(layout)
    }

    /// Cycles between commands of `joint`, if its rate is a whole divisor of the loop rate.
    pub fn period(&self, joint: &Joint) -> Option<u32> {
        let ratio = self.loop_hz / joint.hz;
        let rounded = ratio.round();
        (rounded >= 1.0 && (ratio - rounded).abs() < 1e-6).then_some(rounded as u32)
    }

    /// Gives every joint without an explicit slot one that spreads its bus's commands over the cycles ([`spread`]).
    fn assign_slots(&mut self, explicit: &[Option<u32>]) {
        for bus in 0..self.buses.len() {
            let on: Vec<(usize, u32)> = (0..self.joints.len())
                .filter(|&j| self.joints[j].bus == bus)
                .filter_map(|j| Some((j, self.period(&self.joints[j])?)))
                .collect();
            let periods: Vec<u32> = on.iter().map(|p| p.1).collect();
            let given: Vec<Option<u32>> = on.iter().map(|&(j, _)| explicit[j]).collect();
            for (&(j, _), slot) in on.iter().zip(spread(&periods, &given)) {
                self.joints[j].slot = slot;
            }
        }
    }

    /// Refuses a CiA 402 joint on a bus that also carries an ODrive or RMD joint whose CAN ids overlap the CANopen ones: the CANopen SYNC (0x080) would be an ODrive's Get_Version request, for one.
    fn check_id_collisions(&self) -> Result<(), LayoutError> {
        for (j, cia) in self
            .joints
            .iter()
            .enumerate()
            .filter(|(_, o)| o.vendor == Vendor::Cia402)
        {
            let ids = cob_ids(cia.id).into_iter().chain(GLOBAL_IDS);
            for (k, other) in self
                .joints
                .iter()
                .enumerate()
                .filter(|(_, o)| o.bus == cia.bus)
            {
                let (lo, hi, what) = match other.vendor {
                    Vendor::Odrive => (
                        u32::from(other.id) << 5,
                        (u32::from(other.id) << 5) | 0x1F,
                        "odrive node",
                    ),
                    Vendor::Rmd => (
                        0x140 + u32::from(other.id),
                        0x140 + u32::from(other.id),
                        "rmd id",
                    ),
                    _ => continue,
                };
                let rmd_reply =
                    (other.vendor == Vendor::Rmd).then_some(0x240 + u32::from(other.id));
                for (name, id) in ids.clone() {
                    if (lo..=hi).contains(&id) || rmd_reply == Some(id) {
                        return Err(LayoutError::Invalid(format!(
                            "joint {j} (cia402 node {}) uses CAN id {id:#05x} ({name}), which joint {k} ({what} {}, ids {lo:#05x} to {hi:#05x}) also uses on bus {}: put them on separate buses",
                            cia.id, other.id, cia.bus
                        )));
                    }
                }
            }
        }
        Ok(())
    }

    /// Checks the joints (ids, buses, rates, slots, gains, limits, models), then every bus against the budget (worst-case load), the queuing
    /// tolerance of every drive stream in every cycle of the bus's slot schedule (late by no more than its detector allows) and the stop bound ([`STOP_BOUND`]).
    pub fn validate(&self) -> Result<Plan, LayoutError> {
        let invalid = |what: String| Err(LayoutError::Invalid(what));
        let safety = SafetyConfig::default();
        if self.joints.is_empty() || self.joints.len() > super::MAX_JOINTS {
            return invalid(format!(
                "a layout needs 1 to {} joints, found {}",
                super::MAX_JOINTS,
                self.joints.len()
            ));
        }
        self.check_id_collisions()?;
        for (j, joint) in self.joints.iter().enumerate() {
            if joint.bus >= self.buses.len() {
                return invalid(format!(
                    "joint {j} is on bus {}, but only {} buses are declared",
                    joint.bus,
                    self.buses.len()
                ));
            }
            if self.source_version < 2 && (joint.hz - self.loop_hz).abs() > f64::EPSILON {
                return invalid(format!(
                    "joint {j} runs at {} Hz, but a version 1 layout commands every joint every cycle at {} Hz (version 2 allows a divisor of it)",
                    joint.hz, self.loop_hz
                ));
            }
            let Some(period) = self.period(joint) else {
                return invalid(format!(
                    "joint {j} runs at {} Hz, which is not a whole divisor of the {} Hz loop (a joint is commanded every kth cycle)",
                    joint.hz, self.loop_hz
                ));
            };
            if joint.slot >= period {
                return invalid(format!(
                    "joint {j}: slot {} is outside its {period} cycles (0 to {})",
                    joint.slot,
                    period - 1
                ));
            }
            joint
                .vendor
                .check_id(joint.id)
                .map_err(|e| LayoutError::Invalid(format!("joint {j}: id {}: {e}", joint.id)))?;
            joint
                .check(&safety)
                .map_err(|e| LayoutError::Invalid(format!("joint {j}: {e}")))?;
            if joint.vendor.command_driven() {
                let replies = safety.sensor_timeout.as_secs_f64() * joint.hz;
                if replies < MIN_REPLIES_IN_SILENCE {
                    return invalid(format!(
                        "joint {j}: at {} Hz its replies come every {:.1} ms, but silence is judged at {:.0} ms: fewer than {MIN_REPLIES_IN_SILENCE} replies fit, so one lost reply would stop the rig. Use at least {:.0} Hz",
                        joint.hz,
                        1e3 / joint.hz,
                        safety.sensor_timeout.as_secs_f64() * 1e3,
                        MIN_REPLIES_IN_SILENCE / safety.sensor_timeout.as_secs_f64()
                    ));
                }
            }
            if let Some(other) = self.joints[..j]
                .iter()
                .position(|o| o.bus == joint.bus && o.vendor == joint.vendor && o.id == joint.id)
            {
                return invalid(format!(
                    "joints {other} and {j} share id {} on bus {}",
                    joint.id, joint.bus
                ));
            }
        }
        let preset = self.detection.detection();
        let mut buses = Vec::new();
        for (bus, budget) in self.buses.iter().enumerate() {
            let on_bus: Vec<usize> = (0..self.joints.len())
                .filter(|&j| self.joints[j].bus == bus)
                .collect();
            if on_bus.is_empty() {
                continue;
            }
            let each: Vec<(AxisTraffic, Detection)> = on_bus
                .iter()
                .map(|&j| self.joints[j].vendor.traffic(self.joints[j].hz, &preset))
                .collect();
            let traffic: Vec<&AxisTraffic> = each.iter().map(|e| &e.0).collect();
            let load = budget.load_of(&traffic);
            if load.utilisation > budget.max_utilisation {
                let fits = (1..=traffic.len())
                    .take_while(|&k| {
                        budget.load_of(&traffic[..k]).utilisation <= budget.max_utilisation
                    })
                    .count();
                return Err(LayoutError::Overloaded {
                    bus,
                    load: load.utilisation,
                    limit: budget.max_utilisation,
                    fits,
                    joints: traffic.len(),
                });
            }
            // Queuing over one repeat of the slot schedule: each cycle has its own set of due commands, and a stream's worst response is its worst over the cycles it is sent in.
            let periods: Vec<u32> = on_bus
                .iter()
                .map(|&j| self.period(&self.joints[j]).unwrap_or(1))
                .collect();
            let cycles = hyperperiod(&periods).ok_or_else(|| {
                LayoutError::Invalid(format!(
                    "bus {bus}: the joints' periods {periods:?} do not repeat within {MAX_HYPERPERIOD} cycles"
                ))
            })?;
            let mut responses: Vec<Responses> = traffic
                .iter()
                .map(|t| Responses {
                    command: Duration::ZERO,
                    background: vec![Duration::ZERO; t.background.len()],
                })
                .collect();
            let (mut delay, mut peak_commands) = (Duration::ZERO, 0);
            for cycle in 0..cycles {
                let due: Vec<bool> = on_bus
                    .iter()
                    .map(|&j| {
                        self.joints[j].slot == cycle % self.period(&self.joints[j]).unwrap_or(1)
                    })
                    .collect();
                peak_commands = peak_commands.max(due.iter().filter(|&&d| d).count());
                let now =
                    budget
                        .responses_slot(&traffic, &due)
                        .map_err(|o| LayoutError::Queuing {
                            bus,
                            joint: on_bus[0],
                            source: QueuingError::Overloaded(o),
                        })?;
                for (worst, r) in responses.iter_mut().zip(now) {
                    worst.command = worst.command.max(r.command);
                    for (w, b) in worst.background.iter_mut().zip(r.background) {
                        *w = (*w).max(b);
                    }
                }
                delay = delay.max(budget.stop_delay_slot(&traffic, &due));
            }
            let mut stop_bound = Duration::ZERO;
            for ((&joint, (t, det)), r) in on_bus.iter().zip(&each).zip(&responses) {
                det.check_responses(budget, r, t)
                    .map_err(|source| LayoutError::Queuing { bus, joint, source })?;
                let b = det.bounds(self.loop_hz, delay);
                stop_bound = stop_bound
                    .max(b.estimates_lost)
                    .max(b.heartbeat_lost)
                    .max(b.axis_error);
            }
            if stop_bound >= STOP_BOUND {
                return Err(LayoutError::StopBound {
                    bus,
                    bound: stop_bound,
                });
            }
            let command_response = responses
                .iter()
                .map(|r| r.command)
                .max()
                .unwrap_or_default();
            buses.push(BusPlan {
                bus,
                joints: on_bus.len(),
                load,
                cycles,
                peak_commands,
                command_response,
                within_period: command_response.as_secs_f64() <= self.loop_hz.recip(),
                stop_bound,
            });
        }
        Ok(Plan { buses })
    }

    /// The loop's types for this layout, which must have exactly `N` joints: modes, the PD and pass-through controller with the joints' gains, the clamp and slew of every channel, the slot schedule and the per-joint AK ranges and servo scales.
    pub fn runtime<const N: usize>(
        &self,
        safety: &SafetyConfig,
    ) -> Result<Runtime<N>, LayoutError> {
        let joints: &[Joint; N] = self.joints.as_slice().try_into().map_err(|_| {
            LayoutError::Invalid(format!(
                "the layout has {} joints, but this build was asked for {N}",
                self.joints.len()
            ))
        })?;
        let modes = joints.each_ref().map(|j| j.mode);
        let pd = PdController {
            kp: joints.each_ref().map(|j| j.kp.unwrap_or(DEFAULT_KP)),
            kd: joints.each_ref().map(|j| j.kd.unwrap_or(DEFAULT_KD)),
        };
        let controller = ModeController::new(pd, modes);
        let mut channels = controller.channels(safety, self.loop_hz);
        for (channel, joint) in channels.iter_mut().zip(joints) {
            channel.max = joint.limit(safety);
        }
        let mut schedule = Schedule::<N>::EVERY_CYCLE;
        for (i, joint) in joints.iter().enumerate() {
            schedule.period[i] = self.period(joint).unwrap_or(1);
            schedule.slot[i] = joint.slot;
        }
        let mut servo_scales = [ServoScale::AK70_10; N];
        for (scale, joint) in servo_scales.iter_mut().zip(joints) {
            if joint.vendor == Vendor::AkServo {
                *scale = joint.servo_scale().map_err(LayoutError::Invalid)?;
            }
        }
        Ok(Runtime {
            modes,
            controller,
            channels,
            schedule,
            ak_ranges: joints.each_ref().map(Joint::range),
            calibration: joints.each_ref().map(|j| j.setup.calibration()),
            homing: joints.each_ref().map(|j| j.setup.homing()),
            servo_scales,
        })
    }
}

fn method_name(method: Method) -> &'static str {
    match method {
        Method::Current => "current",
        Method::Index => "index",
        Method::HardStop => "stop",
    }
}

fn mode_name(mode: ControlMode) -> &'static str {
    match mode {
        ControlMode::Torque => "torque",
        ControlMode::Velocity => "velocity",
        ControlMode::Position => "position",
    }
}

/// One joint line's fields; version 1 knows only `id`, `mode`, `bus` and `hz`. Also returns the slot if the line gave one.
fn parse_joint(
    vendor: Vendor,
    fields: &[&str],
    version: u32,
    line: usize,
) -> Result<(Joint, Option<u32>), LayoutError> {
    let mut joint = Joint {
        vendor,
        id: 0,
        mode: ControlMode::Torque,
        bus: 0,
        hz: 0.0,
        slot: 0,
        model: None,
        pole_pairs: None,
        rated_nm: None,
        pos_scale: None,
        vel_scale: None,
        guard_ms: None,
        setup: Setup::default(),
        kp: None,
        kd: None,
        limits: Limits::default(),
    };
    let (mut required, mut slot, mut seen) =
        (["id", "mode", "bus", "hz"].to_vec(), None, Vec::new());
    for field in fields {
        let (key, v) = field
            .split_once('=')
            .ok_or_else(|| syntax(line, format!("{field:?}: expected key=value")))?;
        if seen.contains(&key) {
            return Err(syntax(line, format!("{key}= is given twice")));
        }
        seen.push(key);
        required.retain(|r| *r != key);
        let float = || {
            v.parse::<f64>()
                .ok()
                .filter(|x| x.is_finite())
                .ok_or_else(|| syntax(line, format!("{key} must be a number, found {v:?}")))
        };
        let whole = |max: u64| {
            v.parse::<u64>().ok().filter(|&x| x <= max).ok_or_else(|| {
                syntax(
                    line,
                    format!("{key} must be a whole number up to {max}, found {v:?}"),
                )
            })
        };
        match key {
            "id" => joint.id = whole(255)? as u8,
            "mode" => {
                joint.mode = match v {
                    "torque" => ControlMode::Torque,
                    "velocity" => ControlMode::Velocity,
                    "position" => ControlMode::Position,
                    other => {
                        return Err(syntax(
                            line,
                            format!("mode {other:?}: expected torque, velocity or position"),
                        ))
                    }
                }
            }
            "bus" => joint.bus = whole(u32::MAX.into())? as usize,
            "hz" => {
                joint.hz = float()?;
                if joint.hz <= 0.0 {
                    return Err(syntax(line, "hz must be above zero"));
                }
            }
            "slot" | "kp" | "kd" | "torque" | "speed" | "position" | "model" | "pole_pairs" | "rated" | "pos_scale" | "vel_scale" | "guard" | "offset" | "dir" | "min" | "max" | "home" | "home_dir" | "home_speed" | "home_torque" | "home_timeout" | "home_method" | "home_backoff" | "home_travel" | "home_dwell"
                if version < 2 =>
            {
                return Err(syntax(line, format!("{key}= needs layout version 2")))
            }
            "slot" => slot = Some(whole(u32::MAX.into())? as u32),
            "kp" => joint.kp = Some(float()?),
            "kd" => joint.kd = Some(float()?),
            "torque" => joint.limits.torque_nm = Some(float()?),
            "speed" => joint.limits.speed_rad_s = Some(float()?),
            "position" => joint.limits.position_rad = Some(float()?),
            "pole_pairs" => joint.pole_pairs = Some(float()?),
            "rated" => joint.rated_nm = Some(float()?),
            "pos_scale" => joint.pos_scale = Some(float()?),
            "vel_scale" => joint.vel_scale = Some(float()?),
            "guard" => joint.guard_ms = Some(float()?),
            "offset" => joint.setup.offset_rad = Some(float()?),
            "dir" => joint.setup.dir = Some(float()?),
            "min" => joint.setup.min_rad = Some(float()?),
            "max" => joint.setup.max_rad = Some(float()?),
            "home_dir" => joint.setup.home_dir = Some(float()?),
            "home_speed" => joint.setup.home_speed_rad_s = Some(float()?),
            "home_torque" => joint.setup.home_torque_nm = Some(float()?),
            "home_timeout" => joint.setup.home_timeout_s = Some(float()?),
            "home_backoff" => joint.setup.home_backoff_rad = Some(float()?),
            "home_travel" => joint.setup.home_travel_rad = Some(float()?),
            "home_dwell" => joint.setup.home_dwell_ms = Some(float()?),
            "home_method" => {
                let m = float()?;
                if m.fract() != 0.0 || !(-128.0..=127.0).contains(&m) {
                    return Err(syntax(line, "home_method must be a whole number from -128 to 127"));
                }
                joint.setup.home_method = Some(m as i8)
            }
            "home" => {
                joint.setup.home = Some(match v {
                    "current" => Method::Current,
                    "index" => Method::Index,
                    "stop" => Method::HardStop,
                    other => return Err(syntax(line, format!("home {other:?}: expected current, index or stop"))),
                })
            }
            "model" => {
                joint.model = Some(Model::parse(v).ok_or_else(|| {
                    let known: Vec<&str> = Model::ALL.iter().map(|m| m.name()).collect();
                    syntax(line, format!("model {v:?}: expected one of {}", known.join(", ")))
                })?)
            }
            other => {
                return Err(syntax(
                    line,
                    format!("unknown joint field {other:?}: expected id, mode, bus, hz, slot, kp, kd, torque, speed, position, model, pole_pairs, rated, pos_scale, vel_scale, guard, offset, dir, min, max, home, home_dir, home_speed, home_torque or home_timeout"),
                ))
            }
        }
    }
    if let Some(missing) = required.first() {
        return Err(syntax(line, format!("the joint needs {missing}=...")));
    }
    Ok((joint, slot))
}
