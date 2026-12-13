//! A versioned joint and bus layout file (one line per joint: vendor, mode, bus, id, rate), checked at load against the bus budget, the queuing tolerances of each drive stream and the stop bound, so an overloaded or late layout is refused with the number that breaks before any drive is touched.
//!
//! ```text
//! layout 1                          # format version; other majors are refused
//! loop_hz 1000
//! detection fast1k                  # odrive | fast | fast1k: how fast ODrive faults must be seen
//! bus 0 fd 1000000 5000000          # bus I classic BITRATE | fd ARBITRATION DATA
//! joint 0 odrive id=1 mode=torque bus=0 hz=1000
//! ```
//!
//! Vendors are `odrive`, `ak` (MIT mode), `ak-servo`, `rmd` and `generic`; modes are `torque`, `velocity` and `position`. Every joint is
//! commanded once per loop cycle, so a joint's `hz` must equal `loop_hz`.

use std::fmt;
use std::time::Duration;

use super::ak_servo::{AkServo, ServoScale, STATUS_HZ};
use super::bus_load::{AxisTraffic, BusBudget, BusLoad, Stream};
use super::cubemars::{Ak, Gains, Range};
use super::detection::Detection;
use super::myactuator::{Rmd, RMD_X8_NM_PER_A};
use super::odrive::ODrive;
use super::queuing::QueuingError;
use super::scenarios::MAX_BUS_UTILISATION;
use super::ControlMode;
use crate::safety::SafetyConfig;

/// The layout format major this build reads.
pub const VERSION: u32 = 1;
/// Every fault class must be seen and the drives stopped within this (the repo's 20 ms bound).
pub const STOP_BOUND: Duration = Duration::from_millis(20);

/// The shipped presets, also readable as files under `layouts/`.
pub const PRESETS: [(&str, &str); 2] = [
    ("mixed-6", include_str!("../../layouts/mixed-6.layout")),
    ("fd-24x3", include_str!("../../layouts/fd-24x3.layout")),
];

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Vendor {
    Odrive,
    Ak,
    AkServo,
    Rmd,
    Generic,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Joint {
    pub vendor: Vendor,
    pub id: u8,
    pub mode: ControlMode,
    pub bus: usize,
    pub hz: f64,
}

#[derive(Debug, Clone)]
pub struct Layout {
    pub loop_hz: f64,
    pub detection: Detection,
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
                "layout version {found}, but this build reads version {VERSION}"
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
                "bus {bus} is overloaded: {joints} joints need {:.1} % of the bus worst case, over the {:.0} % allowed; the first {fits} of them would fit. Move joints to another bus, lower loop_hz or use CAN FD",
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
    fn parse(s: &str) -> Option<Self> {
        Some(match s {
            "odrive" => Self::Odrive,
            "ak" => Self::Ak,
            "ak-servo" => Self::AkServo,
            "rmd" => Self::Rmd,
            "generic" => Self::Generic,
            _ => return None,
        })
    }

    /// Whether the vendor's codec accepts `id` (its own range check).
    fn check_id(self, id: u8) -> Result<(), &'static str> {
        match self {
            Self::Odrive => ODrive::<1>::new([id]).map(drop),
            Self::Ak => Ak::<1>::new([id], Range::AK70_10, Gains::default()).map(drop),
            Self::AkServo => AkServo::<1>::new([id], ServoScale::default()).map(drop),
            Self::Rmd => Rmd::<1>::new([id], RMD_X8_NM_PER_A, 0).map(drop),
            Self::Generic => Ok(()),
        }
    }

    /// What one joint puts on the bus at `loop_hz`, and the detector that watches its drive.
    fn traffic(self, loop_hz: f64, preset: &Detection) -> (AxisTraffic, Detection) {
        match self {
            Self::Odrive => (
                ODrive::<1>::new([1])
                    .expect("node 1")
                    .traffic(loop_hz, preset),
                *preset,
            ),
            Self::AkServo => (
                AkServo::<1>::new([1], ServoScale::default())
                    .expect("node 1")
                    .traffic(loop_hz, STATUS_HZ),
                Detection::AK_SERVO,
            ),
            // Command-driven drives answer each command: silence is judged by the sensor timeout of the safety config.
            Self::Ak | Self::Rmd | Self::Generic => {
                let stream = Stream {
                    len: 8,
                    hz: loop_hz,
                    extended: false,
                };
                let period = loop_hz.recip();
                let tolerance = SafetyConfig::default().sensor_timeout.as_secs_f64() / period;
                let period = Duration::from_secs_f64(period);
                (
                    AxisTraffic {
                        command: stream,
                        background: vec![stream],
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
    /// Longest a command waits behind other traffic. Reported, not enforced: a command later than its period is allowed (see the one-period deadline rule in the README).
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
            "| Bus | Joints | Worst-case load | Worst command response | Within one period | Fault to e-stop |"
        )?;
        writeln!(f, "|---|---|---|---|---|---|")?;
        for b in &self.buses {
            writeln!(
                f,
                "| {} | {} | {:.1} % | {:.2} ms | {} | {:.2} ms |",
                b.bus,
                b.joints,
                b.load.utilisation * 100.0,
                b.command_response.as_secs_f64() * 1e3,
                if b.within_period { "yes" } else { "no" },
                b.stop_bound.as_secs_f64() * 1e3
            )?;
        }
        Ok(())
    }
}

impl Layout {
    /// A shipped preset by name (`mixed-6`, `fd-24x3`), parsed and validated.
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

    /// Parses `text` and validates it ([`Self::validate`]).
    pub fn parse(text: &str) -> Result<Self, LayoutError> {
        let mut version = None;
        let (mut loop_hz, mut detection) = (None, None);
        let mut buses: Vec<BusBudget> = Vec::new();
        let mut joints: Vec<Joint> = Vec::new();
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
                    detection = Some(match *d {
                        "odrive" => Detection::ODRIVE_DEFAULT,
                        "fast" => Detection::FAST,
                        "fast1k" => Detection::FAST_1KHZ,
                        other => {
                            return Err(syntax(
                                line,
                                format!("detection {other:?}: expected odrive, fast or fast1k"),
                            ))
                        }
                    })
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
                                "vendor {vendor:?}: expected odrive, ak, ak-servo, rmd or generic"
                            ),
                        )
                    })?;
                    let field = |key: &str| {
                        fields
                            .iter()
                            .find_map(|f| f.strip_prefix(key).and_then(|v| v.strip_prefix('=')))
                            .ok_or_else(|| syntax(line, format!("the joint needs {key}=...")))
                    };
                    let mode = match field("mode")? {
                        "torque" => ControlMode::Torque,
                        "velocity" => ControlMode::Velocity,
                        "position" => ControlMode::Position,
                        other => {
                            return Err(syntax(
                                line,
                                format!("mode {other:?}: expected torque, velocity or position"),
                            ))
                        }
                    };
                    joints.push(Joint {
                        vendor,
                        id: field("id")?
                            .parse()
                            .map_err(|_| syntax(line, "id must be a number from 0 to 255"))?,
                        mode,
                        bus: number(field("bus")?, "the bus")? as usize,
                        hz: field("hz")?
                            .parse()
                            .map_err(|_| syntax(line, "hz must be a number"))?,
                    });
                }
                [word, ..] => {
                    return Err(syntax(line, format!("unknown line starting with {word:?}")))
                }
            }
        }
        match version {
            Some(VERSION) => {}
            Some(found) => return Err(LayoutError::Version { found }),
            None => {
                return Err(LayoutError::Invalid(
                    "the file is empty: it needs a `layout <version>` line".into(),
                ))
            }
        }
        let layout = Self {
            loop_hz: loop_hz.ok_or_else(|| LayoutError::Invalid("loop_hz is missing".into()))?,
            detection: detection.unwrap_or(Detection::FAST),
            buses,
            joints,
        };
        layout.validate()?;
        Ok(layout)
    }

    /// Checks the joints (ids, buses, rates), then every bus against the budget (worst-case load), the queuing tolerance of every drive
    /// stream (late by no more than its detector allows) and the stop bound ([`STOP_BOUND`]).
    pub fn validate(&self) -> Result<Plan, LayoutError> {
        let invalid = |what: String| Err(LayoutError::Invalid(what));
        if self.joints.is_empty() || self.joints.len() > super::MAX_JOINTS {
            return invalid(format!(
                "a layout needs 1 to {} joints, found {}",
                super::MAX_JOINTS,
                self.joints.len()
            ));
        }
        for (j, joint) in self.joints.iter().enumerate() {
            if joint.bus >= self.buses.len() {
                return invalid(format!(
                    "joint {j} is on bus {}, but only {} buses are declared",
                    joint.bus,
                    self.buses.len()
                ));
            }
            if (joint.hz - self.loop_hz).abs() > f64::EPSILON {
                return invalid(format!(
                    "joint {j} runs at {} Hz, but the loop commands every joint every cycle at {} Hz",
                    joint.hz, self.loop_hz
                ));
            }
            joint
                .vendor
                .check_id(joint.id)
                .map_err(|e| LayoutError::Invalid(format!("joint {j}: id {}: {e}", joint.id)))?;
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
                .map(|&j| self.joints[j].vendor.traffic(self.loop_hz, &self.detection))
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
            let responses = budget
                .responses_mixed(&traffic)
                .map_err(|o| LayoutError::Queuing {
                    bus,
                    joint: on_bus[0],
                    source: QueuingError::Overloaded(o),
                })?;
            let delay = budget.stop_delay_of(&traffic);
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
                command_response,
                within_period: command_response.as_secs_f64() <= self.loop_hz.recip(),
                stop_bound,
            });
        }
        Ok(Plan { buses })
    }
}
