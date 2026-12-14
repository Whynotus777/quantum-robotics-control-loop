//! The bring-up homing stage: gives every joint a homed reference before anything moves, by the drive's own encoder-index search (ODrive), by CiA 402 homing mode (object 0x6098 with the configured method), or by taking the current position, and reports where each joint ended up; the first joint that cannot home stops the stage so the sequence fails closed.

use std::time::{Duration, Instant};

use super::cia402;
use super::layout::{Joint, Layout, Vendor};
use super::odrive::ODrive;
use super::odrive_index::home_by_index;
use super::socket::{RxFilter, SocketBus};
use super::{CanSensor, FrameBus, JointCodec};
use crate::homing::Method;
use crate::traits::SensorInput;

/// One joint's homing result.
#[derive(Debug, Clone, PartialEq)]
pub struct Homed {
    pub joint: usize,
    pub method: String,
    /// Where the joint reads after homing (rad), the reference the move starts from.
    pub position_rad: f64,
    /// How far the reading moved while homing (rad): the offset the index or home switch was found at.
    pub offset_rad: f64,
    pub ms: f64,
}

impl Homed {
    pub fn line(&self) -> String {
        format!(
            "joint {} {}: at {:.4} rad, offset found {:.4} rad, {:.0} ms",
            self.joint, self.method, self.position_rad, self.offset_rad, self.ms
        )
    }
}

/// Homes the layout's joints one after another over 'iface'; Err names the first joint that did not home.
pub fn run(iface: &str, layout: &Layout) -> Result<Vec<Homed>, String> {
    layout
        .joints
        .iter()
        .enumerate()
        .map(|(i, j)| {
            let t = Instant::now();
            let (method, before, after) =
                home_one(iface, j).map_err(|e| format!("joint {i} did not home: {e}"))?;
            Ok(Homed {
                joint: i,
                method,
                position_rad: after,
                offset_rad: after - before,
                ms: t.elapsed().as_secs_f64() * 1e3,
            })
        })
        .collect()
}

/// The method used, and the joint's reading before and after.
fn home_one(iface: &str, j: &Joint) -> Result<(String, f64, f64), String> {
    let any = [RxFilter { id: 0, mask: 0 }];
    match (j.vendor, j.setup.home, j.setup.home_method) {
        (Vendor::Odrive, Some(Method::Index), _) => {
            let codec = ODrive::<1>::new([j.id]).map_err(str::to_string)?;
            let before = position(iface, codec)?;
            let mut bus = SocketBus::open(iface, &any).map_err(|e| e.to_string())?;
            // Commissioning's e-stop drill leaves the e-stop latched; the search is refused until it is cleared.
            bus.send(&codec.clear_errors(0))
                .map_err(|e| e.kind.to_string())?;
            std::thread::sleep(Duration::from_millis(30));
            home_by_index(codec, 1, &mut bus, j.setup.index_timeout())
                .map_err(|(_, why)| format!("no encoder index: {why}"))?;
            Ok((
                "odrive encoder index".into(),
                before,
                position(iface, codec)?,
            ))
        }
        (Vendor::Cia402, _, Some(method)) => {
            let units = j.cia_units()?;
            let mut bus = SocketBus::open(iface, &any).map_err(|e| e.to_string())?;
            let before = cia402::read_object(&mut bus, j.id, 0x6064, 0, Duration::from_millis(500))
                .map_err(|e| e.to_string())?;
            let after =
                cia402::home_by_sdo(&mut bus, j.id, method, &units, j.setup.index_timeout())?;
            Ok((
                format!("cia402 homing method {method}"),
                f64::from(before as i32) / units.pos_per_rad,
                after,
            ))
        }
        (Vendor::Odrive, Some(Method::Current), _) => {
            let p = position(iface, ODrive::<1>::new([j.id]).map_err(str::to_string)?)?;
            Ok(("odrive current position".into(), p, p))
        }
        (_, Some(Method::HardStop), _) => {
            Err("hard-stop homing is not wired into bring-up yet".into())
        }
        _ => Err(
            "no homing configured (home=index for an ODrive, home_method= for a CiA 402 drive)"
                .into(),
        ),
    }
}

/// The joint's latest reported position (rad), read from its feedback frames.
fn position<C: JointCodec + Copy>(iface: &str, codec: C) -> Result<f64, String> {
    let filters: Vec<RxFilter> = codec
        .feedback_filters()
        .into_iter()
        .map(|(id, mask)| RxFilter { id, mask })
        .collect();
    let (bus, _) = SocketBus::open_pair(iface, &filters).map_err(|e| e.to_string())?;
    let mut sensor = CanSensor::<_, _, 1>::new(bus, codec, Duration::from_millis(50));
    let end = Instant::now() + Duration::from_millis(200);
    let mut last = None;
    while Instant::now() < end {
        if let Ok(s) = sensor.read() {
            last = Some(s.values[0]);
        }
    }
    last.ok_or_else(|| "no position feedback".to_string())
}
