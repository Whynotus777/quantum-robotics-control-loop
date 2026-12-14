//! The bring-up homing stage: gives every joint a homed reference before anything moves, by the drive's own encoder-index search (ODrive), by CiA 402 homing mode (object 0x6098 with the configured method), or by taking the current position, and reports where each joint ended up; the first joint that cannot home stops the stage so the sequence fails closed.

use std::time::{Duration, Instant};

use super::cia402;
use super::home_bus::{home, Homed as Outcome};
use super::layout::{Joint, Layout, Vendor};
use super::odrive::AxisState;
use super::odrive::ODrive;
use super::odrive_endpoints::{iq_rate_from_flat, read_version, resolve_flat};
use super::odrive_index::{clear_errors_confirmed, home_by_index};
use super::socket::{RxFilter, SocketBus};
use super::{CanMotor, CanSensor, ControlMode, FrameBus, JointCodec};
use crate::clock::SystemClock;
use crate::homing::Method;
use crate::traits::SensorInput;

/// How a drive's measured current reaches the host: the flat-endpoint id of its 'iq_msg_rate_ms' (from the firmware's endpoint file), the stream period and the torque per amp.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Iq {
    pub endpoint: u16,
    pub rate_ms: u32,
    pub nm_per_amp: f64,
}

/// The Get_Iq setup for a layout that homes an ODrive by hard stop, read from the firmware's endpoint file ('spec': its text or 'bundled') against the version the drive reports; none when no joint needs it. Fails closed, before any axis moves, when the file, the torque constant or the parameter is missing.
pub fn iq_for(
    iface: &str,
    layout: &Layout,
    spec: Option<&str>,
    nm_per_amp: Option<f64>,
) -> Result<Option<Iq>, String> {
    let Some(j) = layout
        .joints
        .iter()
        .find(|j| j.vendor == Vendor::Odrive && j.setup.home == Some(Method::HardStop))
    else {
        return Ok(None);
    };
    let spec = spec.ok_or("home=stop reads the drive's current: give --endpoints (a flat_endpoints.json or 'bundled') so its Get_Iq stream can be switched on")?;
    let nm_per_amp = nm_per_amp.filter(|k| *k > 0.0 && k.is_finite()).ok_or("home=stop reads the drive's current as torque: give --nm-per-amp, the joint's torque per amp (8.27 / KV for an ODrive)")?;
    let mut bus =
        SocketBus::open(iface, &[RxFilter { id: 0, mask: 0 }]).map_err(|e| e.to_string())?;
    let version =
        read_version(&mut bus, j.id, Duration::from_secs(1)).map_err(|e| e.to_string())?;
    let endpoint = iq_rate_from_flat(resolve_flat(spec, version)?, version)?;
    Ok(Some(Iq {
        endpoint,
        rate_ms: 10,
        nm_per_amp,
    }))
}

/// [iq_for] for a rig with one interface per bus ('ifaces[b]' is bus b): asks the drive that needs the current, on its own bus.
pub fn iq_for_buses(
    ifaces: &[String],
    layout: &Layout,
    spec: Option<&str>,
    nm_per_amp: Option<f64>,
) -> Result<Option<Iq>, String> {
    let on = layout
        .joints
        .iter()
        .find(|j| j.vendor == Vendor::Odrive && j.setup.home == Some(Method::HardStop))
        .map_or(0, |j| j.bus);
    let iface = ifaces
        .get(on)
        .ok_or_else(|| format!("bus {on} has no interface"))?;
    iq_for(iface, layout, spec, nm_per_amp)
}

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
pub fn run(iface: &str, layout: &Layout, iq: Option<Iq>) -> Result<Vec<Homed>, String> {
    run_on(&[iface.to_string()], layout, iq)
}

/// [run] for a rig with one interface per bus: each joint homes over the interface of its own bus.
pub fn run_on(ifaces: &[String], layout: &Layout, iq: Option<Iq>) -> Result<Vec<Homed>, String> {
    layout
        .joints
        .iter()
        .enumerate()
        .map(|(i, j)| {
            let t = Instant::now();
            let iface = ifaces
                .get(j.bus)
                .ok_or_else(|| format!("joint {i} did not home: bus {} has no interface", j.bus))?;
            let (method, before, after) =
                home_one(iface, j, iq).map_err(|e| format!("joint {i} did not home: {e}"))?;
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
fn home_one(iface: &str, j: &Joint, iq: Option<Iq>) -> Result<(String, f64, f64), String> {
    let any = [RxFilter { id: 0, mask: 0 }];
    match (j.vendor, j.setup.home, j.setup.home_method) {
        (Vendor::Odrive, Some(Method::Index), _) => {
            let codec = ODrive::<1>::new([j.id]).map_err(str::to_string)?;
            let before = position(iface, codec)?;
            let mut bus = SocketBus::open(iface, &any).map_err(|e| e.to_string())?;
            // Commissioning's e-stop drill leaves the e-stop latched; the search is refused until it is cleared.
            clear_errors_confirmed(&codec, &mut bus, Duration::from_secs(1))
                .map_err(|e| format!("the latched e-stop did not clear: {e}"))?;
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
        (Vendor::Odrive, Some(Method::HardStop), _) => hard_stop(iface, j, iq),
        _ => Err(
            "no homing configured (home=index for an ODrive, home_method= for a CiA 402 drive)"
                .into(),
        ),
    }
}

/// Presses an armed ODrive slowly against its stop at the layout's torque cap and speed cap, backs off the configured distance and takes that as home. The axis is idled afterwards, and on any failure.
fn hard_stop(iface: &str, j: &Joint, iq: Option<Iq>) -> Result<(String, f64, f64), String> {
    let plain = ODrive::<1>::new([j.id]).map_err(str::to_string)?;
    let codec = match iq {
        Some(i) => ODrive::<1>::with_torque_constants([j.id], [i.nm_per_amp])
            .map_err(str::to_string)?
            .with_iq_stream(i.endpoint, i.rate_ms),
        None => plain,
    };
    let spec = j.setup.homing().ok_or("no homing configured")?;
    let mut setup =
        SocketBus::open(iface, &[RxFilter { id: 0, mask: 0 }]).map_err(|e| e.to_string())?;
    clear_errors_confirmed(&codec, &mut setup, Duration::from_secs(1))
        .map_err(|e| format!("the latched e-stop did not clear: {e}"))?;
    for f in codec.arm(0, ControlMode::Torque) {
        setup.send(&f).map_err(|e| e.kind.to_string())?;
    }
    let filters: Vec<RxFilter> = codec
        .feedback_filters()
        .into_iter()
        .map(|(id, mask)| RxFilter { id, mask })
        .collect();
    let (rx, tx) = SocketBus::open_pair(iface, &filters).map_err(|e| e.to_string())?;
    let mut sensor = CanSensor::<_, _, 1>::new(rx, codec, Duration::from_millis(50));
    sensor
        .wait_for_feedback(Duration::from_secs(2))
        .map_err(|e| e.kind.to_string())?;
    let before = sensor.read().map_err(|e| e.kind.to_string())?.values[0];
    let mut motor = CanMotor::<_, _, 1>::new(tx, codec).with_modes([ControlMode::Torque]);
    let outcome = home(
        &SystemClock::default(),
        &mut sensor,
        &mut motor,
        spec,
        250.0,
    );
    let _ = setup.send(&codec.set_axis_state(0, AxisState::Idle));
    match outcome {
        Outcome::Done { zero_rad } => Ok((
            format!("odrive hard stop, backed off {:.3} rad", spec.backoff_rad),
            before,
            zero_rad,
        )),
        Outcome::Aborted(a) => Err(format!("no hard stop found: {a:?}")),
        Outcome::Io(e) => Err(format!("bus failed while homing: {e}")),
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
