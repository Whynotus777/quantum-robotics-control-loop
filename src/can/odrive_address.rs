//! Finds the ODrives on a CAN bus by serial number and gives each a node id, so a new drive (node id 0x3f, silent) can be addressed before the loop runs; `plan_assign` shows the frame without sending it.

use std::time::Duration;

use super::odrive::{decode_address, encode_address_assign, encode_address_enumerate};
use super::{Frame, FrameBus};
use crate::traits::IoError;

/// Every distinct (node id, serial) that answers an Address request within `window`.
pub fn enumerate<B: FrameBus>(bus: &mut B, window: Duration) -> Result<Vec<(u8, u64)>, IoError> {
    bus.send(&encode_address_enumerate())?;
    let end = bus.now() + window;
    let mut found = Vec::new();
    while let Some(left) = end
        .checked_duration_since(bus.now())
        .filter(|d| !d.is_zero())
    {
        let Some(f) = bus.recv(left)? else { break };
        if let Some(drive) = decode_address(&f).filter(|d| !found.contains(d)) {
            found.push(drive);
        }
    }
    Ok(found)
}

/// The frame that gives the drive with this serial the node id, without sending it.
pub fn plan_assign(serial: u64, node: u8) -> Result<Frame, &'static str> {
    encode_address_assign(node, serial)
}

/// Sends the assignment, then enumerates again: Ok only if that serial now answers at `node`.
pub fn assign<B: FrameBus>(
    bus: &mut B,
    serial: u64,
    node: u8,
    window: Duration,
) -> Result<Result<(), String>, IoError> {
    let frame = match plan_assign(serial, node) {
        Ok(f) => f,
        Err(why) => return Ok(Err(why.to_string())),
    };
    if enumerate(bus, window)?
        .iter()
        .any(|&(n, s)| n == node && s != serial)
    {
        return Ok(Err(format!(
            "node id {node} already belongs to another drive"
        )));
    }
    bus.send(&frame)?;
    let now = enumerate(bus, window)?;
    Ok(if now.contains(&(node, serial)) {
        Ok(())
    } else {
        Err(format!(
            "serial {serial:#x} did not answer at node {node}: saw {now:x?}"
        ))
    })
}
