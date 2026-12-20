//! The bench bring-up as one command: bench check, commissioning, a jerk-limited three-axis S-curve move at 1 kHz under the coordinated safe stop, and a rest check, stopping at the first stage that fails and printing one control.bench_bringup/1 JSON report. Usage: bench_bringup --can can0[,can1,...] --layout bench.layout --target 0.8,-0.4,0.5 [--feedback 0x29,0x49,0x69[;0x701,...]] [--vmax 1.5] [--amax 3] [--jmax 20] [--yes] [--timing enforce|report] [--endpoints flat_endpoints.json|bundled] [--nm-per-amp KT] [--search-first]; one interface per bus, in bus order (one vendor per bus), and one feedback list per bus separated by ';'; without --yes commissioning asks you to type yes before any axis moves.
#![cfg(all(feature = "socketcan", target_os = "linux"))]

use std::io::BufRead;

use quantum_control_core::bringup::{run, Bus, Config, AXES};
use quantum_control_core::can::home_stage::iq_for_buses;
use quantum_control_core::can::layout::Layout;
use quantum_control_core::can::odrive_endpoints::BUNDLED_SPEC;
use quantum_control_core::commission::Options;
use quantum_control_core::trajectory::JointLimits;

/// The control.bench_bringup/1 reports among a directory's .json files, in sorted filename order, each with its path; files that are not such reports are skipped.
// A saved report's verdict is "pass" or "fail"; any other value was read as a failure and printed as is, so offline --summary, --trend and --diff reject it by file name.
// A saved report's stages, when present, is an array; any other value rendered as a report with no stages, so offline --summary, --trend and --diff reject it by file name.
// A saved report's stages array holds one object per stage; an entry that is not an object rendered as a "?" stage, so offline --summary, --trend and --diff reject it by file name and index.
// A stage's jog_worst_wait_us, when present, is an array of non-negative integer microseconds; any other value dropped the waits, so a jog-wait budget read "no bus exceeded" and passed. Offline --summary, --trend and --diff reject it by file name.
// A report's bus_ifaces, when present, is an array of interface names; any other value was ignored, so --bus IFACE said the name matched no bus. Offline --summary, --trend and --diff reject it by file name.
// A stage object names its stage with a string; a missing or non-string stage name rendered as "?", so offline --summary, --trend and --diff reject it by file name and index.
// A stage object records its status as a string; a missing or non-string status rendered as "?", so offline --summary, --trend and --diff reject it by file name and index.
// A bus_ifaces entry is a non-empty, unpadded interface name; an empty or blank one, or one with leading or trailing whitespace, made --bus IFACE say the name matched no bus, so offline --summary, --trend and --diff reject it by file name and index.
// A stage appears at most once in a report; a repeated stage, such as a second commission, was printed twice, --trend counted it twice and --diff compared only the first, hiding a failed repeat. Offline --summary, --trend and --diff reject it by file name and index.
// A bus_ifaces list names each interface once; a repeated name such as ["vcan0", "vcan0"] made --bus IFACE quietly pick the first bus, so offline --summary, --trend and --diff reject it by file name and index.
// A stop_reason string has no leading or trailing whitespace; a padded one such as " completed" printed with the extra space, so offline --summary, --trend and --diff reject it by file name.
// A report whose verdict is "pass" has no failed stage; one that did was summarized as a pass and exited 0 while listing the failed stage, so offline --summary, --trend and --diff reject it by file name and index.
fn pass_with_failed_stage(v: &serde_json::Value) -> Option<usize> {
    if v.get("verdict").and_then(|x| x.as_str()) != Some("pass") {
        return None;
    }
    v.get("stages")
        .and_then(|s| s.as_array())?
        .iter()
        .position(|e| e.get("status").and_then(|s| s.as_str()) == Some("fail"))
}

// A stage's jog_worst_wait_us, when present, holds one wait per bus; an empty array printed "jog worst wait per bus (us): []" and a jog-wait budget read "no bus exceeded" and passed, so offline --summary, --trend and --diff reject it by file name and index.
fn empty_jog_waits(v: &serde_json::Value) -> Option<usize> {
    v.get("stages").and_then(|s| s.as_array()).and_then(|a| {
        a.iter().position(|e| {
            e.get("jog_worst_wait_us")
                .and_then(|w| w.as_array())
                .is_some_and(|w| w.is_empty())
        })
    })
}

// Only the commission stage records jog_worst_wait_us; on any other stage it was silently dropped from --summary, --trend and --diff, so the offline readers reject it by file name and index.
fn jog_waits_off_commission(v: &serde_json::Value) -> Option<usize> {
    v.get("stages").and_then(|s| s.as_array()).and_then(|a| {
        a.iter().position(|e| {
            e.get("jog_worst_wait_us").is_some()
                && e.get("stage")
                    .and_then(|n| n.as_str())
                    .is_some_and(|n| n != "commission")
        })
    })
}

// The commission stage records at most one jog wait per bus, and bus_ifaces names every bus; more waits than bus_ifaces names a bus that does not exist, which --bus N could select and a jog-wait budget could count. Offline --summary, --trend and --diff reject it by file name and index.
fn jog_waits_beyond_bus_ifaces(v: &serde_json::Value) -> Option<usize> {
    let buses = v.get("bus_ifaces").and_then(|b| b.as_array())?.len();
    v.get("stages").and_then(|s| s.as_array()).and_then(|a| {
        a.iter().position(|e| {
            e.get("jog_worst_wait_us")
                .and_then(|w| w.as_array())
                .is_some_and(|w| w.len() > buses)
        })
    })
}

// A skipped commission stage never ran, so it records no jog_worst_wait_us; waits on it were printed and counted by a jog-wait budget as if the buses had jogged. Offline --summary, --trend and --diff reject it by file name and index.
fn jog_waits_on_skipped_commission(v: &serde_json::Value) -> Option<usize> {
    v.get("stages").and_then(|s| s.as_array()).and_then(|a| {
        a.iter().position(|e| {
            e.get("jog_worst_wait_us").is_some()
                && e.get("stage").and_then(|n| n.as_str()) == Some("commission")
                && e.get("status").and_then(|s| s.as_str()) == Some("skipped")
        })
    })
}

// A stage detail and a stop_reason are single-line text; a control character such as a newline, tab or escape split the printed summary line or changed the terminal output, so offline --summary, --trend and --diff reject it by file name (and stage index).
// U+2028 LINE SEPARATOR and U+2029 PARAGRAPH SEPARATOR are not control characters but are mandatory line breaks, so they split a printed line as a newline does.
// The bidi overrides and isolates U+202A..U+202E and U+2066..U+2069 reorder the text printed after them, so a detail can show a different outcome than it records.
// Invisible format characters such as zero-width space, BOM, soft hyphen and word joiner hide inside a detail or stop_reason, so two texts that look the same compare and print differently.
// The deprecated format characters U+206A..U+206F (inhibit symmetric swapping, digit shapes) are invisible too, and bus_ifaces already rejects them.
// U+180E MONGOLIAN VOWEL SEPARATOR and the interlinear annotation characters U+FFF9..U+FFFB are invisible format characters as well.
// So are the Arabic number signs U+0600..U+0605, the tag characters U+E0001 and U+E0020..U+E007F, and the musical format characters U+1D173..U+1D17A.
// The remaining format characters are invisible too: U+06DD, U+070F, U+0890, U+0891, U+08E2, the Kaithi number signs, the Egyptian hieroglyph format controls and the shorthand format controls.
fn breaks_line(c: char) -> bool {
    c.is_control()
        || matches!(
            c,
            '\u{2028}'
                | '\u{2029}'
                | '\u{202a}'..='\u{202e}'
                | '\u{2066}'..='\u{206f}'
                | '\u{ad}'
                | '\u{61c}'
                | '\u{200b}'..='\u{200f}'
                | '\u{2060}'..='\u{2064}'
                | '\u{feff}'
                | '\u{180e}'
                | '\u{fff9}'..='\u{fffb}'
                | '\u{600}'..='\u{605}'
                | '\u{e0001}'
                | '\u{e0020}'..='\u{e007f}'
                | '\u{1d173}'..='\u{1d17a}'
                | '\u{6dd}'
                | '\u{70f}'
                | '\u{890}'..='\u{891}'
                | '\u{8e2}'
                | '\u{110bd}'
                | '\u{110cd}'
                | '\u{13430}'..='\u{1343f}'
                | '\u{1bca0}'..='\u{1bca3}'
        )
}

fn control_char_text(v: &serde_json::Value) -> Option<Option<usize>> {
    if v.get("stop_reason")
        .and_then(|r| r.as_str())
        .is_some_and(|r| r.chars().any(breaks_line))
    {
        return Some(None);
    }
    v.get("stages")
        .and_then(|s| s.as_array())
        .and_then(|a| {
            a.iter().position(|e| {
                e.get("detail")
                    .and_then(|d| d.as_str())
                    .is_some_and(|d| d.chars().any(breaks_line))
            })
        })
        .map(Some)
}

// A saved report names each key once in an object; a repeated key, such as a second "stages" or "verdict", was silently replaced by its last value, so offline --summary, --trend and --diff reject it by file name and key. The text is known to be valid JSON.
fn duplicate_json_key(text: &str) -> Option<String> {
    let b = text.as_bytes();
    let mut i = 0;
    let mut scopes: Vec<Option<std::collections::HashSet<String>>> = Vec::new();
    while i < b.len() {
        match b[i] {
            b'{' => {
                scopes.push(Some(Default::default()));
                i += 1;
            }
            b'[' => {
                scopes.push(None);
                i += 1;
            }
            b'}' | b']' => {
                scopes.pop();
                i += 1;
            }
            b'"' => {
                let start = i;
                i += 1;
                while i < b.len() && b[i] != b'"' {
                    i += if b[i] == b'\\' { 2 } else { 1 };
                }
                let end = (i + 1).min(b.len());
                i = end;
                let mut j = i;
                while j < b.len() && b[j].is_ascii_whitespace() {
                    j += 1;
                }
                if b.get(j) == Some(&b':') {
                    if let Some(Some(seen)) = scopes.last_mut() {
                        let key: String =
                            serde_json::from_str(&text[start..end]).unwrap_or_default();
                        if !seen.insert(key.clone()) {
                            return Some(key);
                        }
                    }
                }
            }
            _ => i += 1,
        }
    }
    None
}

fn padded_stop_reason(v: &serde_json::Value) -> bool {
    v.get("stop_reason")
        .and_then(|r| r.as_str())
        .is_some_and(|r| !r.trim().is_empty() && r.trim() != r)
}

fn duplicate_bus_iface(v: &serde_json::Value) -> Option<usize> {
    let names: Vec<&str> = v
        .get("bus_ifaces")
        .and_then(|b| b.as_array())?
        .iter()
        .filter_map(|x| x.as_str())
        .collect();
    names
        .iter()
        .enumerate()
        .position(|(i, n)| names[..i].contains(n))
}

fn duplicate_stage_name(v: &serde_json::Value) -> Option<usize> {
    let names: Vec<&str> = v
        .get("stages")
        .and_then(|s| s.as_array())?
        .iter()
        .map(|e| e.get("stage").and_then(|n| n.as_str()).unwrap_or(""))
        .collect();
    names
        .iter()
        .enumerate()
        .position(|(i, n)| names[..i].contains(n))
}

fn bad_bus_iface_name(v: &serde_json::Value) -> Option<usize> {
    v.get("bus_ifaces")
        .and_then(|b| b.as_array())
        .and_then(|a| {
            a.iter().position(|x| {
                x.as_str()
                    .is_some_and(|n| n.trim().is_empty() || n.trim() != n)
            })
        })
}

// A bus_ifaces entry names a Linux network interface, which the kernel's dev_valid_name limits to 1 to 15 bytes other than "/", ":" or whitespace, and not "." or ".."; a NUL cannot appear in its C string either. Such a name can never match a real bus, so offline --summary, --trend and --diff reject it by file name and index.
// Control characters other than NUL and whitespace, and invisible format characters such as the bidi overrides and zero-width space, are hidden in the printed name, so --bus IFACE says the visible name matches no bus. They are rejected the same way, by file name and index.
fn hidden_iface_char(c: char) -> bool {
    c.is_control()
        || matches!(
            c,
            '\u{ad}' | '\u{61c}' | '\u{200b}'..='\u{200f}' | '\u{202a}'..='\u{202e}' | '\u{2060}'..='\u{2064}' | '\u{2066}'..='\u{206f}' | '\u{feff}'
        )
}
fn invalid_bus_iface_name(v: &serde_json::Value) -> Option<usize> {
    v.get("bus_ifaces")
        .and_then(|b| b.as_array())
        .and_then(|a| {
            a.iter().position(|x| {
                x.as_str().is_some_and(|n| {
                    n.len() > 15
                        || matches!(n, "." | "..")
                        || n.chars().any(|c| {
                            matches!(c, '/' | ':')
                                || c.is_ascii_whitespace()
                                || c == '\u{b}'
                                || hidden_iface_char(c)
                        })
                })
            })
        })
}

// A stop_reason string is not empty or blank; an empty one printed "stop reason" followed by nothing, unlike null, which prints "none", so offline --summary, --trend and --diff reject it by file name.
fn blank_stop_reason(v: &serde_json::Value) -> bool {
    v.get("stop_reason")
        .and_then(|r| r.as_str())
        .is_some_and(|r| r.trim().is_empty())
}

// A stage name is one of bench_check, commission, home, move or safe_stop; any other name did not match its stage, so the commission jog waits were dropped and a jog-wait budget read "no bus exceeded" and passed. Offline --summary, --trend and --diff reject it by file name and index.
fn unknown_stage_name(v: &serde_json::Value) -> Option<usize> {
    v.get("stages").and_then(|s| s.as_array()).and_then(|a| {
        a.iter().position(|e| {
            e.get("stage").and_then(|n| n.as_str()).is_some_and(|n| {
                !n.is_empty()
                    && n.trim() == n
                    && !["bench_check", "commission", "home", "move", "safe_stop"].contains(&n)
            })
        })
    })
}

// A stage name has no leading or trailing whitespace; a padded one such as " commission" did not match its stage, so the commission jog waits were dropped, so offline --summary, --trend and --diff reject it by file name and index.
fn padded_stage_name(v: &serde_json::Value) -> Option<usize> {
    v.get("stages").and_then(|s| s.as_array()).and_then(|a| {
        a.iter().position(|e| {
            e.get("stage")
                .and_then(|n| n.as_str())
                .is_some_and(|n| !n.trim().is_empty() && n.trim() != n)
        })
    })
}

// A stage name is not blank; a whitespace-only one printed a blank stage name and dropped the commission jog waits, as an empty one did, so offline --summary, --trend and --diff reject it by file name and index.
fn blank_stage_name(v: &serde_json::Value) -> Option<usize> {
    v.get("stages").and_then(|s| s.as_array()).and_then(|a| {
        a.iter().position(|e| {
            e.get("stage")
                .and_then(|n| n.as_str())
                .is_some_and(|n| !n.is_empty() && n.trim().is_empty())
        })
    })
}

// A stage name is a non-empty string; an empty one printed a blank stage name and dropped the commission jog waits, so offline --summary, --trend and --diff reject it by file name and index.
fn empty_stage_name(v: &serde_json::Value) -> Option<usize> {
    v.get("stages").and_then(|s| s.as_array()).and_then(|a| {
        a.iter()
            .position(|e| e.get("stage").and_then(|n| n.as_str()) == Some(""))
    })
}

// A stage status is "pass", "fail" or "skipped"; any other string was printed as is, and --trend counted that stage as neither, so offline --summary, --trend and --diff reject it by file name and index.
fn unknown_stage_status(v: &serde_json::Value) -> Option<usize> {
    v.get("stages").and_then(|s| s.as_array()).and_then(|a| {
        a.iter().position(|e| {
            e.get("status")
                .and_then(|s| s.as_str())
                .is_some_and(|s| !matches!(s, "pass" | "fail" | "skipped"))
        })
    })
}

// A stage's detail, when present, is a string; any other value was dropped from the summary line, as if the stage had no detail, so offline --summary, --trend and --diff reject it by file name and index.
fn bad_stage_detail(v: &serde_json::Value) -> Option<usize> {
    v.get("stages").and_then(|s| s.as_array()).and_then(|a| {
        a.iter()
            .position(|e| e.get("detail").is_some_and(|d| !d.is_string()))
    })
}

// A report's stop_reason, when present, is a string or null; any other value printed as "none", as if the run had no stop reason, so offline --summary, --trend and --diff reject it by file name.
fn bad_stop_reason(v: &serde_json::Value) -> bool {
    v.get("stop_reason")
        .is_some_and(|r| !r.is_string() && !r.is_null())
}

// A stage's ms, when present, is a non-negative number of milliseconds; any other value rendered as 0.0 ms or a negative time, so offline --summary, --trend and --diff reject it by file name and index.
fn bad_stage_ms(v: &serde_json::Value) -> Option<usize> {
    v.get("stages").and_then(|s| s.as_array()).and_then(|a| {
        a.iter().position(|e| {
            e.get("ms")
                .is_some_and(|m| !m.as_f64().is_some_and(|ms| ms >= 0.0))
        })
    })
}

fn bad_stage_status(v: &serde_json::Value) -> Option<usize> {
    v.get("stages").and_then(|s| s.as_array()).and_then(|a| {
        a.iter()
            .position(|e| !e.get("status").is_some_and(|n| n.is_string()))
    })
}

fn bad_stage_name(v: &serde_json::Value) -> Option<usize> {
    v.get("stages").and_then(|s| s.as_array()).and_then(|a| {
        a.iter()
            .position(|e| !e.get("stage").is_some_and(|n| n.is_string()))
    })
}

fn bad_bus_ifaces(v: &serde_json::Value) -> bool {
    v.get("bus_ifaces").is_some_and(|b| {
        !b.as_array()
            .is_some_and(|xs| xs.iter().all(|x| x.is_string()))
    })
}

fn bad_jog_waits(v: &serde_json::Value) -> bool {
    v.get("stages").and_then(|s| s.as_array()).is_some_and(|a| {
        a.iter()
            .filter_map(|e| e.get("jog_worst_wait_us"))
            .any(|w| {
                !w.as_array()
                    .is_some_and(|xs| xs.iter().all(|x| x.as_u64().is_some()))
            })
    })
}

fn bad_stage_entry(v: &serde_json::Value) -> Option<usize> {
    v.get("stages")
        .and_then(|s| s.as_array())
        .and_then(|a| a.iter().position(|e| !e.is_object()))
}

fn bad_stages(v: &serde_json::Value) -> Option<String> {
    match v.get("stages") {
        Some(x) if !x.is_array() => Some(match x {
            serde_json::Value::Null => "null".to_string(),
            serde_json::Value::Object(_) => "an object".to_string(),
            serde_json::Value::String(_) => "a string".to_string(),
            _ => "a number or boolean".to_string(),
        }),
        _ => None,
    }
}

fn bad_verdict(v: &serde_json::Value) -> Option<String> {
    match v.get("verdict") {
        None => None,
        Some(x) if x == "pass" || x == "fail" => None,
        Some(x) => Some(x.to_string()),
    }
}

fn reports_in(dir: &str) -> Result<Vec<(std::path::PathBuf, serde_json::Value)>, String> {
    let mut found: Vec<std::path::PathBuf> = std::fs::read_dir(dir)
        .map_err(|e| format!("cannot read {dir}: {e}"))?
        .flatten()
        .map(|e| e.path())
        .filter(|p| p.is_file() && p.extension().is_some_and(|x| x == "json"))
        .collect();
    found.sort();
    let mut reports = Vec::new();
    for f in found {
        let text = std::fs::read_to_string(&f).unwrap_or_default();
        match serde_json::from_str::<serde_json::Value>(&text) {
            Ok(v) if v["schema"] == "control.bench_bringup/1" => {
                if let Some(bad) = bad_verdict(&v) {
                    return Err(format!(
                        "{} has verdict {bad}, not \"pass\" or \"fail\"",
                        f.display()
                    ));
                }
                if let Some(bad) = bad_stages(&v) {
                    return Err(format!("{} has stages {bad}, not an array", f.display()));
                }
                if let Some(i) = bad_stage_entry(&v) {
                    return Err(format!(
                        "{} has a stages entry at index {i} that is not an object",
                        f.display()
                    ));
                }
                if bad_jog_waits(&v) {
                    return Err(format!(
                        "{} has jog_worst_wait_us that is not an array of microseconds",
                        f.display()
                    ));
                }
                if bad_bus_ifaces(&v) {
                    return Err(format!(
                        "{} has bus_ifaces that is not an array of interface names",
                        f.display()
                    ));
                }
                if let Some(i) = bad_stage_name(&v) {
                    return Err(format!(
                        "{} has a stage at index {i} with no stage name",
                        f.display()
                    ));
                }
                if let Some(i) = bad_stage_status(&v) {
                    return Err(format!(
                        "{} has a stage at index {i} with no status",
                        f.display()
                    ));
                }
                if let Some(i) = bad_stage_ms(&v) {
                    return Err(format!(
                        "{} has a stage at index {i} whose ms is not a non-negative number",
                        f.display()
                    ));
                }
                if bad_stop_reason(&v) {
                    return Err(format!(
                        "{} has stop_reason that is not a string or null",
                        f.display()
                    ));
                }
                if let Some(i) = bad_stage_detail(&v) {
                    return Err(format!(
                        "{} has a stage at index {i} whose detail is not a string",
                        f.display()
                    ));
                }
                if let Some(i) = unknown_stage_status(&v) {
                    return Err(format!(
                        "{} has a stage at index {i} whose status is not \"pass\", \"fail\" or \"skipped\"",
                        f.display()
                    ));
                }
                if let Some(i) = empty_stage_name(&v) {
                    return Err(format!(
                        "{} has a stage at index {i} whose stage name is empty",
                        f.display()
                    ));
                }
                if let Some(i) = blank_stage_name(&v) {
                    return Err(format!(
                        "{} has a stage at index {i} whose stage name is blank",
                        f.display()
                    ));
                }
                if let Some(i) = padded_stage_name(&v) {
                    return Err(format!(
                        "{} has a stage at index {i} whose stage name has leading or trailing whitespace",
                        f.display()
                    ));
                }
                if let Some(i) = unknown_stage_name(&v) {
                    return Err(format!(
                        "{} has a stage at index {i} whose stage name is not a bench bring-up stage",
                        f.display()
                    ));
                }
                if blank_stop_reason(&v) {
                    return Err(format!(
                        "{} has stop_reason that is empty or blank",
                        f.display()
                    ));
                }
                if let Some(i) = bad_bus_iface_name(&v) {
                    return Err(format!(
                        "{} has bus_ifaces at index {i} that is empty, blank or padded with whitespace",
                        f.display()
                    ));
                }
                if let Some(i) = invalid_bus_iface_name(&v) {
                    return Err(format!(
                        "{} has bus_ifaces at index {i} that is not a valid Linux interface name",
                        f.display()
                    ));
                }
                if let Some(i) = duplicate_stage_name(&v) {
                    return Err(format!(
                        "{} has a stage at index {i} whose stage name repeats an earlier stage",
                        f.display()
                    ));
                }
                if let Some(i) = duplicate_bus_iface(&v) {
                    return Err(format!(
                        "{} has bus_ifaces at index {i} that repeats an earlier interface name",
                        f.display()
                    ));
                }
                if padded_stop_reason(&v) {
                    return Err(format!(
                        "{} has stop_reason with leading or trailing whitespace",
                        f.display()
                    ));
                }
                if let Some(i) = pass_with_failed_stage(&v) {
                    return Err(format!(
                        "{} has verdict \"pass\" but a stage at index {i} whose status is \"fail\"",
                        f.display()
                    ));
                }
                if let Some(i) = empty_jog_waits(&v) {
                    return Err(format!(
                        "{} has a stage at index {i} whose jog_worst_wait_us is empty",
                        f.display()
                    ));
                }
                if let Some(i) = jog_waits_off_commission(&v) {
                    return Err(format!(
                        "{} has a stage at index {i} whose jog_worst_wait_us is on a stage other than commission",
                        f.display()
                    ));
                }
                if let Some(i) = jog_waits_beyond_bus_ifaces(&v) {
                    return Err(format!(
                        "{} has a stage at index {i} whose jog_worst_wait_us lists more buses than bus_ifaces",
                        f.display()
                    ));
                }
                if let Some(i) = jog_waits_on_skipped_commission(&v) {
                    return Err(format!(
                        "{} has a stage at index {i} whose jog_worst_wait_us is on a skipped commission stage",
                        f.display()
                    ));
                }
                match control_char_text(&v) {
                    Some(None) => {
                        return Err(format!(
                            "{} has stop_reason that contains a control character",
                            f.display()
                        ));
                    }
                    Some(Some(i)) => {
                        return Err(format!(
                            "{} has a stage at index {i} whose detail contains a control character",
                            f.display()
                        ));
                    }
                    None => {}
                }
                if let Some(key) = duplicate_json_key(&text) {
                    return Err(format!(
                        "{} has the key \"{key}\" more than once in an object",
                        f.display()
                    ));
                }
                reports.push((f, v));
            }
            // A .json file that names the report schema but does not parse as one was cut off or damaged; skipping it silently hid that run.
            Err(_) if text.contains("control.bench_bringup/1") => {
                return Err(format!(
                    "{} is a damaged control.bench_bringup/1 report: not JSON",
                    f.display()
                ));
            }
            _ => {}
        }
    }
    if reports.is_empty() {
        return Err(format!("{dir} holds no control.bench_bringup/1 reports"));
    }
    Ok(reports)
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    // --latest-name on --summary DIR or --trend DIR: print only the latest surviving report name in sorted filename order, whatever --sort or --reverse does to the display, or "-" when none survives; exit codes are unchanged.
    let latest_name = args.iter().any(|a| a == "--latest-name");
    if latest_name
        && (!(args.iter().any(|a| a == "--summary") || args.iter().any(|a| a == "--trend"))
            || args.iter().any(|a| a == "--can"))
    {
        eprintln!("bench_bringup: --latest-name needs --summary DIR or --trend DIR");
        std::process::exit(2);
    }
    if latest_name
        && args.iter().any(|a| {
            [
                "--json",
                "--csv",
                "--no-header",
                "--count",
                "--names",
                "--failed-count",
                "--passed-count",
                "--p95-wait-us",
                "--worst-name",
            ]
            .contains(&a.as_str())
        })
    {
        eprintln!(
            "bench_bringup: --latest-name needs text output, not --json, --csv, --no-header, --count, --names, --failed-count, --passed-count, --p95-wait-us or --worst-name"
        );
        std::process::exit(2);
    }
    let latest_of = |names: Vec<String>| {
        names
            .into_iter()
            .max()
            .map_or_else(|| "-\n".to_string(), |n| n + "\n")
    };
    // --worst-name on --summary DIR or --trend DIR: print only the name of the surviving report with the highest worst jog wait (on the --bus selection), the earliest filename on ties, or "-" when none has a jog wait; exit codes are unchanged.
    let worst_name = args.iter().any(|a| a == "--worst-name");
    if worst_name
        && (!(args.iter().any(|a| a == "--summary") || args.iter().any(|a| a == "--trend"))
            || args.iter().any(|a| a == "--can"))
    {
        eprintln!("bench_bringup: --worst-name needs --summary DIR or --trend DIR");
        std::process::exit(2);
    }
    if worst_name
        && args.iter().any(|a| {
            [
                "--json",
                "--csv",
                "--no-header",
                "--count",
                "--names",
                "--failed-count",
                "--passed-count",
                "--p95-wait-us",
            ]
            .contains(&a.as_str())
        })
    {
        eprintln!(
            "bench_bringup: --worst-name needs text output, not --json, --csv, --no-header, --count, --names, --failed-count, --passed-count or --p95-wait-us"
        );
        std::process::exit(2);
    }
    let worst_named = |named: Vec<(String, u64)>| {
        named
            .into_iter()
            .reduce(|best, cur| {
                if cur.1 > best.1 || (cur.1 == best.1 && cur.0 < best.0) {
                    cur
                } else {
                    best
                }
            })
            .map_or_else(|| "-\n".to_string(), |(name, _)| name + "\n")
    };
    // --p95-wait-us on --summary DIR or --trend DIR: print only the nearest-rank 95th percentile of the surviving reports' worst jog waits (on the --bus selection), as <us> or "-" when none has one; exit codes are unchanged.
    let p95_wait = args.iter().any(|a| a == "--p95-wait-us");
    if p95_wait
        && (!(args.iter().any(|a| a == "--summary") || args.iter().any(|a| a == "--trend"))
            || args.iter().any(|a| a == "--can"))
    {
        eprintln!("bench_bringup: --p95-wait-us needs --summary DIR or --trend DIR");
        std::process::exit(2);
    }
    if p95_wait
        && args.iter().any(|a| {
            [
                "--json",
                "--csv",
                "--no-header",
                "--count",
                "--names",
                "--failed-count",
                "--passed-count",
            ]
            .contains(&a.as_str())
        })
    {
        eprintln!(
            "bench_bringup: --p95-wait-us needs text output, not --json, --csv, --no-header, --count, --names, --failed-count or --passed-count"
        );
        std::process::exit(2);
    }
    let p95_of = |waits: Vec<u64>| {
        let mut w = waits;
        w.sort_unstable();
        w.get((w.len() * 95).div_ceil(100).saturating_sub(1))
            .map_or_else(|| "-\n".to_string(), |v| format!("{v}\n"))
    };
    let worst_wait = |report: &serde_json::Value, bus: Option<usize>| {
        let waits = quantum_control_core::bench::jog_worst_wait_us(report)?;
        match bus {
            Some(b) => waits.get(b).copied(),
            None => waits.into_iter().max(),
        }
    };
    // --passed-count on --summary DIR or --trend DIR: print only how many surviving reports passed; exit codes are unchanged.
    let passed_count_flag = args.iter().any(|a| a == "--passed-count");
    if passed_count_flag
        && (!(args.iter().any(|a| a == "--summary") || args.iter().any(|a| a == "--trend"))
            || args.iter().any(|a| a == "--can"))
    {
        eprintln!("bench_bringup: --passed-count needs --summary DIR or --trend DIR");
        std::process::exit(2);
    }
    if passed_count_flag
        && args.iter().any(|a| {
            a == "--json"
                || a == "--csv"
                || a == "--no-header"
                || a == "--count"
                || a == "--names"
                || a == "--failed-count"
        })
    {
        eprintln!(
            "bench_bringup: --passed-count needs text output, not --json, --csv, --no-header, --count, --names or --failed-count"
        );
        std::process::exit(2);
    }
    // --failed-count on --summary DIR or --trend DIR: print only how many surviving reports failed; exit codes are unchanged.
    let failed_count_flag = args.iter().any(|a| a == "--failed-count");
    if failed_count_flag
        && (!(args.iter().any(|a| a == "--summary") || args.iter().any(|a| a == "--trend"))
            || args.iter().any(|a| a == "--can"))
    {
        eprintln!("bench_bringup: --failed-count needs --summary DIR or --trend DIR");
        std::process::exit(2);
    }
    if failed_count_flag
        && args.iter().any(|a| {
            a == "--json" || a == "--csv" || a == "--no-header" || a == "--count" || a == "--names"
        })
    {
        eprintln!(
            "bench_bringup: --failed-count needs text output, not --json, --csv, --no-header, --count or --names"
        );
        std::process::exit(2);
    }
    // --names on --summary DIR or --trend DIR: print only the surviving report names, one per line, in output order; exit codes are unchanged.
    let names = args.iter().any(|a| a == "--names");
    if names
        && (!(args.iter().any(|a| a == "--summary") || args.iter().any(|a| a == "--trend"))
            || args.iter().any(|a| a == "--can"))
    {
        eprintln!("bench_bringup: --names needs --summary DIR or --trend DIR");
        std::process::exit(2);
    }
    if names
        && args
            .iter()
            .any(|a| a == "--json" || a == "--csv" || a == "--no-header" || a == "--count")
    {
        eprintln!(
            "bench_bringup: --names needs text output, not --json, --csv, --no-header or --count"
        );
        std::process::exit(2);
    }
    // --count on --summary DIR or --trend DIR: print only the number of surviving reports; exit codes are unchanged.
    let count = args.iter().any(|a| a == "--count");
    if count
        && (!(args.iter().any(|a| a == "--summary") || args.iter().any(|a| a == "--trend"))
            || args.iter().any(|a| a == "--can"))
    {
        eprintln!("bench_bringup: --count needs --summary DIR or --trend DIR");
        std::process::exit(2);
    }
    if count
        && args
            .iter()
            .any(|a| a == "--json" || a == "--csv" || a == "--no-header")
    {
        eprintln!("bench_bringup: --count needs text output, not --json, --csv or --no-header");
        std::process::exit(2);
    }
    // --no-header on --summary DIR --csv or --trend DIR --csv: drop only the CSV header line, from stdout and from --out.
    let no_header = args.iter().any(|a| a == "--no-header");
    if no_header
        && (!args.iter().any(|a| a == "--csv")
            || args.iter().any(|a| a == "--json")
            || !(args.iter().any(|a| a == "--summary") || args.iter().any(|a| a == "--trend"))
            || args.iter().any(|a| a == "--can"))
    {
        eprintln!("bench_bringup: --no-header needs --csv with --summary DIR or --trend DIR");
        std::process::exit(2);
    }
    // --csv renders an offline --summary, a --trend or a --diff; --json and --csv cannot both choose the output format.
    if args.iter().any(|a| a == "--csv") {
        let offline_summary =
            args.iter().any(|a| a == "--summary") && !args.iter().any(|a| a == "--can");
        if !offline_summary && !args.iter().any(|a| a == "--trend" || a == "--diff") {
            eprintln!("bench_bringup: --csv needs --summary, --trend or --diff");
            std::process::exit(2);
        }
        if args.iter().any(|a| a == "--json") {
            eprintln!("bench_bringup: --json and --csv cannot be combined");
            std::process::exit(2);
        }
    }
    // --out PATH writes the --trend or --diff output (text, --json or --csv) to PATH atomically instead of stdout.
    let out_at = args.iter().position(|a| a == "--out");
    let out_path = match out_at.map(|o| args.get(o + 1)) {
        None => None,
        Some(Some(v)) if !v.starts_with("--") && !v.is_empty() => Some(v.clone()),
        _ => {
            eprintln!("bench_bringup: --out needs a file path");
            std::process::exit(2);
        }
    };
    let offline_summary =
        args.iter().any(|a| a == "--summary") && !args.iter().any(|a| a == "--can");
    if out_path.is_some()
        && !offline_summary
        && !args.iter().any(|a| a == "--trend" || a == "--diff")
    {
        eprintln!("bench_bringup: --out needs --summary, --trend or --diff");
        std::process::exit(2);
    }
    // --quiet on --summary DIR or --trend DIR: print nothing to stdout; --out still writes the normal report, and exit codes and stderr are unchanged.
    let quiet = args.iter().any(|a| a == "--quiet");
    if quiet
        && (!(args.iter().any(|a| a == "--summary") || args.iter().any(|a| a == "--trend"))
            || args.iter().any(|a| a == "--can"))
    {
        eprintln!("bench_bringup: --quiet needs --summary DIR or --trend DIR");
        std::process::exit(2);
    }
    let emit = |text: String| {
        let text = if no_header {
            text.split_once('\n')
                .map_or(String::new(), |(_, rows)| rows.to_string())
        } else {
            text
        };
        if let Some(path) = &out_path {
            if let Err(e) = quantum_control_core::bench::write_atomic(path, &text) {
                eprintln!("bench_bringup: {e}");
                std::process::exit(2);
            }
        } else if !quiet {
            print!("{text}");
        }
    };
    let offline_summary_bus =
        args.iter().any(|a| a == "--summary") && !args.iter().any(|a| a == "--can");
    if args.iter().any(|a| a == "--bus")
        && !offline_summary_bus
        && !args.iter().any(|a| a == "--trend" || a == "--diff")
    {
        eprintln!("bench_bringup: --bus needs --summary, --trend or --diff");
        std::process::exit(2);
    }
    let flag = |name: &str| {
        args.iter()
            .position(|a| a == name)
            .and_then(|i| args.get(i + 1))
            .cloned()
    };
    if args
        .iter()
        .any(|a| a == "--json" && args.iter().any(|a| a == "--can"))
    {
        eprintln!("bench_bringup: --json needs an offline --summary, --trend or --diff");
        std::process::exit(2);
    }
    // --last N keeps the latest N reports of a directory; it applies to an offline --summary DIR or a --trend.
    if args.iter().any(|a| a == "--last") {
        let offline_summary =
            args.iter().any(|a| a == "--summary") && !args.iter().any(|a| a == "--can");
        if !offline_summary && !args.iter().any(|a| a == "--trend") {
            eprintln!("bench_bringup: --last needs --summary DIR or --trend");
            std::process::exit(2);
        }
    }
    // --only-failed keeps only the failed or budget-breaching reports of an offline --summary DIR or --trend DIR.
    let only_failed = args.iter().any(|a| a == "--only-failed");
    let offline_summary_dir =
        args.iter().any(|a| a == "--summary") && !args.iter().any(|a| a == "--can");
    if only_failed && !offline_summary_dir && !args.iter().any(|a| a == "--trend") {
        eprintln!("bench_bringup: --only-failed needs --summary DIR or --trend DIR");
        std::process::exit(2);
    }
    // --only-passed keeps only the passing reports (verdict pass and, with a budget, no breach) of an offline --summary DIR or --trend DIR.
    let only_passed = args.iter().any(|a| a == "--only-passed");
    if only_passed && only_failed {
        eprintln!("bench_bringup: --only-passed cannot be used with --only-failed");
        std::process::exit(2);
    }
    if only_passed && !offline_summary_dir && !args.iter().any(|a| a == "--trend") {
        eprintln!("bench_bringup: --only-passed needs --summary DIR or --trend DIR");
        std::process::exit(2);
    }
    // --sort name|worst-wait on --summary DIR: name keeps sorted filename order; worst-wait orders kept reports by their highest jog worst wait, descending.
    let sort_at = args.iter().position(|a| a == "--sort");
    let sort_value = sort_at
        .and_then(|b| args.get(b + 1))
        .filter(|v| !v.starts_with("--"));
    let sort_worst_wait = match (sort_at, sort_value.map(String::as_str)) {
        (None, _) => false,
        (Some(_), _)
            if !args.iter().any(|a| a == "--summary") || args.iter().any(|a| a == "--can") =>
        {
            eprintln!("bench_bringup: --sort needs --summary DIR");
            std::process::exit(2);
        }
        (Some(_), Some("name")) => false,
        (Some(_), Some("worst-wait")) => true,
        (Some(_), Some(v)) => {
            eprintln!("bench_bringup: --sort needs name or worst-wait, got {v:?}");
            std::process::exit(2);
        }
        (Some(_), None) => {
            eprintln!("bench_bringup: --sort needs name or worst-wait");
            std::process::exit(2);
        }
    };
    // --top N on --summary DIR: after --last, --only-failed and --sort, keep only the first N rows.
    let top_at = args.iter().position(|a| a == "--top");
    let top_value = top_at
        .and_then(|b| args.get(b + 1))
        .filter(|v| !v.starts_with("--"));
    let top = match (top_at, top_value.map(String::as_str)) {
        (None, _) => None,
        (Some(_), _)
            if !args.iter().any(|a| a == "--summary") || args.iter().any(|a| a == "--can") =>
        {
            eprintln!("bench_bringup: --top needs --summary DIR");
            std::process::exit(2);
        }
        (Some(_), Some(v)) => match v.parse::<usize>() {
            Ok(n) if n > 0 => Some(n),
            _ => {
                eprintln!("bench_bringup: --top needs a positive integer of rows, got {v:?}");
                std::process::exit(2);
            }
        },
        (Some(_), None) => {
            eprintln!("bench_bringup: --top needs a positive integer of rows");
            std::process::exit(2);
        }
    };
    // --min-wait-us US on --summary DIR or --trend DIR: keep only reports whose worst jog wait (on the --bus selection) is at least US, after --last and --only-failed, before --sort and --top.
    let min_wait_at = args.iter().position(|a| a == "--min-wait-us");
    let min_wait_value = min_wait_at
        .and_then(|b| args.get(b + 1))
        .filter(|v| !v.starts_with("--"));
    let min_wait = match (min_wait_at, min_wait_value.map(String::as_str)) {
        (None, _) => None,
        (Some(_), _)
            if !(args.iter().any(|a| a == "--summary") || args.iter().any(|a| a == "--trend"))
                || args.iter().any(|a| a == "--can") =>
        {
            eprintln!("bench_bringup: --min-wait-us needs --summary DIR or --trend DIR");
            std::process::exit(2);
        }
        (Some(_), Some(v)) => match v.parse::<u64>() {
            Ok(us) => Some(us),
            Err(_) => {
                eprintln!(
                    "bench_bringup: --min-wait-us needs a non-negative integer of microseconds, got {v:?}"
                );
                std::process::exit(2);
            }
        },
        (Some(_), None) => {
            eprintln!("bench_bringup: --min-wait-us needs a non-negative integer of microseconds");
            std::process::exit(2);
        }
    };
    // --max-wait-us US on --summary DIR or --trend DIR: keep only reports whose worst jog wait (on the --bus selection) is at most US; with --min-wait-us, a latency band.
    let max_wait_at = args.iter().position(|a| a == "--max-wait-us");
    let max_wait_value = max_wait_at
        .and_then(|b| args.get(b + 1))
        .filter(|v| !v.starts_with("--"));
    let max_wait = match (max_wait_at, max_wait_value.map(String::as_str)) {
        (None, _) => None,
        (Some(_), _)
            if !(args.iter().any(|a| a == "--summary") || args.iter().any(|a| a == "--trend"))
                || args.iter().any(|a| a == "--can") =>
        {
            eprintln!("bench_bringup: --max-wait-us needs --summary DIR or --trend DIR");
            std::process::exit(2);
        }
        (Some(_), Some(v)) => match v.parse::<u64>() {
            Ok(us) => Some(us),
            Err(_) => {
                eprintln!(
                    "bench_bringup: --max-wait-us needs a non-negative integer of microseconds, got {v:?}"
                );
                std::process::exit(2);
            }
        },
        (Some(_), None) => {
            eprintln!("bench_bringup: --max-wait-us needs a non-negative integer of microseconds");
            std::process::exit(2);
        }
    };
    if let (Some(min), Some(max)) = (min_wait, max_wait) {
        if min > max {
            eprintln!("bench_bringup: --min-wait-us cannot exceed --max-wait-us");
            std::process::exit(2);
        }
    }
    // --match SUBSTR on --summary DIR or --trend DIR: keep only report files whose basename contains SUBSTR, before --last and every later filter.
    let match_at = args.iter().position(|a| a == "--match");
    let match_value = match_at
        .and_then(|b| args.get(b + 1))
        .filter(|v| !v.starts_with("--"));
    let name_match: Option<&str> = match (match_at, match_value.map(String::as_str)) {
        (None, _) => None,
        (Some(_), _)
            if !(args.iter().any(|a| a == "--summary") || args.iter().any(|a| a == "--trend"))
                || args.iter().any(|a| a == "--can") =>
        {
            eprintln!("bench_bringup: --match needs --summary DIR or --trend DIR");
            std::process::exit(2);
        }
        (Some(_), Some(v)) if !v.is_empty() => Some(v),
        _ => {
            eprintln!("bench_bringup: --match needs a non-empty filename substring");
            std::process::exit(2);
        }
    };
    // --exclude SUBSTR on --summary DIR or --trend DIR: drop report files whose basename contains SUBSTR, alongside --match before --last and every later filter.
    let exclude_at = args.iter().position(|a| a == "--exclude");
    let exclude_value = exclude_at
        .and_then(|b| args.get(b + 1))
        .filter(|v| !v.starts_with("--"));
    let name_exclude: Option<&str> = match (exclude_at, exclude_value.map(String::as_str)) {
        (None, _) => None,
        (Some(_), _)
            if !(args.iter().any(|a| a == "--summary") || args.iter().any(|a| a == "--trend"))
                || args.iter().any(|a| a == "--can") =>
        {
            eprintln!("bench_bringup: --exclude needs --summary DIR or --trend DIR");
            std::process::exit(2);
        }
        (Some(_), Some(v)) if !v.is_empty() => Some(v),
        _ => {
            eprintln!("bench_bringup: --exclude needs a non-empty filename substring");
            std::process::exit(2);
        }
    };
    let name_matches = |file: &std::path::Path| {
        let has = |m: &str| {
            file.file_name()
                .is_some_and(|n| n.to_string_lossy().contains(m))
        };
        name_match.is_none_or(has) && !name_exclude.is_some_and(has)
    };
    // --first N on --summary DIR or --trend DIR: keep only the first N reports in sorted filename order, after --match and --exclude; the counterpart of --last N.
    let first_at = args.iter().position(|a| a == "--first");
    let first_value = first_at
        .and_then(|b| args.get(b + 1))
        .filter(|v| !v.starts_with("--"));
    let first = match (first_at, first_value.map(String::as_str)) {
        (None, _) => None,
        (Some(_), _)
            if !(args.iter().any(|a| a == "--summary") || args.iter().any(|a| a == "--trend"))
                || args.iter().any(|a| a == "--can") =>
        {
            eprintln!("bench_bringup: --first needs --summary DIR or --trend DIR");
            std::process::exit(2);
        }
        (Some(_), _) if args.iter().any(|a| a == "--last") => {
            eprintln!("bench_bringup: --first cannot be used with --last");
            std::process::exit(2);
        }
        (Some(_), Some(v)) => match v.parse::<usize>() {
            Ok(n) if n > 0 => Some(n),
            _ => {
                eprintln!("bench_bringup: --first needs a positive integer of runs, got {v:?}");
                std::process::exit(2);
            }
        },
        (Some(_), None) => {
            eprintln!("bench_bringup: --first needs a positive integer of runs");
            std::process::exit(2);
        }
    };
    // --reverse on --summary DIR or --trend DIR: reverse the displayed report order, after --sort and before --top for summaries; trend aggregates and deltas stay chronological, only CSV rows are reordered.
    let reverse = args.iter().any(|a| a == "--reverse");
    if reverse
        && (!(args.iter().any(|a| a == "--summary") || args.iter().any(|a| a == "--trend"))
            || args.iter().any(|a| a == "--can"))
    {
        eprintln!("bench_bringup: --reverse needs --summary DIR or --trend DIR");
        std::process::exit(2);
    }
    // --max-failed N on --summary DIR or --trend DIR: exit 1 for failed verdicts only when more than N surviving reports failed; budget breaches and the empty gates still exit 1, and output is unchanged.
    let max_failed_at = args.iter().position(|a| a == "--max-failed");
    let max_failed_value = max_failed_at.and_then(|b| args.get(b + 1));
    let max_failed = match (max_failed_at, max_failed_value.map(String::as_str)) {
        (None, _) => None,
        (Some(_), Some(v)) if !v.starts_with("--") => match v.parse::<usize>() {
            Ok(n) => Some(n),
            Err(_) => {
                eprintln!("bench_bringup: --max-failed needs a non-negative integer of reports, got {v:?}");
                std::process::exit(2);
            }
        },
        _ => {
            eprintln!("bench_bringup: --max-failed needs a non-negative integer of reports");
            std::process::exit(2);
        }
    };
    if max_failed.is_some()
        && (!(args.iter().any(|a| a == "--summary") || args.iter().any(|a| a == "--trend"))
            || args.iter().any(|a| a == "--can"))
    {
        eprintln!("bench_bringup: --max-failed needs --summary DIR or --trend DIR");
        std::process::exit(2);
    }
    // --max-fail-rate PCT on --summary DIR or --trend DIR: exit 1 for failed verdicts only when their share of the surviving reports exceeds PCT; with --max-failed both budgets must hold, and budget breaches, the empty gates and output are unchanged.
    let max_fail_rate_at = args.iter().position(|a| a == "--max-fail-rate");
    let max_fail_rate_value = max_fail_rate_at.and_then(|b| args.get(b + 1));
    let max_fail_rate = match (max_fail_rate_at, max_fail_rate_value.map(String::as_str)) {
        (None, _) => None,
        (Some(_), Some(v)) if !v.starts_with("--") => {
            match v.parse::<f64>() {
                Ok(pct) if pct.is_finite() && (0.0..=100.0).contains(&pct) => Some(pct),
                _ => {
                    eprintln!("bench_bringup: --max-fail-rate needs a percentage from 0 to 100, got {v:?}");
                    std::process::exit(2);
                }
            }
        }
        _ => {
            eprintln!("bench_bringup: --max-fail-rate needs a percentage from 0 to 100");
            std::process::exit(2);
        }
    };
    if max_fail_rate.is_some()
        && (!(args.iter().any(|a| a == "--summary") || args.iter().any(|a| a == "--trend"))
            || args.iter().any(|a| a == "--can"))
    {
        eprintln!("bench_bringup: --max-fail-rate needs --summary DIR or --trend DIR");
        std::process::exit(2);
    }
    // Whether failed verdicts alone make the exit code 1, given the --max-failed and --max-fail-rate budgets.
    let failed_over_budget = |failed_count: usize, total: usize| {
        if max_failed.is_none() && max_fail_rate.is_none() {
            return failed_count > 0;
        }
        max_failed.is_some_and(|n| failed_count > n)
            || max_fail_rate.is_some_and(|pct| (failed_count as f64) * 100.0 > pct * (total as f64))
    };
    // --min-reports N on --summary DIR or --trend DIR: exit 1 when fewer than N reports survive filtering (or the directory holds none), keeping the normal output.
    let min_reports_at = args.iter().position(|a| a == "--min-reports");
    let min_reports_value = min_reports_at.and_then(|b| args.get(b + 1));
    let min_reports = match (min_reports_at, min_reports_value.map(String::as_str)) {
        (None, _) => None,
        (Some(_), Some(v)) if !v.starts_with("--") => {
            match v.parse::<usize>() {
                Ok(n) if n > 0 => Some(n),
                _ => {
                    eprintln!("bench_bringup: --min-reports needs a positive integer of reports, got {v:?}");
                    std::process::exit(2);
                }
            }
        }
        _ => {
            eprintln!("bench_bringup: --min-reports needs a positive integer of reports");
            std::process::exit(2);
        }
    };
    if min_reports.is_some()
        && (!(args.iter().any(|a| a == "--summary") || args.iter().any(|a| a == "--trend"))
            || args.iter().any(|a| a == "--can"))
    {
        eprintln!("bench_bringup: --min-reports needs --summary DIR or --trend DIR");
        std::process::exit(2);
    }

    // --fail-on-empty on --summary DIR or --trend DIR: exit 1 when no report survives filtering (or the directory holds none), keeping the normal empty output.
    let fail_on_empty = args.iter().any(|a| a == "--fail-on-empty");
    if fail_on_empty
        && (!(args.iter().any(|a| a == "--summary") || args.iter().any(|a| a == "--trend"))
            || args.iter().any(|a| a == "--can"))
    {
        eprintln!("bench_bringup: --fail-on-empty needs --summary DIR or --trend DIR");
        std::process::exit(2);
    }
    // An offline --summary rejects an unknown --option instead of silently ignoring it, unless that argument names an existing file or directory; exit codes of valid invocations are unchanged.
    if args.iter().any(|a| a == "--summary") && !args.iter().any(|a| a == "--can") {
        const SUMMARY_FLAGS: [&str; 31] = [
            "--summary",
            "--json",
            "--csv",
            "--bus",
            "--out",
            "--last",
            "--only-failed",
            "--only-passed",
            "--sort",
            "--top",
            "--min-wait-us",
            "--max-wait-us",
            "--match",
            "--exclude",
            "--first",
            "--reverse",
            "--fail-on-empty",
            "--quiet",
            "--no-header",
            "--count",
            "--names",
            "--failed-count",
            "--passed-count",
            "--p95-wait-us",
            "--worst-name",
            "--latest-name",
            "--max-failed",
            "--max-fail-rate",
            "--min-reports",
            "--max-jog-wait-us",
            "--can",
        ];
        if let Some(unknown) = args.iter().skip(1).find(|a| {
            a.starts_with("--")
                && !SUMMARY_FLAGS.contains(&a.as_str())
                && !std::path::Path::new(a.as_str()).exists()
        }) {
            eprintln!("bench_bringup: unknown option {unknown:?} for --summary");
            std::process::exit(2);
        }
    }
    // --trend or --diff rejects an unknown --option by name instead of failing as "cannot read" or a usage error, unless that argument names an existing file or directory; --summary keeps its own check, and valid invocations are unchanged.
    if !args.iter().any(|a| a == "--summary" || a == "--can") {
        if let Some(mode) = ["--diff", "--trend"]
            .into_iter()
            .find(|m| args.iter().any(|a| a == m))
        {
            const KNOWN_FLAGS: [&str; 46] = [
                "--amax",
                "--bus",
                "--can",
                "--count",
                "--csv",
                "--diff",
                "--endpoints",
                "--exclude",
                "--fail-on-empty",
                "--failed-count",
                "--feedback",
                "--first",
                "--jmax",
                "--json",
                "--last",
                "--latest-name",
                "--layout",
                "--match",
                "--max-fail-rate",
                "--max-failed",
                "--max-jog-wait-delta-us",
                "--max-jog-wait-drift-us",
                "--max-jog-wait-us",
                "--max-wait-us",
                "--min-reports",
                "--min-wait-us",
                "--names",
                "--nm-per-amp",
                "--no-header",
                "--only-failed",
                "--only-passed",
                "--out",
                "--p95-wait-us",
                "--passed-count",
                "--quiet",
                "--reverse",
                "--search-first",
                "--sort",
                "--summary",
                "--target",
                "--timing",
                "--top",
                "--trend",
                "--vmax",
                "--worst-name",
                "--yes",
            ];
            if let Some(unknown) = args.iter().skip(1).find(|a| {
                a.starts_with("--")
                    && !KNOWN_FLAGS.contains(&a.as_str())
                    && !std::path::Path::new(a.as_str()).exists()
            }) {
                eprintln!("bench_bringup: unknown option {unknown:?} for {mode}");
                std::process::exit(2);
            }
        }
    }
    // An offline --summary, --trend or --diff rejects an option given more than once, instead of silently using its first occurrence; unknown options are reported first, and valid invocations are unchanged.
    if !args.iter().any(|a| a == "--can") {
        if let Some(mode) = ["--summary", "--diff", "--trend"]
            .into_iter()
            .find(|m| args.iter().any(|a| a == m))
        {
            if let Some(repeated) = args.iter().skip(1).enumerate().find(|(i, a)| {
                a.starts_with("--")
                    && args[1..=i + 1].iter().filter(|b| *b == *a).count() > 1
                    && (mode == "--summary" || std::fs::metadata(a.as_str()).is_err())
            }) {
                eprintln!(
                    "bench_bringup: {} given more than once for {mode}",
                    repeated.1
                );
                std::process::exit(2);
            }
        }
    }
    // An offline --summary rejects a stray positional argument beside its one report path, which it silently ignored (and a second path could even become the target); --trend and --diff take several report files.
    if args.iter().any(|a| a == "--summary") && !args.iter().any(|a| a == "--can") {
        const VALUED: [&str; 14] = [
            "--bus",
            "--out",
            "--last",
            "--sort",
            "--top",
            "--min-wait-us",
            "--max-wait-us",
            "--match",
            "--exclude",
            "--first",
            "--max-failed",
            "--max-fail-rate",
            "--min-reports",
            "--max-jog-wait-us",
        ];
        let mut positionals = Vec::new();
        let mut i = 1;
        while i < args.len() {
            let a = &args[i];
            if VALUED.contains(&a.as_str()) {
                i += if args.get(i + 1).is_some_and(|v| !v.starts_with("--")) {
                    2
                } else {
                    1
                };
            } else {
                if !a.starts_with("--") {
                    positionals.push(a);
                }
                i += 1;
            }
        }
        if let (Some(_), Some(stray)) = (
            positionals
                .iter()
                .find(|p| std::path::Path::new(p.as_str()).exists()),
            positionals
                .iter()
                .find(|p| !std::path::Path::new(p.as_str()).exists())
                .or(positionals.get(1)),
        ) {
            eprintln!("bench_bringup: unexpected argument {stray:?} for --summary");
            std::process::exit(2);
        }
    }
    // An offline --out refuses to overwrite a saved report it reads (the file itself, a report in a directory operand, or the same file via ./ or a symlink), which silently destroyed that report.
    if let Some(out) = out_path
        .as_ref()
        .filter(|_| !args.iter().any(|a| a == "--can"))
    {
        use std::os::unix::fs::MetadataExt;
        if let Ok(target) = std::fs::metadata(out) {
            let same = |p: &std::path::Path| {
                std::fs::metadata(p)
                    .is_ok_and(|m| (m.dev(), m.ino()) == (target.dev(), target.ino()))
            };
            let hit = args
                .iter()
                .enumerate()
                .skip(1)
                .filter(|(j, _)| Some(*j) != out_at.map(|o| o + 1))
                .map(|(_, a)| a)
                .find_map(|a| {
                    let p = std::path::Path::new(a);
                    if p.is_dir() {
                        reports_in(a)
                            .ok()?
                            .into_iter()
                            .map(|(f, _)| f)
                            .find(|f| same(f))
                    } else {
                        (p.is_file() && same(p)).then(|| p.to_path_buf())
                    }
                });
            if let Some(report) = hit {
                eprintln!(
                    "bench_bringup: --out {out} would overwrite the saved report {}",
                    report.display()
                );
                std::process::exit(2);
            }
        }
    }
    // bench_bringup --summary FILE_OR_DIR renders a saved control.bench_bringup/1 report, or each report in a directory, and exits with the verdict, without touching a bus.
    let summary_at = args
        .iter()
        .position(|a| a == "--summary")
        .filter(|_| !args.iter().any(|a| a == "--can"));
    // --max-jog-wait-us US on an offline --summary: a positive budget; its value is not the report path.
    let budget_at = summary_at.and(args.iter().position(|a| a == "--max-jog-wait-us"));
    let budget = match budget_at.map(|b| args.get(b + 1)) {
        None => None,
        Some(Some(v)) if !v.starts_with("--") => match v.parse::<u64>() {
            Ok(us) if us > 0 => Some(us),
            _ => {
                eprintln!(
                    "bench_bringup: --max-jog-wait-us needs a positive integer of microseconds, got {v:?}"
                );
                std::process::exit(2);
            }
        },
        Some(_) => {
            eprintln!("bench_bringup: --max-jog-wait-us needs a positive integer of microseconds");
            std::process::exit(2);
        }
    };
    // --last N on --summary DIR: only the latest N reports in sorted filename order.
    let summary_last_at = summary_at.and(args.iter().position(|a| a == "--last"));
    let summary_last = match summary_last_at.map(|b| args.get(b + 1)) {
        None => None,
        Some(Some(v)) if !v.starts_with("--") => match v.parse::<usize>() {
            Ok(n) if n > 0 => Some(n),
            _ => {
                eprintln!("bench_bringup: --last needs a positive integer of runs, got {v:?}");
                std::process::exit(2);
            }
        },
        Some(_) => {
            eprintln!("bench_bringup: --last needs a positive integer of runs");
            std::process::exit(2);
        }
    };
    let summary_last_value = summary_last_at.and_then(|b| args.get(b + 1));
    // --bus SEL: summarize only one bus, by index or by the interface name a report ties to it.
    let summary_bus_at = summary_at.and(args.iter().position(|a| a == "--bus"));
    let summary_bus_selector = match summary_bus_at.map(|b| args.get(b + 1)) {
        None => None,
        Some(Some(v)) if !v.starts_with("--") && !v.is_empty() => Some(v.clone()),
        _ => {
            eprintln!("bench_bringup: --bus needs a bus index or interface name");
            std::process::exit(2);
        }
    };
    let budget_value = budget_at.and_then(|b| args.get(b + 1));
    if let Some(path) = summary_at.and_then(|i| {
        args[i + 1..].iter().find(|a| {
            *a != "--max-jog-wait-us"
                && *a != "--json"
                && *a != "--csv"
                && *a != "--bus"
                && Some(*a) != summary_bus_selector.as_ref()
                && *a != "--out"
                && *a != "--last"
                && Some(*a) != summary_last_value
                && *a != "--only-failed"
                && *a != "--only-passed"
                && *a != "--sort"
                && Some(*a) != sort_value
                && *a != "--top"
                && Some(*a) != top_value
                && *a != "--min-wait-us"
                && Some(*a) != min_wait_value
                && *a != "--max-wait-us"
                && Some(*a) != max_wait_value
                && *a != "--match"
                && Some(*a) != match_value
                && *a != "--exclude"
                && Some(*a) != exclude_value
                && *a != "--first"
                && Some(*a) != first_value
                && *a != "--reverse"
                && *a != "--fail-on-empty"
                && *a != "--quiet"
                && *a != "--no-header"
                && *a != "--count"
                && *a != "--names"
                && *a != "--failed-count"
                && *a != "--passed-count"
                && *a != "--p95-wait-us"
                && *a != "--worst-name"
                && *a != "--latest-name"
                && *a != "--max-failed"
                && Some(*a) != max_failed_value
                && *a != "--max-fail-rate"
                && Some(*a) != max_fail_rate_value
                && *a != "--min-reports"
                && Some(*a) != min_reports_value
                && Some(*a) != budget_value
                && Some(*a) != out_path.as_ref()
        })
    }) {
        let as_json = args.iter().any(|a| a == "--json");
        let as_csv = args.iter().any(|a| a == "--csv");
        let select_bus = |reports: &[serde_json::Value]| {
            summary_bus_selector.as_deref().map(|sel| {
                quantum_control_core::bench::trend_bus_index(reports, sel)
                    .filter(|b| {
                        reports
                            .iter()
                            .filter_map(quantum_control_core::bench::jog_worst_wait_us)
                            .any(|w| *b < w.len())
                    })
                    .unwrap_or_else(|| {
                        eprintln!("bench_bringup: --bus {sel:?} matches no bus in these reports");
                        std::process::exit(2);
                    })
            })
        };
        let slo = |report: &serde_json::Value, bus: Option<usize>| match budget {
            Some(us) => quantum_control_core::bench::summary_jog_wait_budget_bus(report, us, bus),
            None => (false, String::new()),
        };
        if only_passed && !std::path::Path::new(path).is_dir() {
            eprintln!(
                "bench_bringup: --only-passed needs --summary DIR or --trend DIR, not a single file"
            );
            std::process::exit(2);
        }
        if only_failed && !std::path::Path::new(path).is_dir() {
            eprintln!("bench_bringup: --only-failed needs --summary DIR or --trend DIR, not a single file");
            std::process::exit(2);
        }
        if exclude_at.is_some() && !std::path::Path::new(path).is_dir() {
            eprintln!(
                "bench_bringup: --exclude needs --summary DIR or --trend DIR, not a single file"
            );
            std::process::exit(2);
        }
        if match_at.is_some() && !std::path::Path::new(path).is_dir() {
            eprintln!(
                "bench_bringup: --match needs --summary DIR or --trend DIR, not a single file"
            );
            std::process::exit(2);
        }
        if max_wait_at.is_some() && !std::path::Path::new(path).is_dir() {
            eprintln!(
                "bench_bringup: --max-wait-us needs --summary DIR or --trend DIR, not a single file"
            );
            std::process::exit(2);
        }
        if min_wait_at.is_some() && !std::path::Path::new(path).is_dir() {
            eprintln!("bench_bringup: --min-wait-us needs --summary DIR, not a single file");
            std::process::exit(2);
        }
        if top_at.is_some() && !std::path::Path::new(path).is_dir() {
            eprintln!("bench_bringup: --top needs --summary DIR, not a single file");
            std::process::exit(2);
        }
        if sort_at.is_some() && !std::path::Path::new(path).is_dir() {
            eprintln!("bench_bringup: --sort needs --summary DIR, not a single file");
            std::process::exit(2);
        }
        if first_at.is_some() && !std::path::Path::new(path).is_dir() {
            eprintln!(
                "bench_bringup: --first needs --summary DIR or --trend DIR, not a single file"
            );
            std::process::exit(2);
        }
        if latest_name && !std::path::Path::new(path).is_dir() {
            eprintln!(
                "bench_bringup: --latest-name needs --summary DIR or --trend DIR, not a single file"
            );
            std::process::exit(2);
        }
        if worst_name && !std::path::Path::new(path).is_dir() {
            eprintln!(
                "bench_bringup: --worst-name needs --summary DIR or --trend DIR, not a single file"
            );
            std::process::exit(2);
        }
        if p95_wait && !std::path::Path::new(path).is_dir() {
            eprintln!(
                "bench_bringup: --p95-wait-us needs --summary DIR or --trend DIR, not a single file"
            );
            std::process::exit(2);
        }
        if passed_count_flag && !std::path::Path::new(path).is_dir() {
            eprintln!(
                "bench_bringup: --passed-count needs --summary DIR or --trend DIR, not a single file"
            );
            std::process::exit(2);
        }
        if failed_count_flag && !std::path::Path::new(path).is_dir() {
            eprintln!(
                "bench_bringup: --failed-count needs --summary DIR or --trend DIR, not a single file"
            );
            std::process::exit(2);
        }
        if names && !std::path::Path::new(path).is_dir() {
            eprintln!(
                "bench_bringup: --names needs --summary DIR or --trend DIR, not a single file"
            );
            std::process::exit(2);
        }
        if count && !std::path::Path::new(path).is_dir() {
            eprintln!(
                "bench_bringup: --count needs --summary DIR or --trend DIR, not a single file"
            );
            std::process::exit(2);
        }
        if max_fail_rate.is_some() && !std::path::Path::new(path).is_dir() {
            eprintln!(
                "bench_bringup: --max-fail-rate needs --summary DIR or --trend DIR, not a single file"
            );
            std::process::exit(2);
        }
        if max_failed.is_some() && !std::path::Path::new(path).is_dir() {
            eprintln!(
                "bench_bringup: --max-failed needs --summary DIR or --trend DIR, not a single file"
            );
            std::process::exit(2);
        }
        if no_header && !std::path::Path::new(path).is_dir() {
            eprintln!(
                "bench_bringup: --no-header needs --csv with --summary DIR or --trend DIR, not a single file"
            );
            std::process::exit(2);
        }
        if quiet && !std::path::Path::new(path).is_dir() {
            eprintln!(
                "bench_bringup: --quiet needs --summary DIR or --trend DIR, not a single file"
            );
            std::process::exit(2);
        }
        if min_reports.is_some() && !std::path::Path::new(path).is_dir() {
            eprintln!(
                "bench_bringup: --min-reports needs --summary DIR or --trend DIR, not a single file"
            );
            std::process::exit(2);
        }
        if fail_on_empty && !std::path::Path::new(path).is_dir() {
            eprintln!(
                "bench_bringup: --fail-on-empty needs --summary DIR or --trend DIR, not a single file"
            );
            std::process::exit(2);
        }
        if reverse && !std::path::Path::new(path).is_dir() {
            eprintln!(
                "bench_bringup: --reverse needs --summary DIR or --trend DIR, not a single file"
            );
            std::process::exit(2);
        }
        if summary_last.is_some() && !std::path::Path::new(path).is_dir() {
            eprintln!("bench_bringup: --last needs --summary DIR, not a single file");
            std::process::exit(2);
        }
        if std::path::Path::new(path).is_dir() {
            match reports_in(path).or_else(|e| {
                if (fail_on_empty || min_reports.is_some())
                    && e.ends_with("holds no control.bench_bringup/1 reports")
                {
                    Ok(Vec::new())
                } else {
                    Err(e)
                }
            }) {
                Ok(mut found) => {
                    found.retain(|(file, _)| name_matches(file));
                    if let Some(n) = summary_last {
                        found.drain(..found.len().saturating_sub(n));
                    }
                    if let Some(n) = first {
                        found.truncate(n);
                    }
                    let all: Vec<serde_json::Value> =
                        found.iter().map(|(_, report)| report.clone()).collect();
                    let bus = select_bus(&all);
                    if only_failed {
                        found.retain(|(_, report)| {
                            report["verdict"] != "pass" || slo(report, bus).0
                        });
                    }
                    if only_passed {
                        found.retain(|(_, report)| {
                            report["verdict"] == "pass" && !slo(report, bus).0
                        });
                    }
                    if let Some(min) = min_wait {
                        found.retain(|(_, report)| {
                            quantum_control_core::bench::jog_worst_wait_us(report)
                                .and_then(|waits| match bus {
                                    Some(b) => waits.get(b).copied(),
                                    None => waits.into_iter().max(),
                                })
                                .is_some_and(|w| w >= min)
                        });
                    }
                    if let Some(max) = max_wait {
                        found.retain(|(_, report)| {
                            quantum_control_core::bench::jog_worst_wait_us(report)
                                .and_then(|waits| match bus {
                                    Some(b) => waits.get(b).copied(),
                                    None => waits.into_iter().max(),
                                })
                                .is_some_and(|w| w <= max)
                        });
                    }
                    if sort_worst_wait {
                        let worst = |report: &serde_json::Value| {
                            let waits = quantum_control_core::bench::jog_worst_wait_us(report)?;
                            match bus {
                                Some(b) => waits.get(b).copied(),
                                None => waits.into_iter().max(),
                            }
                        };
                        found.sort_by(|(fa, ra), (fb, rb)| {
                            match (worst(ra), worst(rb)) {
                                (Some(a), Some(b)) => b.cmp(&a),
                                (Some(_), None) => std::cmp::Ordering::Less,
                                (None, Some(_)) => std::cmp::Ordering::Greater,
                                (None, None) => std::cmp::Ordering::Equal,
                            }
                            .then_with(|| fa.cmp(fb))
                        });
                    }
                    if reverse {
                        found.reverse();
                    }
                    if let Some(n) = top {
                        found.truncate(n);
                    }
                    let mut failed = false;
                    let mut breached_any = false;
                    let mut text = String::new();
                    for (file, report) in &found {
                        text += &format!("== {}\n", file.display());
                        text += &quantum_control_core::bench::format_summary_bus(report, bus);
                        let (breached, lines) = slo(report, bus);
                        text += &lines;
                        breached_any |= breached;
                        failed |= report["verdict"] != "pass" || breached;
                    }
                    let failed_count = found
                        .iter()
                        .filter(|(_, report)| report["verdict"] != "pass")
                        .count();
                    if as_json {
                        let reports: Vec<serde_json::Value> = found
                            .iter()
                            .map(|(file, report)| {
                                let mut s = quantum_control_core::bench::summary_json_bus(
                                    report, budget, bus,
                                );
                                s["file"] = serde_json::json!(file.display().to_string());
                                s
                            })
                            .collect();
                        text = serde_json::json!({
                            "schema": "control.bench_bringup_summaries/1",
                            "reports": reports,
                            "exit_code": u8::from(failed),
                        })
                        .to_string()
                            + "\n";
                    }
                    if as_csv {
                        let named: Vec<(String, serde_json::Value)> = found
                            .iter()
                            .map(|(file, report)| (file.display().to_string(), report.clone()))
                            .collect();
                        text = quantum_control_core::bench::summary_csv_bus(&named, budget, bus);
                    }
                    emit(if count {
                        format!("{}\n", found.len())
                    } else if failed_count_flag {
                        format!("{}\n", failed_count)
                    } else if passed_count_flag {
                        format!("{}\n", found.len() - failed_count)
                    } else if latest_name {
                        latest_of(
                            found
                                .iter()
                                .map(|(file, _)| file.display().to_string())
                                .collect(),
                        )
                    } else if worst_name {
                        worst_named(
                            found
                                .iter()
                                .filter_map(|(file, report)| {
                                    Some((file.display().to_string(), worst_wait(report, bus)?))
                                })
                                .collect(),
                        )
                    } else if p95_wait {
                        p95_of(
                            found
                                .iter()
                                .filter_map(|(_, report)| worst_wait(report, bus))
                                .collect(),
                        )
                    } else if names {
                        found.iter().fold(String::new(), |mut out, (file, _)| {
                            out += &format!("{}\n", file.display());
                            out
                        })
                    } else {
                        text
                    });
                    std::process::exit(i32::from(
                        if max_failed.is_some() || max_fail_rate.is_some() {
                            failed_over_budget(failed_count, found.len()) || breached_any
                        } else {
                            failed
                        } || (fail_on_empty && found.is_empty())
                            || min_reports.is_some_and(|n| found.len() < n),
                    ));
                }
                Err(e) => {
                    eprintln!("bench_bringup: {e}");
                    std::process::exit(2);
                }
            }
        }
        let text = std::fs::read_to_string(path).unwrap_or_default();
        let report = serde_json::from_str::<serde_json::Value>(&text)
            .ok()
            .filter(|r| r["schema"] == "control.bench_bringup/1");
        let Some(report) = report else {
            eprintln!("bench_bringup: {path} is not a readable control.bench_bringup/1 report");
            std::process::exit(2);
        };
        if let Some(bad) = bad_verdict(&report) {
            eprintln!("bench_bringup: {path} has verdict {bad}, not \"pass\" or \"fail\"");
            std::process::exit(2);
        }
        if let Some(bad) = bad_stages(&report) {
            eprintln!("bench_bringup: {path} has stages {bad}, not an array");
            std::process::exit(2);
        }
        if let Some(i) = bad_stage_entry(&report) {
            eprintln!(
                "bench_bringup: {path} has a stages entry at index {i} that is not an object"
            );
            std::process::exit(2);
        }
        if bad_jog_waits(&report) {
            eprintln!(
                "bench_bringup: {path} has jog_worst_wait_us that is not an array of microseconds"
            );
            std::process::exit(2);
        }
        if bad_bus_ifaces(&report) {
            eprintln!(
                "bench_bringup: {path} has bus_ifaces that is not an array of interface names"
            );
            std::process::exit(2);
        }
        if let Some(i) = bad_stage_name(&report) {
            eprintln!("bench_bringup: {path} has a stage at index {i} with no stage name");
            std::process::exit(2);
        }
        if let Some(i) = bad_stage_status(&report) {
            eprintln!("bench_bringup: {path} has a stage at index {i} with no status");
            std::process::exit(2);
        }
        if let Some(i) = bad_stage_ms(&report) {
            eprintln!("bench_bringup: {path} has a stage at index {i} whose ms is not a non-negative number");
            std::process::exit(2);
        }
        if bad_stop_reason(&report) {
            eprintln!("bench_bringup: {path} has stop_reason that is not a string or null");
            std::process::exit(2);
        }
        if let Some(i) = bad_stage_detail(&report) {
            eprintln!(
                "bench_bringup: {path} has a stage at index {i} whose detail is not a string"
            );
            std::process::exit(2);
        }
        if let Some(i) = unknown_stage_status(&report) {
            eprintln!("bench_bringup: {path} has a stage at index {i} whose status is not \"pass\", \"fail\" or \"skipped\"");
            std::process::exit(2);
        }
        if let Some(i) = empty_stage_name(&report) {
            eprintln!("bench_bringup: {path} has a stage at index {i} whose stage name is empty");
            std::process::exit(2);
        }
        if let Some(i) = blank_stage_name(&report) {
            eprintln!("bench_bringup: {path} has a stage at index {i} whose stage name is blank");
            std::process::exit(2);
        }
        if let Some(i) = padded_stage_name(&report) {
            eprintln!("bench_bringup: {path} has a stage at index {i} whose stage name has leading or trailing whitespace");
            std::process::exit(2);
        }
        if let Some(i) = unknown_stage_name(&report) {
            eprintln!("bench_bringup: {path} has a stage at index {i} whose stage name is not a bench bring-up stage");
            std::process::exit(2);
        }
        if blank_stop_reason(&report) {
            eprintln!("bench_bringup: {path} has stop_reason that is empty or blank");
            std::process::exit(2);
        }
        if let Some(i) = bad_bus_iface_name(&report) {
            eprintln!("bench_bringup: {path} has bus_ifaces at index {i} that is empty, blank or padded with whitespace");
            std::process::exit(2);
        }
        if let Some(i) = invalid_bus_iface_name(&report) {
            eprintln!("bench_bringup: {path} has bus_ifaces at index {i} that is not a valid Linux interface name");
            std::process::exit(2);
        }
        if let Some(i) = duplicate_stage_name(&report) {
            eprintln!("bench_bringup: {path} has a stage at index {i} whose stage name repeats an earlier stage");
            std::process::exit(2);
        }
        if let Some(i) = duplicate_bus_iface(&report) {
            eprintln!("bench_bringup: {path} has bus_ifaces at index {i} that repeats an earlier interface name");
            std::process::exit(2);
        }
        if padded_stop_reason(&report) {
            eprintln!("bench_bringup: {path} has stop_reason with leading or trailing whitespace");
            std::process::exit(2);
        }
        if let Some(i) = pass_with_failed_stage(&report) {
            eprintln!(
                "bench_bringup: {path} has verdict \"pass\" but a stage at index {i} whose status is \"fail\""
            );
            std::process::exit(2);
        }
        if let Some(i) = empty_jog_waits(&report) {
            eprintln!(
                "bench_bringup: {path} has a stage at index {i} whose jog_worst_wait_us is empty"
            );
            std::process::exit(2);
        }
        if let Some(i) = jog_waits_off_commission(&report) {
            eprintln!(
                "bench_bringup: {path} has a stage at index {i} whose jog_worst_wait_us is on a stage other than commission"
            );
            std::process::exit(2);
        }
        if let Some(i) = jog_waits_beyond_bus_ifaces(&report) {
            eprintln!(
                "bench_bringup: {path} has a stage at index {i} whose jog_worst_wait_us lists more buses than bus_ifaces"
            );
            std::process::exit(2);
        }
        if let Some(i) = jog_waits_on_skipped_commission(&report) {
            eprintln!(
                "bench_bringup: {path} has a stage at index {i} whose jog_worst_wait_us is on a skipped commission stage"
            );
            std::process::exit(2);
        }
        match control_char_text(&report) {
            Some(None) => {
                eprintln!(
                    "bench_bringup: {path} has stop_reason that contains a control character"
                );
                std::process::exit(2);
            }
            Some(Some(i)) => {
                eprintln!(
                    "bench_bringup: {path} has a stage at index {i} whose detail contains a control character"
                );
                std::process::exit(2);
            }
            None => {}
        }
        if let Some(key) = duplicate_json_key(&text) {
            eprintln!("bench_bringup: {path} has the key \"{key}\" more than once in an object");
            std::process::exit(2);
        }
        let bus = select_bus(std::slice::from_ref(&report));
        let (breached, lines) = slo(&report, bus);
        emit(if as_csv {
            quantum_control_core::bench::summary_csv_bus(
                &[(path.clone(), report.clone())],
                budget,
                bus,
            )
        } else if as_json {
            quantum_control_core::bench::summary_json_bus(&report, budget, bus).to_string() + "\n"
        } else {
            quantum_control_core::bench::format_summary_bus(&report, bus) + &lines
        });
        std::process::exit(i32::from(report["verdict"] != "pass" || breached));
    }
    // bench_bringup --diff BEFORE AFTER [--json] compares two saved control.bench_bringup/1 reports (a directory stands for its latest), and --diff DIR compares the second-latest report in DIR with its latest, without touching a bus.
    if let Some(i) = args.iter().position(|a| a == "--diff") {
        // A directory stands for its latest control.bench_bringup/1 report in sorted filename order.
        let read = |path: &String| -> Result<serde_json::Value, String> {
            if std::path::Path::new(path).is_dir() {
                return reports_in(path)
                    .map(|mut found| found.pop().expect("reports_in is not empty").1);
            }
            let text =
                std::fs::read_to_string(path).map_err(|e| format!("cannot read {path}: {e}"))?;
            let v: serde_json::Value =
                serde_json::from_str(&text).map_err(|e| format!("{path} is not JSON: {e}"))?;
            if v["schema"] != "control.bench_bringup/1" {
                return Err(format!("{path} is not a control.bench_bringup/1 report"));
            }
            if let Some(bad) = bad_verdict(&v) {
                return Err(format!(
                    "{path} has verdict {bad}, not \"pass\" or \"fail\""
                ));
            }
            if let Some(bad) = bad_stages(&v) {
                return Err(format!("{path} has stages {bad}, not an array"));
            }
            if let Some(i) = bad_stage_entry(&v) {
                return Err(format!(
                    "{path} has a stages entry at index {i} that is not an object"
                ));
            }
            if bad_jog_waits(&v) {
                return Err(format!(
                    "{path} has jog_worst_wait_us that is not an array of microseconds"
                ));
            }
            if bad_bus_ifaces(&v) {
                return Err(format!(
                    "{path} has bus_ifaces that is not an array of interface names"
                ));
            }
            if let Some(i) = bad_stage_name(&v) {
                return Err(format!(
                    "{path} has a stage at index {i} with no stage name"
                ));
            }
            if let Some(i) = bad_stage_status(&v) {
                return Err(format!("{path} has a stage at index {i} with no status"));
            }
            if let Some(i) = bad_stage_ms(&v) {
                return Err(format!(
                    "{path} has a stage at index {i} whose ms is not a non-negative number"
                ));
            }
            if bad_stop_reason(&v) {
                return Err(format!(
                    "{path} has stop_reason that is not a string or null"
                ));
            }
            if let Some(i) = bad_stage_detail(&v) {
                return Err(format!(
                    "{path} has a stage at index {i} whose detail is not a string"
                ));
            }
            if let Some(i) = unknown_stage_status(&v) {
                return Err(
                    format!("{path} has a stage at index {i} whose status is not \"pass\", \"fail\" or \"skipped\""),
                );
            }
            if let Some(i) = empty_stage_name(&v) {
                return Err(format!(
                    "{path} has a stage at index {i} whose stage name is empty"
                ));
            }
            if let Some(i) = blank_stage_name(&v) {
                return Err(format!(
                    "{path} has a stage at index {i} whose stage name is blank"
                ));
            }
            if let Some(i) = padded_stage_name(&v) {
                return Err(format!("{path} has a stage at index {i} whose stage name has leading or trailing whitespace"));
            }
            if let Some(i) = unknown_stage_name(&v) {
                return Err(format!("{path} has a stage at index {i} whose stage name is not a bench bring-up stage"));
            }
            if blank_stop_reason(&v) {
                return Err(format!("{path} has stop_reason that is empty or blank"));
            }
            if let Some(i) = bad_bus_iface_name(&v) {
                return Err(format!("{path} has bus_ifaces at index {i} that is empty, blank or padded with whitespace"));
            }
            if let Some(i) = invalid_bus_iface_name(&v) {
                return Err(format!(
                    "{path} has bus_ifaces at index {i} that is not a valid Linux interface name"
                ));
            }
            if let Some(i) = duplicate_stage_name(&v) {
                return Err(format!(
                    "{path} has a stage at index {i} whose stage name repeats an earlier stage"
                ));
            }
            if let Some(i) = duplicate_bus_iface(&v) {
                return Err(format!(
                    "{path} has bus_ifaces at index {i} that repeats an earlier interface name"
                ));
            }
            if padded_stop_reason(&v) {
                return Err(format!(
                    "{path} has stop_reason with leading or trailing whitespace"
                ));
            }
            if let Some(i) = pass_with_failed_stage(&v) {
                return Err(format!(
                    "{path} has verdict \"pass\" but a stage at index {i} whose status is \"fail\""
                ));
            }
            if let Some(i) = empty_jog_waits(&v) {
                return Err(format!(
                    "{path} has a stage at index {i} whose jog_worst_wait_us is empty"
                ));
            }
            if let Some(i) = jog_waits_off_commission(&v) {
                return Err(format!(
                    "{path} has a stage at index {i} whose jog_worst_wait_us is on a stage other than commission"
                ));
            }
            if let Some(i) = jog_waits_beyond_bus_ifaces(&v) {
                return Err(format!(
                    "{path} has a stage at index {i} whose jog_worst_wait_us lists more buses than bus_ifaces"
                ));
            }
            if let Some(i) = jog_waits_on_skipped_commission(&v) {
                return Err(format!(
                    "{path} has a stage at index {i} whose jog_worst_wait_us is on a skipped commission stage"
                ));
            }
            match control_char_text(&v) {
                Some(None) => {
                    return Err(format!(
                        "{path} has stop_reason that contains a control character"
                    ));
                }
                Some(Some(i)) => {
                    return Err(format!(
                        "{path} has a stage at index {i} whose detail contains a control character"
                    ));
                }
                None => {}
            }
            if let Some(key) = duplicate_json_key(&text) {
                return Err(format!(
                    "{path} has the key \"{key}\" more than once in an object"
                ));
            }
            Ok(v)
        };
        // --max-jog-wait-us US: a positive budget on the later report's jog waits; its value is not an operand.
        let budget_at = args.iter().position(|a| a == "--max-jog-wait-us");
        let budget = match budget_at.map(|b| args.get(b + 1)) {
            None => None,
            Some(Some(v)) if !v.starts_with("--") => match v.parse::<u64>() {
                Ok(us) if us > 0 => Some(us),
                _ => {
                    eprintln!("bench_bringup: --max-jog-wait-us needs a positive integer of microseconds, got {v:?}");
                    std::process::exit(2);
                }
            },
            Some(_) => {
                eprintln!(
                    "bench_bringup: --max-jog-wait-us needs a positive integer of microseconds"
                );
                std::process::exit(2);
            }
        };
        let budget_value = budget_at.and_then(|b| args.get(b + 1));
        // --bus SEL: diff only one bus, by index or by the interface name a report ties to it.
        let bus_at = args.iter().position(|a| a == "--bus");
        let bus_selector = match bus_at.map(|b| args.get(b + 1)) {
            None => None,
            Some(Some(v)) if !v.starts_with("--") && !v.is_empty() => Some(v.clone()),
            _ => {
                eprintln!("bench_bringup: --bus needs a bus index or interface name");
                std::process::exit(2);
            }
        };
        // --max-jog-wait-delta-us US: how much a bus's jog wait may rise from before to after; 0 allows no rise.
        let delta_at = args.iter().position(|a| a == "--max-jog-wait-delta-us");
        let delta_budget = match delta_at.map(|b| args.get(b + 1)) {
            None => None,
            Some(Some(v)) if !v.starts_with("--") => match v.parse::<u64>() {
                Ok(us) => Some(us),
                _ => {
                    eprintln!("bench_bringup: --max-jog-wait-delta-us needs a non-negative integer of microseconds, got {v:?}");
                    std::process::exit(2);
                }
            },
            Some(_) => {
                eprintln!("bench_bringup: --max-jog-wait-delta-us needs a non-negative integer of microseconds");
                std::process::exit(2);
            }
        };
        let delta_value = delta_at.and_then(|b| args.get(b + 1));
        let operands: Vec<&String> = args[i + 1..]
            .iter()
            .filter(|a| {
                *a != "--json"
                    && *a != "--max-jog-wait-us"
                    && *a != "--max-jog-wait-delta-us"
                    && Some(*a) != budget_value
                    && Some(*a) != delta_value
                    && *a != "--bus"
                    && *a != "--csv"
                    && *a != "--out"
                    && Some(*a) != out_path.as_ref()
                    && Some(*a) != bus_selector.as_ref()
            })
            .collect();
        let select_bus = |before: &serde_json::Value, after: &serde_json::Value| {
            bus_selector.as_deref().map(|sel| {
                let pair = [before.clone(), after.clone()];
                quantum_control_core::bench::trend_bus_index(&pair, sel)
                    .filter(|b| {
                        pair.iter()
                            .filter_map(quantum_control_core::bench::jog_worst_wait_us)
                            .any(|w| *b < w.len())
                    })
                    .unwrap_or_else(|| {
                        eprintln!("bench_bringup: --bus {sel:?} matches no bus in these reports");
                        std::process::exit(2);
                    })
            })
        };
        // --diff DIR compares the second-latest report in DIR with its latest.
        if let [dir] = operands[..] {
            let pair = if std::path::Path::new(dir).is_dir() {
                reports_in(dir).and_then(|found| match &found[..] {
                    [.., (_, before), (_, after)] => Ok((before.clone(), after.clone())),
                    _ => Err(format!(
                        "{dir} holds fewer than 2 control.bench_bringup/1 reports"
                    )),
                })
            } else {
                Err(format!(
                    "{dir} is not a directory; --diff needs BEFORE and AFTER, or one directory"
                ))
            };
            match pair {
                Ok((before, after)) => {
                    let d = quantum_control_core::bench::diff_reports(&before, &after);
                    let d = match budget {
                        Some(us) => {
                            quantum_control_core::bench::apply_diff_jog_wait_budget(d, &after, us)
                        }
                        None => d,
                    };
                    let d = match delta_budget {
                        Some(us) => quantum_control_core::bench::apply_diff_jog_wait_delta(d, us),
                        None => d,
                    };
                    let d = match select_bus(&before, &after) {
                        Some(b) => quantum_control_core::bench::filter_diff_bus(d, b),
                        None => d,
                    };
                    if args.iter().any(|a| a == "--csv") {
                        emit(quantum_control_core::bench::diff_csv(&d));
                    } else if args.iter().any(|a| a == "--json") {
                        emit(format!("{d}\n"));
                    } else {
                        emit(quantum_control_core::bench::render_diff(&d));
                    }
                    std::process::exit(d["exit_code"].as_i64().unwrap_or(1) as i32);
                }
                Err(e) => {
                    eprintln!("bench_bringup: {e}");
                    std::process::exit(2);
                }
            }
        }
        let (Some(before), Some(after)) = (
            operands.first().copied().filter(|_| operands.len() == 2),
            operands.get(1).copied(),
        ) else {
            eprintln!("usage: bench_bringup --diff BEFORE AFTER [--json] | bench_bringup --diff DIR [--json]");
            std::process::exit(2);
        };
        let (before, after) = (read(before), read(after));
        let (Ok(before), Ok(after)) = (&before, &after) else {
            for e in [before.as_ref().err(), after.as_ref().err()]
                .into_iter()
                .flatten()
            {
                eprintln!("bench_bringup: {e}");
            }
            std::process::exit(2);
        };
        let d = quantum_control_core::bench::diff_reports(before, after);
        let d = match budget {
            Some(us) => quantum_control_core::bench::apply_diff_jog_wait_budget(d, after, us),
            None => d,
        };
        let d = match delta_budget {
            Some(us) => quantum_control_core::bench::apply_diff_jog_wait_delta(d, us),
            None => d,
        };
        let d = match select_bus(before, after) {
            Some(b) => quantum_control_core::bench::filter_diff_bus(d, b),
            None => d,
        };
        if args.iter().any(|a| a == "--csv") {
            emit(quantum_control_core::bench::diff_csv(&d));
        } else if args.iter().any(|a| a == "--json") {
            emit(format!("{d}\n"));
        } else {
            emit(quantum_control_core::bench::render_diff(&d));
        }
        std::process::exit(d["exit_code"].as_i64().unwrap_or(1) as i32);
    }
    // bench_bringup --trend FILE_OR_DIR [FILE_OR_DIR...] [--json] summarizes saved control.bench_bringup/1 reports in the order given, without touching a bus.
    if let Some(i) = args.iter().position(|a| a == "--trend") {
        // --max-jog-wait-us US: a positive budget; its value is not a report file.
        let budget_at = args.iter().position(|a| a == "--max-jog-wait-us");
        let budget = match budget_at.map(|b| args.get(b + 1)) {
            None => None,
            Some(Some(v)) if !v.starts_with("--") => match v.parse::<u64>() {
                Ok(us) if us > 0 => Some(us),
                _ => {
                    eprintln!("bench_bringup: --max-jog-wait-us needs a positive integer of microseconds, got {v:?}");
                    std::process::exit(2);
                }
            },
            Some(_) => {
                eprintln!(
                    "bench_bringup: --max-jog-wait-us needs a positive integer of microseconds"
                );
                std::process::exit(2);
            }
        };
        let budget_value = budget_at.and_then(|b| args.get(b + 1));
        // --max-jog-wait-delta-us US: how much a bus's jog wait may rise between consecutive runs; 0 allows no rise.
        let delta_at = args.iter().position(|a| a == "--max-jog-wait-delta-us");
        let delta_budget = match delta_at.map(|b| args.get(b + 1)) {
            None => None,
            Some(Some(v)) if !v.starts_with("--") => match v.parse::<u64>() {
                Ok(us) => Some(us),
                _ => {
                    eprintln!("bench_bringup: --max-jog-wait-delta-us needs a non-negative integer of microseconds, got {v:?}");
                    std::process::exit(2);
                }
            },
            Some(_) => {
                eprintln!("bench_bringup: --max-jog-wait-delta-us needs a non-negative integer of microseconds");
                std::process::exit(2);
            }
        };
        let delta_value = delta_at.and_then(|b| args.get(b + 1));
        // --max-jog-wait-drift-us US: how much a bus's jog wait may rise from its first recording run to its latest; 0 allows no rise.
        let drift_at = args.iter().position(|a| a == "--max-jog-wait-drift-us");
        let drift_budget = match drift_at.map(|b| args.get(b + 1)) {
            None => None,
            Some(Some(v)) if !v.starts_with("--") => match v.parse::<u64>() {
                Ok(us) => Some(us),
                _ => {
                    eprintln!("bench_bringup: --max-jog-wait-drift-us needs a non-negative integer of microseconds, got {v:?}");
                    std::process::exit(2);
                }
            },
            Some(_) => {
                eprintln!("bench_bringup: --max-jog-wait-drift-us needs a non-negative integer of microseconds");
                std::process::exit(2);
            }
        };
        let drift_value = drift_at.and_then(|b| args.get(b + 1));
        // --last N: trend only the latest N reports of the series, so older archives stay but do not count.
        let last_at = args.iter().position(|a| a == "--last");
        let last = match last_at.map(|b| args.get(b + 1)) {
            None => None,
            Some(Some(v)) if !v.starts_with("--") => match v.parse::<usize>() {
                Ok(n) if n > 0 => Some(n),
                _ => {
                    eprintln!("bench_bringup: --last needs a positive integer of runs, got {v:?}");
                    std::process::exit(2);
                }
            },
            Some(_) => {
                eprintln!("bench_bringup: --last needs a positive integer of runs");
                std::process::exit(2);
            }
        };
        let last_value = last_at.and_then(|b| args.get(b + 1));
        // --bus SEL: trend only one bus, by index or by the interface name a report ties to it.
        let bus_at = args.iter().position(|a| a == "--bus");
        let bus_selector = match bus_at.map(|b| args.get(b + 1)) {
            None => None,
            Some(Some(v)) if !v.starts_with("--") && !v.is_empty() => Some(v.clone()),
            _ => {
                eprintln!("bench_bringup: --bus needs a bus index or interface name");
                std::process::exit(2);
            }
        };
        let files: Vec<&String> = args[i + 1..]
            .iter()
            .filter(|a| {
                *a != "--json"
                    && *a != "--max-jog-wait-us"
                    && *a != "--max-jog-wait-delta-us"
                    && *a != "--max-jog-wait-drift-us"
                    && *a != "--last"
                    && *a != "--csv"
                    && *a != "--bus"
                    && Some(*a) != bus_selector.as_ref()
                    && Some(*a) != budget_value
                    && Some(*a) != delta_value
                    && Some(*a) != drift_value
                    && Some(*a) != last_value
                    && *a != "--out"
                    && Some(*a) != out_path.as_ref()
                    && *a != "--only-failed"
                    && *a != "--only-passed"
                    && *a != "--min-wait-us"
                    && Some(*a) != min_wait_value
                    && *a != "--max-wait-us"
                    && Some(*a) != max_wait_value
                    && *a != "--match"
                    && Some(*a) != match_value
                    && *a != "--exclude"
                    && Some(*a) != exclude_value
                    && *a != "--first"
                    && Some(*a) != first_value
                    && *a != "--reverse"
                    && *a != "--fail-on-empty"
                    && *a != "--quiet"
                    && *a != "--no-header"
                    && *a != "--count"
                    && *a != "--names"
                    && *a != "--failed-count"
                    && *a != "--passed-count"
                    && *a != "--p95-wait-us"
                    && *a != "--worst-name"
                    && *a != "--latest-name"
                    && *a != "--max-failed"
                    && Some(*a) != max_failed_value
                    && *a != "--max-fail-rate"
                    && Some(*a) != max_fail_rate_value
                    && *a != "--min-reports"
                    && Some(*a) != min_reports_value
            })
            .collect();
        let mut reports = Vec::new();
        let mut report_names: Vec<String> = Vec::new();
        let mut errors = Vec::new();
        for path in &files {
            if !std::path::Path::new(path).is_dir() {
                let text =
                    std::fs::read_to_string(path).map_err(|e| format!("cannot read {path}: {e}"));
                match text.as_ref().map_err(Clone::clone).and_then(|t| {
                    serde_json::from_str::<serde_json::Value>(t)
                        .map_err(|e| format!("{path} is not JSON: {e}"))
                }) {
                    Ok(v) if v["schema"] == "control.bench_bringup/1" => {
                        if let Some(bad) = bad_verdict(&v) {
                            errors.push(format!(
                                "{path} has verdict {bad}, not \"pass\" or \"fail\""
                            ));
                            continue;
                        }
                        if let Some(bad) = bad_stages(&v) {
                            errors.push(format!("{path} has stages {bad}, not an array"));
                            continue;
                        }
                        if let Some(i) = bad_stage_entry(&v) {
                            errors.push(format!(
                                "{path} has a stages entry at index {i} that is not an object"
                            ));
                            continue;
                        }
                        if bad_jog_waits(&v) {
                            errors.push(format!(
                                "{path} has jog_worst_wait_us that is not an array of microseconds"
                            ));
                            continue;
                        }
                        if bad_bus_ifaces(&v) {
                            errors.push(format!(
                                "{path} has bus_ifaces that is not an array of interface names"
                            ));
                            continue;
                        }
                        if let Some(i) = bad_stage_name(&v) {
                            errors.push(format!(
                                "{path} has a stage at index {i} with no stage name"
                            ));
                            continue;
                        }
                        if let Some(i) = bad_stage_status(&v) {
                            errors.push(format!("{path} has a stage at index {i} with no status"));
                            continue;
                        }
                        if let Some(i) = bad_stage_ms(&v) {
                            errors.push(format!("{path} has a stage at index {i} whose ms is not a non-negative number"));
                            continue;
                        }
                        if bad_stop_reason(&v) {
                            errors.push(format!(
                                "{path} has stop_reason that is not a string or null"
                            ));
                            continue;
                        }
                        if let Some(i) = bad_stage_detail(&v) {
                            errors.push(format!(
                                "{path} has a stage at index {i} whose detail is not a string"
                            ));
                            continue;
                        }
                        if let Some(i) = unknown_stage_status(&v) {
                            errors.push(format!("{path} has a stage at index {i} whose status is not \"pass\", \"fail\" or \"skipped\""));
                            continue;
                        }
                        if let Some(i) = empty_stage_name(&v) {
                            errors.push(format!(
                                "{path} has a stage at index {i} whose stage name is empty"
                            ));
                            continue;
                        }
                        if let Some(i) = blank_stage_name(&v) {
                            errors.push(format!(
                                "{path} has a stage at index {i} whose stage name is blank"
                            ));
                            continue;
                        }
                        if let Some(i) = padded_stage_name(&v) {
                            errors.push(format!("{path} has a stage at index {i} whose stage name has leading or trailing whitespace"));
                            continue;
                        }
                        if let Some(i) = unknown_stage_name(&v) {
                            errors.push(format!("{path} has a stage at index {i} whose stage name is not a bench bring-up stage"));
                            continue;
                        }
                        if blank_stop_reason(&v) {
                            errors.push(format!("{path} has stop_reason that is empty or blank"));
                            continue;
                        }
                        if let Some(i) = bad_bus_iface_name(&v) {
                            errors.push(format!("{path} has bus_ifaces at index {i} that is empty, blank or padded with whitespace"));
                            continue;
                        }
                        if let Some(i) = invalid_bus_iface_name(&v) {
                            errors.push(format!("{path} has bus_ifaces at index {i} that is not a valid Linux interface name"));
                            continue;
                        }
                        if let Some(i) = duplicate_stage_name(&v) {
                            errors.push(format!("{path} has a stage at index {i} whose stage name repeats an earlier stage"));
                            continue;
                        }
                        if let Some(i) = duplicate_bus_iface(&v) {
                            errors.push(format!("{path} has bus_ifaces at index {i} that repeats an earlier interface name"));
                            continue;
                        }
                        if padded_stop_reason(&v) {
                            errors.push(format!(
                                "{path} has stop_reason with leading or trailing whitespace"
                            ));
                            continue;
                        }
                        if let Some(i) = pass_with_failed_stage(&v) {
                            errors.push(format!(
                                "{path} has verdict \"pass\" but a stage at index {i} whose status is \"fail\""
                            ));
                            continue;
                        }
                        if let Some(i) = empty_jog_waits(&v) {
                            errors.push(format!(
                                "{path} has a stage at index {i} whose jog_worst_wait_us is empty"
                            ));
                            continue;
                        }
                        if let Some(i) = jog_waits_off_commission(&v) {
                            errors.push(format!(
                                "{path} has a stage at index {i} whose jog_worst_wait_us is on a stage other than commission"
                            ));
                            continue;
                        }
                        if let Some(i) = jog_waits_beyond_bus_ifaces(&v) {
                            errors.push(format!(
                                "{path} has a stage at index {i} whose jog_worst_wait_us lists more buses than bus_ifaces"
                            ));
                            continue;
                        }
                        if let Some(i) = jog_waits_on_skipped_commission(&v) {
                            errors.push(format!(
                                "{path} has a stage at index {i} whose jog_worst_wait_us is on a skipped commission stage"
                            ));
                            continue;
                        }
                        match control_char_text(&v) {
                            Some(None) => {
                                errors.push(format!(
                                    "{path} has stop_reason that contains a control character"
                                ));
                                continue;
                            }
                            Some(Some(i)) => {
                                errors.push(format!(
                                    "{path} has a stage at index {i} whose detail contains a control character"
                                ));
                                continue;
                            }
                            None => {}
                        }
                        if let Some(key) = text.as_ref().ok().and_then(|t| duplicate_json_key(t)) {
                            errors.push(format!(
                                "{path} has the key \"{key}\" more than once in an object"
                            ));
                            continue;
                        }
                        report_names.push(path.to_string());
                        reports.push(v);
                    }
                    Ok(_) => errors.push(format!("{path} is not a control.bench_bringup/1 report")),
                    Err(e) => errors.push(e),
                }
                continue;
            }
            // A directory stands for its .json files in sorted filename order; those that are not control.bench_bringup/1 reports are skipped.
            match reports_in(path).or_else(|e| {
                if (fail_on_empty || min_reports.is_some())
                    && e.ends_with("holds no control.bench_bringup/1 reports")
                {
                    Ok(Vec::new())
                } else {
                    Err(e)
                }
            }) {
                Ok(found) => {
                    reports.extend(found.into_iter().filter(|(f, _)| name_matches(f)).map(
                        |(f, v)| {
                            report_names.push(f.display().to_string());
                            v
                        },
                    ))
                }
                Err(e) => errors.push(e),
            }
        }
        if files.is_empty() {
            errors.push("usage: bench_bringup --trend FILE [FILE...] [--json]".into());
        }
        if !errors.is_empty() {
            for e in &errors {
                eprintln!("bench_bringup: {e}");
            }
            std::process::exit(2);
        }
        let bus = bus_selector.as_deref().map(|sel| {
            quantum_control_core::bench::trend_bus_index(&reports, sel)
                .filter(|b| {
                    reports
                        .iter()
                        .filter_map(quantum_control_core::bench::jog_worst_wait_us)
                        .any(|w| *b < w.len())
                })
                .unwrap_or_else(|| {
                    eprintln!("bench_bringup: --bus {sel:?} matches no bus in these reports");
                    std::process::exit(2);
                })
        });
        if last.is_some() && files.len() == 1 && !std::path::Path::new(files[0]).is_dir() {
            eprintln!(
                "bench_bringup: --last needs a directory or a series of reports, not a single file"
            );
            std::process::exit(2);
        }
        if only_passed && !(files.len() == 1 && std::path::Path::new(files[0]).is_dir()) {
            eprintln!(
                "bench_bringup: --only-passed needs --summary DIR or --trend DIR, not single files"
            );
            std::process::exit(2);
        }
        if only_failed && !(files.len() == 1 && std::path::Path::new(files[0]).is_dir()) {
            eprintln!(
                "bench_bringup: --only-failed needs --summary DIR or --trend DIR, not single files"
            );
            std::process::exit(2);
        }
        if exclude_at.is_some() && !(files.len() == 1 && std::path::Path::new(files[0]).is_dir()) {
            eprintln!(
                "bench_bringup: --exclude needs --summary DIR or --trend DIR, not single files"
            );
            std::process::exit(2);
        }
        if match_at.is_some() && !(files.len() == 1 && std::path::Path::new(files[0]).is_dir()) {
            eprintln!(
                "bench_bringup: --match needs --summary DIR or --trend DIR, not single files"
            );
            std::process::exit(2);
        }
        if max_wait_at.is_some() && !(files.len() == 1 && std::path::Path::new(files[0]).is_dir()) {
            eprintln!(
                "bench_bringup: --max-wait-us needs --summary DIR or --trend DIR, not single files"
            );
            std::process::exit(2);
        }
        if min_wait_at.is_some() && !(files.len() == 1 && std::path::Path::new(files[0]).is_dir()) {
            eprintln!(
                "bench_bringup: --min-wait-us needs --summary DIR or --trend DIR, not single files"
            );
            std::process::exit(2);
        }
        if first_at.is_some() && !(files.len() == 1 && std::path::Path::new(files[0]).is_dir()) {
            eprintln!(
                "bench_bringup: --first needs --summary DIR or --trend DIR, not single files"
            );
            std::process::exit(2);
        }
        if latest_name && !(files.len() == 1 && std::path::Path::new(files[0]).is_dir()) {
            eprintln!(
                "bench_bringup: --latest-name needs --summary DIR or --trend DIR, not single files"
            );
            std::process::exit(2);
        }
        if worst_name && !(files.len() == 1 && std::path::Path::new(files[0]).is_dir()) {
            eprintln!(
                "bench_bringup: --worst-name needs --summary DIR or --trend DIR, not single files"
            );
            std::process::exit(2);
        }
        if p95_wait && !(files.len() == 1 && std::path::Path::new(files[0]).is_dir()) {
            eprintln!(
                "bench_bringup: --p95-wait-us needs --summary DIR or --trend DIR, not single files"
            );
            std::process::exit(2);
        }
        if passed_count_flag && !(files.len() == 1 && std::path::Path::new(files[0]).is_dir()) {
            eprintln!(
                "bench_bringup: --passed-count needs --summary DIR or --trend DIR, not single files"
            );
            std::process::exit(2);
        }
        if failed_count_flag && !(files.len() == 1 && std::path::Path::new(files[0]).is_dir()) {
            eprintln!(
                "bench_bringup: --failed-count needs --summary DIR or --trend DIR, not single files"
            );
            std::process::exit(2);
        }
        if names && !(files.len() == 1 && std::path::Path::new(files[0]).is_dir()) {
            eprintln!(
                "bench_bringup: --names needs --summary DIR or --trend DIR, not single files"
            );
            std::process::exit(2);
        }
        if count && !(files.len() == 1 && std::path::Path::new(files[0]).is_dir()) {
            eprintln!(
                "bench_bringup: --count needs --summary DIR or --trend DIR, not single files"
            );
            std::process::exit(2);
        }
        if max_fail_rate.is_some() && !(files.len() == 1 && std::path::Path::new(files[0]).is_dir())
        {
            eprintln!(
                "bench_bringup: --max-fail-rate needs --summary DIR or --trend DIR, not single files"
            );
            std::process::exit(2);
        }
        if max_failed.is_some() && !(files.len() == 1 && std::path::Path::new(files[0]).is_dir()) {
            eprintln!(
                "bench_bringup: --max-failed needs --summary DIR or --trend DIR, not single files"
            );
            std::process::exit(2);
        }
        if no_header && !(files.len() == 1 && std::path::Path::new(files[0]).is_dir()) {
            eprintln!(
                "bench_bringup: --no-header needs --csv with --summary DIR or --trend DIR, not single files"
            );
            std::process::exit(2);
        }
        if quiet && !(files.len() == 1 && std::path::Path::new(files[0]).is_dir()) {
            eprintln!(
                "bench_bringup: --quiet needs --summary DIR or --trend DIR, not single files"
            );
            std::process::exit(2);
        }
        if min_reports.is_some() && !(files.len() == 1 && std::path::Path::new(files[0]).is_dir()) {
            eprintln!(
                "bench_bringup: --min-reports needs --summary DIR or --trend DIR, not single files"
            );
            std::process::exit(2);
        }
        if fail_on_empty && !(files.len() == 1 && std::path::Path::new(files[0]).is_dir()) {
            eprintln!(
                "bench_bringup: --fail-on-empty needs --summary DIR or --trend DIR, not single files"
            );
            std::process::exit(2);
        }
        if reverse && !(files.len() == 1 && std::path::Path::new(files[0]).is_dir()) {
            eprintln!(
                "bench_bringup: --reverse needs --summary DIR or --trend DIR, not single files"
            );
            std::process::exit(2);
        }
        let total = reports.len();
        if let Some(n) = last {
            reports.drain(..total.saturating_sub(n));
            report_names.drain(..total.saturating_sub(n));
        }
        if let Some(n) = first {
            reports.truncate(n);
            report_names.truncate(n);
        }
        let mut zipped: Vec<_> = report_names.drain(..).zip(reports.drain(..)).collect();
        if only_failed {
            zipped.retain(|(_, r)| {
                r["verdict"] != "pass"
                    || budget.is_some_and(|b| {
                        quantum_control_core::bench::summary_jog_wait_budget_bus(r, b, bus).0
                    })
            });
        }
        if only_passed {
            zipped.retain(|(_, r)| {
                r["verdict"] == "pass"
                    && !budget.is_some_and(|b| {
                        quantum_control_core::bench::summary_jog_wait_budget_bus(r, b, bus).0
                    })
            });
        }
        if let Some(min) = min_wait {
            zipped.retain(|(_, r)| {
                quantum_control_core::bench::jog_worst_wait_us(r)
                    .and_then(|waits| match bus {
                        Some(b) => waits.get(b).copied(),
                        None => waits.into_iter().max(),
                    })
                    .is_some_and(|w| w >= min)
            });
        }
        if let Some(max) = max_wait {
            zipped.retain(|(_, r)| {
                quantum_control_core::bench::jog_worst_wait_us(r)
                    .and_then(|waits| match bus {
                        Some(b) => waits.get(b).copied(),
                        None => waits.into_iter().max(),
                    })
                    .is_some_and(|w| w <= max)
            });
        }
        (report_names, reports) = zipped.into_iter().unzip();
        let t = quantum_control_core::bench::trend_reports(&reports);
        let t = match budget {
            Some(us) => quantum_control_core::bench::apply_jog_wait_budget(t, us, &reports),
            None => t,
        };
        let t = match delta_budget {
            Some(us) => quantum_control_core::bench::apply_trend_jog_wait_delta(t, us, &reports),
            None => t,
        };
        let t = match drift_budget {
            Some(us) => quantum_control_core::bench::apply_trend_jog_wait_drift(t, us, &reports),
            None => t,
        };
        let t = match last {
            Some(_) => quantum_control_core::bench::mark_trend_window(t, total),
            None => t,
        };
        let t = match bus {
            Some(b) => quantum_control_core::bench::filter_trend_bus(t, b),
            None => t,
        };
        if names && reverse {
            report_names.reverse();
        }
        if failed_count_flag {
            emit(format!(
                "{}\n",
                reports.iter().filter(|r| r["verdict"] != "pass").count()
            ));
        } else if passed_count_flag {
            emit(format!(
                "{}\n",
                reports.iter().filter(|r| r["verdict"] == "pass").count()
            ));
        } else if latest_name {
            emit(latest_of(report_names.clone()));
        } else if worst_name {
            emit(worst_named(
                report_names
                    .iter()
                    .zip(&reports)
                    .filter_map(|(name, r)| Some((name.clone(), worst_wait(r, bus)?)))
                    .collect(),
            ));
        } else if p95_wait {
            emit(p95_of(
                reports.iter().filter_map(|r| worst_wait(r, bus)).collect(),
            ));
        } else if names {
            emit(report_names.iter().fold(String::new(), |mut out, n| {
                out += &format!("{n}\n");
                out
            }));
        } else if count {
            emit(format!("{}\n", reports.len()));
        } else if args.iter().any(|a| a == "--csv") {
            let csv = quantum_control_core::bench::trend_csv(&reports, &t, bus);
            emit(if reverse {
                let mut lines = csv.lines();
                let mut groups: Vec<Vec<&str>> = Vec::new();
                for line in lines.by_ref().skip(1) {
                    match groups.last_mut() {
                        Some(g) if g[0].split(',').next() == line.split(',').next() => g.push(line),
                        _ => groups.push(vec![line]),
                    }
                }
                let mut out = String::from("run,verdict,bus,jog_worst_wait_us,delta_us,slo\n");
                for g in groups.iter().rev() {
                    for line in g {
                        out += line;
                        out.push('\n');
                    }
                }
                out
            } else {
                csv
            });
        } else if args.iter().any(|a| a == "--json") {
            emit(format!("{t}\n"));
        } else {
            emit(quantum_control_core::bench::render_trend(&t));
        }
        let code = t["exit_code"].as_i64().unwrap_or(1) as i32;
        let code = if max_failed.is_some() || max_fail_rate.is_some() {
            i32::from(
                failed_over_budget(
                    reports.iter().filter(|r| r["verdict"] != "pass").count(),
                    reports.len(),
                ) || [
                    "slo_breached",
                    "jog_wait_delta_breached",
                    "jog_wait_drift_breached",
                ]
                .iter()
                .any(|k| t[*k] == true),
            )
        } else {
            code
        };
        std::process::exit(
            if (fail_on_empty && reports.is_empty())
                || min_reports.is_some_and(|n| reports.len() < n)
            {
                1
            } else {
                code
            },
        );
    }
    let (Some(ifaces), Some(layout), Some(target)) =
        (flag("--can"), flag("--layout"), flag("--target"))
    else {
        eprintln!("usage: bench_bringup --can IFACE[,IFACE...] --layout FILE --target R1,R2,R3 [--feedback 0x29,...[;0x701,...]] [--vmax V] [--amax A] [--jmax J] [--yes] [--timing enforce|report] [--endpoints FILE|bundled] [--nm-per-amp KT] [--search-first] [--summary [FILE]] | bench_bringup --diff BEFORE AFTER [--json] | bench_bringup --trend FILE [FILE...] [--json] [--max-jog-wait-us US]");
        std::process::exit(2);
    };
    // --max-jog-wait-us US on a live run: a positive budget, checked before any bus is touched.
    let live_budget = match args
        .iter()
        .position(|a| a == "--max-jog-wait-us")
        .map(|b| args.get(b + 1))
    {
        None => None,
        Some(Some(v)) if !v.starts_with("--") => match v.parse::<u64>() {
            Ok(us) if us > 0 => Some(us),
            _ => {
                eprintln!(
                    "bench_bringup: --max-jog-wait-us needs a positive integer of microseconds, got {v:?}"
                );
                std::process::exit(2);
            }
        },
        Some(_) => {
            eprintln!("bench_bringup: --max-jog-wait-us needs a positive integer of microseconds");
            std::process::exit(2);
        }
    };
    let number =
        |name: &str, default: f64| flag(name).and_then(|v| v.parse().ok()).unwrap_or(default);
    let ifaces: Vec<String> = ifaces.split(',').map(str::to_string).collect();
    let target: Vec<f64> = target
        .split(',')
        .filter_map(|t| t.trim().parse().ok())
        .collect();
    let layout = std::fs::read_to_string(&layout)
        .map_err(|e| e.to_string())
        .and_then(|t| Layout::parse(&t).map_err(|e| format!("{e:?}")));
    let (Ok(layout), Ok(target_rad)) = (layout, <[f64; AXES]>::try_from(target)) else {
        eprintln!("need a readable layout with {AXES} joints and {AXES} target positions");
        std::process::exit(2);
    };
    let yes = args.iter().any(|a| a == "--yes");
    let limit = JointLimits {
        min_rad: -std::f64::consts::PI,
        max_rad: std::f64::consts::PI,
        velocity_rad_s: number("--vmax", 1.0),
        accel_rad_s2: number("--amax", 3.0),
        jerk_rad_s3: number("--jmax", 20.0),
    };
    // The firmware's endpoint file ('bundled' picks the vendored one) gives commissioning the watchdog ids and the homing the Get_Iq id.
    let endpoints = match flag("--endpoints").map(|p| match p.as_str() {
        BUNDLED_SPEC => Ok(p),
        _ => std::fs::read_to_string(&p).map_err(|e| format!("--endpoints {p}: {e}")),
    }) {
        None => None,
        Some(Ok(text)) => Some(text),
        Some(Err(e)) => {
            eprintln!("bench_bringup: {e}");
            std::process::exit(2);
        }
    };
    let iq = match iq_for_buses(
        &ifaces,
        &layout,
        endpoints.as_deref(),
        flag("--nm-per-amp").and_then(|v| v.parse().ok()),
    ) {
        Ok(iq) => iq,
        Err(e) => {
            eprintln!("bench_bringup: {e}");
            std::process::exit(2);
        }
    };
    let cfg = Config {
        buses: ifaces
            .into_iter()
            .zip(
                flag("--feedback")
                    .unwrap_or_default()
                    .split(';')
                    .map(|group| {
                        group
                            .split(',')
                            .filter_map(|t| {
                                u32::from_str_radix(t.trim().trim_start_matches("0x"), 16).ok()
                            })
                            .collect::<Vec<u32>>()
                    })
                    .chain(std::iter::repeat(Vec::new())),
            )
            .map(|(iface, feedback)| Bus { iface, feedback })
            .collect(),
        layout,
        enforce_timing: flag("--timing").as_deref() != Some("report"),
        commission: Options {
            yes,
            endpoints,
            ..Options::default()
        },
        iq,
        search_first: args.iter().any(|a| a == "--search-first"),
        target_rad,
        limits: [limit; AXES],
    };
    let seq = run(&cfg, &mut |prompt| {
        eprintln!("{prompt} (type yes)");
        std::io::stdin()
            .lock()
            .lines()
            .next()
            .and_then(Result::ok)
            .is_some_and(|l| l.trim() == "yes")
    });
    let json = seq.to_json();
    let report: serde_json::Value = serde_json::from_str(&json).expect("the report is JSON");
    if args.iter().any(|a| a == "--summary") {
        // The summary goes to stderr so stdout stays the JSON report that scripts and CI parse.
        eprint!("{}", quantum_control_core::bench::format_summary(&report));
    }
    // --max-jog-wait-us on a live run: the SLO lines go to stderr, so the stdout report stays control.bench_bringup/1 unchanged.
    let (breached, lines) = match live_budget {
        Some(us) => quantum_control_core::bench::summary_jog_wait_budget(&report, us),
        None => (false, String::new()),
    };
    eprint!("{lines}");
    println!("{json}");
    std::process::exit(i32::from(!seq.passed() || breached));
}
