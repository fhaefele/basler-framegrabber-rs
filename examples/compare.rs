//! Offline two-camera comparison. This program never runs the adapters.
//!
//! `cargo run --locked --example compare -- plan 4` prints four ordered pairs
//! of attempts per mode. Record each attempt under its exact plan line.
//! `cargo run --locked --example compare -- check 4 < series.txt` reports
//! every attempt. Reject the entire comparison if any attempt fails.
//!
//! Only collect evidence after a clean link baseline. Use guarded, isolated
//! optimized workers, disabled driver timeouts and software deadlines. Verify
//! stopped triggers, grounded outputs and release before any switch. A failed
//! attempt ends with `failed STAGE` instead of the remaining rows. STAGE is
//! discovery, startup, capture or shutdown. Only continue with independent
//! confirmation of safe shutdown. Never retry in place.
//!
//! Trace format after each plan line, in order (times in ns).
//!
//! ```text
//! rig BOARD LEFT RIGHT Acq_QuadCXP12Area APPLET_VERSION SDK_VERSION PYLON_VERSION DRIVER_VERSION
//! setup 2448x2048+0+0 Mono8 EXPOSURE TRIGGER PERIOD BUFFERS AFFINITY SCHEDULER WARMUP MEASURED
//! policy optimized guarded clean-baseline timeout-disabled software-deadline borrowed-pair ID_SOURCE
//! cold DISCOVERY STARTUP
//! pair ID_A RECEIVED_A COPIED_A ID_B RECEIVED_B COPIED_B RELEASED
//! end CPU PULSES MISSED_A MISSED_B LOSSES_A LOSSES_B LINK_A LINK_B
//! closed triggers-stopped outputs-grounded released
//! ```
//!
//! Use consistent positive integer aliases for board, cameras, trigger source,
//! CPU placement and scheduling. Keep the mapping private. Versions are dotted
//! numbers. SDK_VERSION accepts the optional build and hexadecimal revision
//! reported by the Framegrabber SDK. Match actual readbacks, including verified
//! period and at least two buffers per camera. Exposure must be shorter than
//! the period. Both cameras must have the stated settings. Keep the first two
//! rows identical across the series. WARMUP and MEASURED count pairs, at least
//! one and two respectively, at most 60,000 in total.
//!
//! In a fresh process, time DISCOVERY from the first API initialization until
//! both requested cameras have been identified. Time STARTUP from that point
//! until both channels are configured and armed, before starting pulses.
//! Include any connection work performed during discovery in DISCOVERY.
//!
//! For every pulse, including warm-up, borrow both images. Record RECEIVED on
//! the monotonic host clock immediately upon borrowing each image. Release both
//! before the next pair and record RELEASED after the last release. COPIED
//! is zero in borrow mode, or the bytes copied into each preallocated destination.
//! Buffer the trace in memory. Keep disk, preview and compression outside the
//! measurement. ID_SOURCE identifies the actual evidence supplied by the adapter.
//!
//! - `frame-number` uses each Framegrabber SDK `Frame::number` from 1. Check
//!   that both `Frame::session` values agree and stay unchanged.
//! - `block-id` requires acquisition through the native pylon API itself.
//!   Use valid block IDs. The two origins can differ. Reject unavailable
//!   IDs and never substitute a retrieval counter.
//!
//! CPU is process CPU time across all threads between the final warm-up release
//! and the final measured release. Read the counters after arming before pulses
//! and again after stopping the generator and draining both channels. PULSES
//! is the delta of the shared generator's pulse count, including warm-up. Check
//! trigger misses, transfer errors, lost frames and link counter increases per
//! camera. Fail the trial on extra frames, missing or ambiguous readings (including
//! uncertain wraps), changed sessions or a failed release.
//!
//! The checker can only validate reported evidence. Independently audit the
//! rig, adapter implementations, counter readings and guard logs.
//! IDs and counts alone cannot prove simultaneous exposure. No delivery latency
//! is inferred from unrelated clocks.

use basler_framegrabber::{APPLET, supports_sdk};
use std::{
    env,
    io::{self, BufRead, Read, Write},
    process::ExitCode,
};

#[cfg(test)]
#[path = "compare/tests.rs"]
mod tests;

const IMAGE_BYTES: u64 = 2448 * 2048;
const USAGE: &str = "usage: compare plan|check EVEN_PAIRS_PER_MODE (2 to 100)";

#[derive(Clone, Copy, PartialEq, Eq)]
enum Api {
    Framegrabber,
    Pylon,
}

struct Trial {
    api: Api,
    header: String,
    copied: u64,
}

fn plan(pairs: usize) -> Vec<Trial> {
    let mut trials = Vec::new();
    let mut apis = [Api::Framegrabber, Api::Pylon];
    for round in 1..=pairs {
        for (mode, copied) in [("borrow", 0), ("copy", IMAGE_BYTES)] {
            for api in apis {
                let name = match api {
                    Api::Framegrabber => "framegrabber-sdk",
                    Api::Pylon => "pylon-native",
                };
                trials.push(Trial {
                    api,
                    header: format!("trial {round} {mode} {name}"),
                    copied,
                });
            }
        }
        apis.reverse();
    }
    trials
}

type Checked<T> = Result<T, &'static str>;

fn number(text: &str) -> Checked<u64> {
    text.parse().map_err(|_| "expected unsigned integer")
}

fn positive(text: &str) -> Checked<u64> {
    match number(text)? {
        0 => Err("expected positive integer"),
        value => Ok(value),
    }
}

#[derive(Default)]
struct Channel {
    last_id: Option<u64>,
    last_received: u64,
    jitter: Vec<u64>,
}

impl Channel {
    fn observe(&mut self, id: u64, received: u64, period: u64, measured: bool) -> Checked<()> {
        if self
            .last_id
            .is_some_and(|last| last.checked_add(1) != Some(id))
        {
            return Err("frame ID discontinuity");
        }
        if measured {
            self.jitter
                .push((received - self.last_received).abs_diff(period));
        }
        self.last_id = Some(id);
        self.last_received = received;
        Ok(())
    }

    fn percentiles(&mut self) -> [u64; 4] {
        self.jitter.sort_unstable();
        let n = self.jitter.len();
        [50, 95, 99, 100].map(|p| self.jitter[(p * n).div_ceil(100) - 1])
    }
}

#[derive(Default)]
struct Attempt {
    rows: u64,
    warmup: u64,
    total: u64,
    period: u64,
    discovery: u64,
    startup: u64,
    since: u64,
    released: u64,
    cpu: u64,
    a: Channel,
    b: Channel,
}

impl Attempt {
    fn read(&mut self, line: &str, trial: &Trial, matched: &mut [String; 2]) -> Checked<()> {
        self.rows += 1;
        let row: Vec<_> = line.split_ascii_whitespace().collect();
        match (self.rows, row.as_slice()) {
            (
                1,
                [
                    "rig",
                    board,
                    left,
                    right,
                    APPLET,
                    applet_version,
                    sdk,
                    pylon,
                    driver,
                ],
            ) => {
                positive(board)?;
                if positive(left)? == positive(right)? {
                    return Err("same camera twice");
                }
                if !supports_sdk(sdk) {
                    return Err("unsupported Framegrabber SDK");
                }
                if [applet_version, pylon, driver]
                    .iter()
                    .any(|v| !v.contains('.') || v.split('.').any(|n| number(n).is_err()))
                {
                    return Err("missing or invalid versions");
                }
            }
            (
                2,
                [
                    "setup",
                    "2448x2048+0+0",
                    "Mono8",
                    exposure,
                    trigger,
                    period,
                    buffers,
                    affinity,
                    scheduler,
                    warmup,
                    measured,
                ],
            ) => {
                if !(2..=u64::from(u32::MAX)).contains(&number(buffers)?) {
                    return Err("invalid buffer count");
                }
                for field in [trigger, affinity, scheduler] {
                    positive(field)?;
                }
                self.period = positive(period)?;
                if positive(exposure)? >= self.period {
                    return Err("exposure must be shorter than the period");
                }
                self.warmup = positive(warmup)?;
                let measured = number(measured)?;
                // Keep the entire acquisition below a 16-bit pulse counter cycle.
                self.total = self.warmup.saturating_add(measured);
                if measured < 2 || self.total > 60_000 {
                    return Err("need at least two measured pairs and at most 60000 total");
                }
            }
            (
                3,
                [
                    "policy",
                    "optimized",
                    "guarded",
                    "clean-baseline",
                    "timeout-disabled",
                    "software-deadline",
                    "borrowed-pair",
                    source,
                ],
            ) => match (trial.api, *source) {
                (Api::Framegrabber, "frame-number") | (Api::Pylon, "block-id") => {}
                _ => return Err("wrong ID source"),
            },
            (4, ["cold", discovery, startup]) => {
                self.discovery = positive(discovery)?;
                self.startup = positive(startup)?;
            }
            (n, ["pair", a, ta, bytes_a, b, tb, bytes_b, release])
                if (5..=self.total + 4).contains(&n) =>
            {
                let (ta, tb, release) = (number(ta)?, number(tb)?, number(release)?);
                if ta.min(tb) <= self.released || release < ta.max(tb) {
                    return Err("receipt or release out of order");
                }
                if number(bytes_a)? != trial.copied || number(bytes_b)? != trial.copied {
                    return Err("wrong copy size");
                }
                let index = n - 4;
                let (a, b) = (number(a)?, number(b)?);
                match trial.api {
                    Api::Framegrabber if a != index || b != index => {
                        return Err("unexpected frame number");
                    }
                    Api::Pylon if a == u64::MAX || b == u64::MAX => {
                        return Err("invalid block ID");
                    }
                    _ => {}
                }
                // Jitter uses only intervals fully inside the measurement.
                let measured = index > self.warmup + 1;
                self.a.observe(a, ta, self.period, measured)?;
                self.b.observe(b, tb, self.period, measured)?;
                if index == self.warmup {
                    self.since = release;
                }
                self.released = release;
            }
            (n, ["end", cpu, pulses, "0", "0", "0", "0", "0", "0"]) if n == self.total + 5 => {
                if number(pulses)? != self.total {
                    return Err("shared pulse count differs from pair count");
                }
                self.cpu = positive(cpu)?;
            }
            (n, ["closed", "triggers-stopped", "outputs-grounded", "released"])
                if n == self.total + 6 => {}
            (_, ["end", ..]) => return Err("pair count or fault counters not clean"),
            (_, ["closed", ..]) => return Err("shutdown unconfirmed"),
            _ => return Err("missing, unexpected or malformed evidence"),
        }
        if self.rows <= 2 {
            let expected = &mut matched[self.rows as usize - 1];
            if expected.is_empty() {
                line.clone_into(expected);
            } else if line != expected.as_str() {
                return Err("rig or workload changed");
            }
        }
        Ok(())
    }

    fn summary(&mut self) -> Checked<String> {
        if self.rows != self.total + 6 {
            return Err("incomplete attempt");
        }
        let frames = 2 * (self.total - self.warmup);
        let wall = self.released - self.since;
        let fps = frames as f64 * 1e9 / wall as f64;
        let cpu = self.cpu as f64 / frames as f64;
        Ok(format!(
            "discovery_ns={} startup_ns={} period_ns={} warmup_pairs={} pairs={} wall_ns={wall} \
             total_fps={fps:.3} cpu_ns/frame={cpu:.3} jitter_ns_A={:?} jitter_ns_B={:?}",
            self.discovery,
            self.startup,
            self.period,
            self.warmup,
            frames / 2,
            self.a.percentiles(),
            self.b.percentiles(),
        ))
    }
}

fn check(trials: &[Trial], mut input: impl BufRead, mut out: impl Write) -> io::Result<bool> {
    writeln!(
        out,
        "Absolute host inter-frame jitter in ns [median, p95, p99, worst] using nearest rank"
    )?;
    // The setup rows are canonical. Hold only these and one attempt's samples.
    let mut matched = [String::new(), String::new()];
    let mut ok = true;
    let mut count = 0_usize;
    let mut current: Checked<Attempt> = Ok(Attempt::default());
    let mut line = String::new();
    loop {
        line.clear();
        let size = input.by_ref().take(513).read_line(&mut line)?;
        if size > 512 || (size != 0 && !line.ends_with('\n')) {
            writeln!(out, "REJECTED oversized or truncated row")?;
            return Ok(false);
        }
        let row = line.trim_end();
        if size == 0 || row.starts_with("trial ") {
            if count > 0 {
                let result = current.and_then(|mut attempt| attempt.summary());
                match result {
                    Ok(summary) => writeln!(out, "{} {summary}", trials[count - 1].header)?,
                    Err(reason) => {
                        writeln!(out, "attempt {count} FAILED {reason}")?;
                        ok = false;
                    }
                }
            }
            if size == 0 {
                break;
            }
            current = if trials.get(count).is_some_and(|trial| trial.header == row) {
                Ok(Attempt::default())
            } else {
                Err("unplanned attempt or incorrect order")
            };
            count += 1;
        } else if count == 0 {
            writeln!(out, "REJECTED expected a trial header")?;
            return Ok(false);
        } else if let Ok(attempt) = &mut current {
            if let Some(stage) = row.strip_prefix("failed ") {
                current = Err(match stage {
                    "discovery" => "discovery",
                    "startup" => "startup",
                    "capture" => "capture",
                    "shutdown" => "shutdown",
                    _ => "adapter failure",
                });
            } else if let Err(error) = attempt.read(row, &trials[count - 1], &mut matched) {
                current = Err(error);
            }
        }
    }
    for trial in trials.iter().skip(count) {
        writeln!(out, "{} MISSING", trial.header)?;
        ok = false;
    }
    writeln!(out, "series {}", if ok { "complete" } else { "REJECTED" })?;
    Ok(ok)
}

fn main() -> Result<ExitCode, Box<dyn std::error::Error>> {
    let args: Vec<_> = env::args().skip(1).collect();
    let [action, count] = args.as_slice() else {
        return Err(USAGE.into());
    };
    let pairs = count.parse::<usize>().map_err(|_| USAGE)?;
    if !(2..=100).contains(&pairs) || !pairs.is_multiple_of(2) {
        return Err(USAGE.into());
    }
    let trials = plan(pairs);
    let mut out = io::stdout().lock();
    match action.as_str() {
        "plan" => {
            for trial in trials {
                writeln!(out, "{}", trial.header)?;
            }
        }
        "check" => {
            if !check(&trials, io::stdin().lock(), out)? {
                return Ok(ExitCode::FAILURE);
            }
        }
        _ => return Err(USAGE.into()),
    }
    Ok(ExitCode::SUCCESS)
}
