//! Full-rate handle check for the parser and the revolution builder.
//!
//! The sensor fills roughly 92 % of the 921 600 baud line: about 1800 frames per
//! second, one 47-byte frame every 0.56 ms. This example feeds synthetic frames
//! at that rate through the production parser and builder as fast as the host
//! can, and reports what one second of the real stream costs in CPU time.
//!
//! ```text
//! cargo run -p xbot-lidar --release --example soak -- 30
//! ```
//!
//! The argument is the duration of the *stream* to fold, not the wall time the
//! example runs for. No port and no clock are involved, so the number is the
//! parsing cost only; the serial driver adds its own. On the Zero 2 W it answers
//! N1's "load under 5 % of one core" before the adapter is plugged in.

use std::process::ExitCode;
use std::time::{Duration, Instant};

use xbot_lidar::synthetic::revolution;
use xbot_lidar::{FrameParser, ScanBuilder, ScanConfig, FRAME_LEN};

/// Same size as the driver's read buffer, so chunk boundaries split frames the
/// way they do on the wire.
const CHUNK: usize = 4096;

/// Nominal revolution rate of the STL-27L at 3600 deg/s.
const REVOLUTIONS_PER_SECOND: f64 = 10.0;

fn main() -> ExitCode {
    match run() {
        Ok(()) => ExitCode::SUCCESS,
        Err(message) => {
            eprintln!("soak: {message}");
            ExitCode::FAILURE
        }
    }
}

fn run() -> Result<(), String> {
    let seconds = parse_seconds(std::env::args().nth(1))?;
    let revolutions = (seconds * REVOLUTIONS_PER_SECOND).round() as u64;
    if revolutions < 2 {
        return Err("the duration must cover at least two revolutions".to_owned());
    }

    // One revolution of bytes, reused: the parser must not care that a turn
    // looks like the previous one, and a varying range exercises the binning.
    let mut wire = Vec::with_capacity(180 * FRAME_LEN);
    for frame in revolution(|frame, point| 1000 + ((frame * 12 + point) % 4000) as u16) {
        wire.extend_from_slice(&frame);
    }

    let config = ScanConfig::default();
    let mut parser = FrameParser::new();
    let mut builder = ScanBuilder::new(config).map_err(|error| format!("{error:?}"))?;
    let mut frames = Vec::with_capacity(CHUNK / FRAME_LEN + 1);
    let mut scans = 0u64;

    let started = Instant::now();
    for turn in 0..revolutions {
        for chunk in wire.chunks(CHUNK) {
            frames.clear();
            parser.feed(chunk, &mut frames);
            let now_ms = turn * (1000 / REVOLUTIONS_PER_SECOND as u64);
            for frame in &frames {
                if builder.push(frame, now_ms).is_some() {
                    scans += 1;
                }
            }
        }
    }
    let elapsed = started.elapsed();

    let parser_stats = parser.stats();
    let scan_stats = builder.stats();
    let simulated = Duration::from_secs_f64(seconds);
    let ratio = elapsed.as_secs_f64() / simulated.as_secs_f64() * 100.0;

    println!(
        "{:.0} s of stream ({} revolutions, {} bytes) folded in {:.1} ms",
        seconds,
        revolutions,
        revolutions * wire.len() as u64,
        elapsed.as_secs_f64() * 1000.0
    );
    println!(
        "scans {}, frames {}, crc errors {}, skipped {}, implausible {}, {:.0} points per scan",
        scans,
        parser_stats.frames,
        parser_stats.crc_errors,
        parser_stats.skipped,
        parser_stats.implausible,
        scan_stats.points as f64 / scans.max(1) as f64
    );
    println!(
        "one second of the real stream costs {:.1} ms of CPU, {:.2} % of one core",
        elapsed.as_secs_f64() * 1000.0 / seconds,
        ratio
    );

    // One revolution is still open at the end: the builder hands a turn over
    // when the next one starts. The rest is an acceptance check, not a print.
    if parser_stats.crc_errors != 0 || parser_stats.skipped != 0 || parser_stats.implausible != 0 {
        return Err("the stream was not clean; the counters must stay at zero".to_owned());
    }
    if scans + 1 != revolutions {
        return Err(format!(
            "{revolutions} revolutions produced {scans} scans; the builder lost or split a turn"
        ));
    }
    Ok(())
}

fn parse_seconds(argument: Option<String>) -> Result<f64, String> {
    let Some(raw) = argument else {
        return Ok(30.0);
    };
    let seconds: f64 = raw
        .parse()
        .map_err(|_| format!("{raw:?} is not a number of seconds"))?;
    if !seconds.is_finite() || seconds <= 0.0 {
        return Err("the duration must be a positive number of seconds".to_owned());
    }
    Ok(seconds)
}
