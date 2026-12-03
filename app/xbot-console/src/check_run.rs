//! Headless driver for the bench check.
//!
//! Uses the same [`BenchCheck`] script as the window, so a test can run from a
//! terminal or a bring-up script without a display. The link layer already
//! owns reconnects and the closing safety commands.

use std::time::{Duration, Instant};

use crate::check::{Action, BenchCheck, Outcome};
use crate::link::{LinkEvent, LinkHandle};
use crate::model::{CoreTelemetry, MbTelemetry};
use crate::protocol::Message;

/// A section older than this cannot prove the firmware is still `IDLE`.
const SECTION_STALE: Duration = Duration::from_millis(500);

pub struct Report {
    pub passed: usize,
    pub failed: usize,
    pub skipped: usize,
}

fn fresh<T: Copy>(value: Option<T>, at: Option<Instant>) -> Option<T> {
    value.filter(|_| at.is_some_and(|timestamp| timestamp.elapsed() <= SECTION_STALE))
}

/// Opens `port`, runs the script once and prints every step as it finishes.
pub fn run(port: &str, budget: Duration) -> Result<Report, String> {
    let started = Instant::now();
    let mut link = LinkHandle::connect(port.to_owned()).map_err(|error| error.to_string())?;
    let mut check: Option<BenchCheck> = None;
    let mut core: Option<CoreTelemetry> = None;
    let mut mb: Option<MbTelemetry> = None;
    let mut core_at: Option<Instant> = None;
    let mut mb_at: Option<Instant> = None;
    let mut printed = 0;

    loop {
        if started.elapsed() >= budget {
            return Err(format!(
                "bench check timed out after {} s",
                budget.as_secs()
            ));
        }

        let events = link.drain();
        for event in events {
            match event {
                LinkEvent::Connected { .. } => {
                    check = Some(BenchCheck::new(Instant::now()));
                }
                LinkEvent::Disconnected { reason } => {
                    return Err(format!("link lost: {reason}"));
                }
                LinkEvent::Notice(text) => eprintln!("link: {text}"),
                LinkEvent::Message { message, .. } => {
                    if let Some(check) = check.as_mut() {
                        match message.as_ref() {
                            Message::Core(value) => {
                                core = Some(*value);
                                core_at = Some(Instant::now());
                            }
                            Message::Mb(value) => {
                                mb = Some(*value);
                                mb_at = Some(Instant::now());
                            }
                            _ => {}
                        }
                        check.observe(&message, fresh(core, core_at), fresh(mb, mb_at));
                    }
                }
            }
        }

        if let Some(active) = check.as_mut() {
            for action in active.poll(Instant::now(), fresh(core, core_at), fresh(mb, mb_at)) {
                if let Action::Send(line) = action {
                    let _ = link.send(line.to_owned());
                }
            }

            for result in active.results().iter().skip(printed) {
                if !result.outcome.is_finished() {
                    break;
                }
                println!("{:<5} {}", result.outcome.label(), result.name);
                if !result.detail.is_empty() {
                    println!("      {}", result.detail);
                }
                printed += 1;
            }

            if !active.is_running() {
                let (passed, failed) = active.tally();
                let skipped = active
                    .results()
                    .iter()
                    .filter(|result| result.outcome == Outcome::Skipped)
                    .count();
                // The link layer writes the closing safety commands on drop.
                drop(link);
                return Ok(Report {
                    passed,
                    failed,
                    skipped,
                });
            }
        }

        std::thread::sleep(Duration::from_millis(10));
    }
}
