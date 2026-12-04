//! Hardware watchdog feeding, gated by a healthy balance cycle.
//!
//! The watchdog is not started while disarmed: `docs/safety.md` requires a
//! feed only after a healthy balance step, a fresh IMU sample and a valid
//! mainboard feedback frame in the same cycle.

use embassy_rp::watchdog::Watchdog;
use embassy_time::{Duration, Timer};
use xbot_core::config::RobotConfig;
use xbot_core::state::{Event, FaultCode, State};

use crate::shared::{now_ms, RUNTIME};

#[embassy_executor::task]
pub async fn watchdog_task(mut watchdog: Watchdog, config: RobotConfig) -> ! {
    let timeout_ms = config.timing.command_timeout_ms as u32;
    let deadline = Duration::from_millis(u64::from(timeout_ms.saturating_mul(2)));
    let poll = Duration::from_millis((config.timing.balance_period_ms * 4.0) as u64);
    watchdog.pause_on_debug(true);
    let mut started = false;

    loop {
        let mut feed = false;
        {
            let mut runtime = RUNTIME.lock().await;
            if runtime.state == State::Balance {
                if !started {
                    // Arming already required a fresh IMU sample, a valid
                    // mainboard frame and a tilt inside the limit, so the first
                    // feed may follow the arm itself. Without this the first
                    // poll could judge a timestamp left over from the last
                    // disarmed session and bite immediately.
                    watchdog.start(deadline);
                    started = true;
                    feed = true;
                } else if now_ms().wrapping_sub(runtime.last_healthy_ms) <= timeout_ms {
                    feed = true;
                } else {
                    crate::xwarn!("watchdog bite: no healthy cycle for {} ms", timeout_ms);
                    runtime.record(FaultCode::WatchdogBite);
                    runtime.apply(Event::WatchdogBite);
                }
            } else {
                // A started RP2350 watchdog cannot be stopped, so keep feeding
                // outside BALANCE; otherwise every normal disarm would reset
                // the board. The Fault state already zeroes the command, which
                // is why it is fed too.
                feed = true;
            }
        }
        if started && feed {
            watchdog.feed(deadline);
        }
        Timer::after(poll).await;
    }
}
