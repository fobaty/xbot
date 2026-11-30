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
        {
            let mut runtime = RUNTIME.lock().await;
            if runtime.state == State::Balance {
                if !started {
                    watchdog.start(deadline);
                    started = true;
                }
                if now_ms().wrapping_sub(runtime.last_healthy_ms) <= timeout_ms {
                    watchdog.feed(deadline);
                } else {
                    runtime.record(FaultCode::WatchdogBite);
                    runtime.apply(Event::WatchdogBite);
                }
            }
        }
        Timer::after(poll).await;
    }
}
