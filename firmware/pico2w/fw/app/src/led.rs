//! Motion and status indicator on a single WS2812B pixel.
//!
//! The pixel is display-only: it reads the newest mainboard feedback and never
//! feeds the controller, the safety gate or the command path. Direction is the
//! measured forward wheel speed, so a robot held still by hand shows the armed
//! blink, not a motion colour, even while the stick asks for motion. The state
//! machine, the pack voltage and the mainboard link add the status codes defined
//! in `xbot_core::indicator`. The console `LED` command holds one steady colour
//! instead, which is how the pixel is checked without a mainboard.

use embassy_rp::peripherals::PIO0;
use embassy_rp::pio_programs::ws2812::{Grb, PioWs2812};
use embassy_time::{Duration, Timer};
use smart_leds::RGB8;
use xbot_core::config::RobotConfig;
use xbot_core::indicator::{
    indicator_color, IndicatorColor, IndicatorInput, FORWARD, GREEN, REVERSE,
};
use xbot_fw_codec::console::LedOverride;

use crate::shared::{now_ms, RUNTIME};
use crate::xinfo;

/// Poll period. The blink phase is recomputed from the clock on every poll, so
/// this only bounds the edge resolution, not the blink rate.
const POLL_MS: u64 = 20;

/// Full-brightness colour sweep at boot. It proves the PIO/DMA path, the data
/// line and the pixel supply without a console or a mainboard, and it is not
/// scaled by `[indicator] brightness` because a dim pixel is hard to tell from
/// a dead one.
const BOOT_SWEEP_MS: u64 = 120;

#[embassy_executor::task]
pub async fn led_task(mut led: PioWs2812<'static, PIO0, 2, 1, Grb>, config: RobotConfig) -> ! {
    let indicator = config.indicator;
    let stale_ms = config.timing.command_timeout_ms as u32;
    let warn_v = config.voltage.warn_v;
    // Track what the strip already shows so a steady state costs no PIO or DMA
    // traffic. `None` forces the first write, which also clears a pixel left lit
    // by a previous boot.
    let mut shown: Option<IndicatorColor> = None;

    if indicator.enabled {
        for color in [REVERSE, GREEN, FORWARD] {
            led.write(&[rgb(color)]).await;
            Timer::after(Duration::from_millis(BOOT_SWEEP_MS)).await;
        }
    }

    loop {
        Timer::after(Duration::from_millis(POLL_MS)).await;
        let (input, bench, sleeping) = {
            let runtime = RUNTIME.lock().await;
            let frame = runtime.last_feedback;
            let stale = runtime.mainboard_age_ms() > stale_ms;
            // A frame older than the command timeout is no measurement at all:
            // it neither shows motion nor claims a pack voltage.
            let fresh = frame.filter(|_| !stale);
            let input = IndicatorInput {
                state: runtime.state,
                forward_rpm: fresh.map(|frame| frame.forward_speed_rpm()).unwrap_or(0.0),
                link_stale: stale,
                link_seen: frame.is_some(),
                battery_low: fresh
                    .is_some_and(|frame| f32::from(frame.battery_centi_v) / 100.0 <= warn_v),
            };
            (input, runtime.led_override, runtime.sleeping)
        };

        let color = if indicator.enabled && !sleeping {
            // The bench override is a steady colour: a blinking pixel is harder
            // to confirm by eye than a held one.
            match bench {
                Some(LedOverride::Blue) => FORWARD,
                Some(LedOverride::Red) => REVERSE,
                Some(LedOverride::Dark) => IndicatorColor::DARK,
                None => indicator_color(input, now_ms(), indicator),
            }
            .scaled(indicator.brightness)
        } else {
            // Sleep wins over every status code, including fault and link-lost:
            // the point of the mode is that the strip is completely dark at
            // night while the Pico and Raspberry Pi keep running.
            IndicatorColor::DARK
        };

        if shown != Some(color) {
            led.write(&[rgb(color)]).await;
            // A colour change is a rare, debuggable event: the log tells a
            // bench operator whether a dark pixel is a wiring fault or the
            // firmware never asked for light.
            xinfo!("indicator {:02X}{:02X}{:02X}", color.r, color.g, color.b);
            shown = Some(color);
        }
    }
}

fn rgb(color: IndicatorColor) -> RGB8 {
    RGB8 {
        r: color.r,
        g: color.g,
        b: color.b,
    }
}
