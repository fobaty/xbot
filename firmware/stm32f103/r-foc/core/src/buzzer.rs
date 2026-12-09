//! Faithful translation of the C buzzer state machine.
//!
//! Source of truth: `DMA1_Channel1_IRQHandler` in `xbot-fork/Src/bldc.c` and
//! the beep helpers in `xbot-fork/Src/util.c`. The state machine is kept
//! separate from the GPIO so it can be tested on the host: [`Buzzer::tick`]
//! runs once per 16 kHz control tick and returns the action the caller must
//! apply to the buzzer pin.
//!
//! The C code drives the buzzer from the ADC/DMA interrupt, not from a timer.
//! The tick rate is therefore the PWM frequency (16 kHz); the port keeps the
//! same rate, and only the tick source changes while the ADC layer is ported.

/// Action the caller must apply to the buzzer GPIO after a tick.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BuzzerAction {
    /// Leave the pin unchanged.
    None,
    /// Toggle the pin (square wave).
    Toggle,
    /// Drive the pin low (buzzer off).
    SetLow,
}

/// State of the C buzzer engine.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Buzzer {
    timer: u32,
    freq: u8,
    pattern: u8,
    count: u8,
    prev: bool,
    idx: u8,
}

impl Buzzer {
    pub const fn new() -> Self {
        Self {
            timer: 0,
            freq: 0,
            pattern: 0,
            count: 0,
            prev: false,
            idx: 0,
        }
    }

    /// `beepCount(cnt, freq, pattern)` in `util.c`.
    pub fn set(&mut self, count: u8, freq: u8, pattern: u8) {
        self.count = count;
        self.freq = freq;
        self.pattern = pattern;
    }

    /// Direct assignment used by `poweronMelody`/`poweroff` and the blocking
    /// beep helpers, which touch only `buzzerFreq`.
    pub fn set_freq(&mut self, freq: u8) {
        self.freq = freq;
    }

    /// `buzzerCount = 0` before a blocking beep.
    pub fn set_count(&mut self, count: u8) {
        self.count = count;
    }

    pub fn freq(&self) -> u8 {
        self.freq
    }

    pub fn timer(&self) -> u32 {
        self.timer
    }

    /// One tick of the 16 kHz control interrupt. Mirrors the C block exactly:
    ///
    /// ```c
    /// buzzerTimer++;
    /// if (buzzerFreq != 0 && (buzzerTimer / 5000) % (buzzerPattern + 1) == 0) {
    ///   if (buzzerPrev == 0) {
    ///     buzzerPrev = 1;
    ///     if (++buzzerIdx > (buzzerCount + 2)) buzzerIdx = 1;
    ///   }
    ///   if (buzzerTimer % buzzerFreq == 0 &&
    ///       (buzzerIdx <= buzzerCount || buzzerCount == 0))
    ///     HAL_GPIO_TogglePin(...);
    /// } else if (buzzerPrev) {
    ///   HAL_GPIO_WritePin(..., GPIO_PIN_RESET);
    ///   buzzerPrev = 0;
    /// }
    /// ```
    pub fn tick(&mut self) -> BuzzerAction {
        self.timer = self.timer.wrapping_add(1);

        if self.freq != 0 && (self.timer / 5000).is_multiple_of(u32::from(self.pattern) + 1) {
            if !self.prev {
                self.prev = true;
                self.idx = self.idx.wrapping_add(1);
                // The C comparison promotes to int, so compare as u16 to keep
                // the same result for every u8 count.
                if u16::from(self.idx) > u16::from(self.count) + 2 {
                    self.idx = 1;
                }
            }
            if self.timer.is_multiple_of(u32::from(self.freq))
                && (self.idx <= self.count || self.count == 0)
            {
                return BuzzerAction::Toggle;
            }
            BuzzerAction::None
        } else if self.prev {
            self.prev = false;
            BuzzerAction::SetLow
        } else {
            BuzzerAction::None
        }
    }
}

impl Default for Buzzer {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn run(buzzer: &mut Buzzer, ticks: u32) -> (u32, u32) {
        let mut toggles = 0;
        let mut lows = 0;
        for _ in 0..ticks {
            match buzzer.tick() {
                BuzzerAction::Toggle => toggles += 1,
                BuzzerAction::SetLow => lows += 1,
                BuzzerAction::None => {}
            }
        }
        (toggles, lows)
    }

    #[test]
    fn silent_when_freq_is_zero() {
        let mut b = Buzzer::new();
        let (toggles, lows) = run(&mut b, 1_000);
        assert_eq!((toggles, lows), (0, 0));
        assert_eq!(b.timer(), 1_000);
    }

    #[test]
    fn continuous_tone_toggles_every_freq_ticks() {
        let mut b = Buzzer::new();
        b.set(0, 4, 0);
        let (toggles, lows) = run(&mut b, 100);
        assert_eq!(toggles, 25);
        assert_eq!(lows, 0);
    }

    #[test]
    fn zero_freq_drives_pin_low_once() {
        let mut b = Buzzer::new();
        b.set(0, 8, 0);
        run(&mut b, 8);
        b.set_freq(0);
        assert_eq!(b.tick(), BuzzerAction::SetLow);
        assert_eq!(b.tick(), BuzzerAction::None);
    }

    #[test]
    fn count_limits_the_number_of_active_windows() {
        // pattern = 1 alternates a 5000-tick active window with a 5000-tick
        // pause. With count = 1 only the first active window toggles.
        let mut b = Buzzer::new();
        b.set(1, 1, 1);

        let mut per_window = [0u32; 4];
        for window in per_window.iter_mut() {
            for _ in 0..5_000 {
                if b.tick() == BuzzerAction::Toggle {
                    *window += 1;
                }
            }
        }
        // The first active window is 4999 ticks because the timer starts at 1
        // and the boundary tick 5000 already belongs to the pause. Window 3 has
        // idx 2 > count, so it is silent; window 4 is the pause again.
        assert_eq!(per_window, [4_999, 0, 0, 0]);
    }

    #[test]
    fn idx_wraps_after_two_pause_windows() {
        // After count + 2 windows the index resets and the next active window
        // toggles again, matching the C `++buzzerIdx > (buzzerCount + 2)`.
        let mut b = Buzzer::new();
        b.set(1, 1, 1);
        let mut windows = [0u32; 8];
        for window in windows.iter_mut() {
            for _ in 0..5_000 {
                if b.tick() == BuzzerAction::Toggle {
                    *window += 1;
                }
            }
        }
        // idx runs 1, 2, 3 on the active windows, resets to 1 at timer 30000,
        // and toggles again from there. The block boundary at 30000 lands on
        // the first tick of the active window.
        assert_eq!(windows, [4_999, 0, 0, 0, 0, 1, 4_999, 0]);
    }
}
