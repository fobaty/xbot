//! Faithful translation of the C beep sequences and the non-blocking pair cue.
//!
//! Source of truth: `poweronMelody`, `beepLong`, `beepShort`, `beepShortMany`,
//! `beepPair`, `beepService` and `poweroff` in `xbot-fork/Src/util.c`.
//!
//! The blocking helpers (`beepShort`, `beepLong`) only set the frequency, wait,
//! and clear it; the actual square wave is produced by [`crate::buzzer`] on the
//! 16 kHz tick. The sequences here are the pure data and the pair state machine
//! so they can be tested without hardware.

/// One step of the startup/poweroff melody, matching `HAL_Delay(100)`.
pub const STEP_MS: u32 = 100;

/// `beepShort`: `HAL_Delay(100)`.
pub const BEEP_SHORT_MS: u32 = 100;

/// `beepLong`: `HAL_Delay(500)`.
pub const BEEP_LONG_MS: u32 = 500;

/// `beepPair` holds each tone for 80 ms.
pub const BEEP_PAIR_HOLD_MS: u32 = 80;

/// `poweronMelody`: `for (i = 8; i >= 0; i--)`, i.e. a descending tone.
pub const POWERON_STEPS: [u8; 9] = [8, 7, 6, 5, 4, 3, 2, 1, 0];

/// `poweroff`: `for (i = 0; i < 8; i++)`, i.e. an ascending tone.
pub const POWEROFF_STEPS: [u8; 8] = [0, 1, 2, 3, 4, 5, 6, 7];

/// Frequencies produced by `beepShortMany(cnt, dir)` in call order.
///
/// C iterates `i` over even values and calls `beepShort(i + 3)`:
/// - `dir >= 0` ("increasing tone"): `i = 2*cnt, 2*cnt-2, ..., 2`
/// - `dir < 0` ("decreasing tone"): `i = 2, 4, ..., 2*cnt`
pub fn short_many_freqs(count: u8, increasing: bool) -> impl Iterator<Item = u8> {
    let top = 2 * u16::from(count);
    let mut i = if increasing { top } else { 2 };
    let end = if increasing { 2 } else { top };

    core::iter::from_fn(move || {
        let done = if increasing { i < end } else { i > end };
        if done {
            return None;
        }
        let freq = (i + 3) as u8;
        if increasing {
            i -= 2;
        } else {
            i += 2;
        }
        Some(freq)
    })
}

/// Action produced by the `beepPair`/`beepService` state machine.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PairAction {
    /// Nothing to do yet.
    None,
    /// `beepCount(0, freq, 0)`.
    SetFreq(u8),
    /// `buzzerFreq = 0`.
    Stop,
}

/// `beepPair` / `beepService` state, exactly as in `util.c`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BeepPair {
    step: u8,
    due_ms: u32,
}

impl BeepPair {
    pub const fn new() -> Self {
        Self { step: 0, due_ms: 0 }
    }

    /// `beepPair()`: first tone immediately, second tone after 80 ms.
    pub fn start(&mut self, now_ms: u32) -> PairAction {
        self.step = 1;
        self.due_ms = now_ms.wrapping_add(BEEP_PAIR_HOLD_MS);
        PairAction::SetFreq(6)
    }

    /// `beepService()`: advance the cue when the current tone has elapsed.
    pub fn service(&mut self, now_ms: u32) -> PairAction {
        if self.step == 0 {
            return PairAction::None;
        }
        // C: if ((int32_t)(HAL_GetTick() - beepPairTick) < 0) return;
        if (now_ms.wrapping_sub(self.due_ms) as i32) < 0 {
            return PairAction::None;
        }
        if self.step == 1 {
            self.step = 2;
            self.due_ms = now_ms.wrapping_add(BEEP_PAIR_HOLD_MS);
            PairAction::SetFreq(4)
        } else {
            self.step = 0;
            PairAction::Stop
        }
    }
}

impl Default for BeepPair {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn poweron_is_descending() {
        assert_eq!(POWERON_STEPS, [8, 7, 6, 5, 4, 3, 2, 1, 0]);
        assert_eq!(POWERON_STEPS.len() as u32 * STEP_MS, 900);
    }

    #[test]
    fn poweroff_is_ascending() {
        assert_eq!(POWEROFF_STEPS, [0, 1, 2, 3, 4, 5, 6, 7]);
    }

    #[test]
    fn short_many_increasing_matches_c() {
        let mut it = short_many_freqs(2, true);
        assert_eq!(it.next(), Some(7));
        assert_eq!(it.next(), Some(5));
        assert_eq!(it.next(), None);
    }

    #[test]
    fn short_many_decreasing_matches_c() {
        let mut it = short_many_freqs(2, false);
        assert_eq!(it.next(), Some(5));
        assert_eq!(it.next(), Some(7));
        assert_eq!(it.next(), None);
    }

    #[test]
    fn short_many_zero_is_empty() {
        assert_eq!(short_many_freqs(0, true).count(), 0);
        assert_eq!(short_many_freqs(0, false).count(), 0);
    }

    #[test]
    fn beep_pair_sequence_matches_c() {
        let mut pair = BeepPair::new();
        assert_eq!(pair.start(1_000), PairAction::SetFreq(6));
        assert_eq!(pair.service(1_079), PairAction::None);
        assert_eq!(pair.service(1_080), PairAction::SetFreq(4));
        assert_eq!(pair.service(1_159), PairAction::None);
        assert_eq!(pair.service(1_160), PairAction::Stop);
        assert_eq!(pair.service(1_200), PairAction::None);
    }

    #[test]
    fn beep_pair_handles_tick_wraparound() {
        let mut pair = BeepPair::new();
        // start at MAX-10 sets the first due time to 69 after wrapping.
        assert_eq!(pair.start(u32::MAX - 10), PairAction::SetFreq(6));
        assert_eq!(pair.service(50), PairAction::None);
        assert_eq!(pair.service(69), PairAction::SetFreq(4));
        assert_eq!(pair.service(148), PairAction::None);
        assert_eq!(pair.service(149), PairAction::Stop);
    }
}
