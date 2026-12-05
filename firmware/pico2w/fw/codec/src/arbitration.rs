//! Latest-value command arbitration from `docs/protocol.md`.
//!
//! Freshness, deflection timing and authority windows are evaluated by the
//! caller; this module only applies the documented precedence order.

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SetpointSource {
    /// Not armed or nothing fresh: zero setpoint, balancing continues.
    None,
    Radio,
    Mission,
    Console,
}

/// Selects the single source allowed to propose a setpoint this cycle.
pub fn select_source(
    radio_armed: bool,
    mission_fresh: bool,
    radio_reassert_active: bool,
    console_setpoint_valid: bool,
    radio_link_up: bool,
) -> SetpointSource {
    if !radio_armed {
        return SetpointSource::None;
    }
    // A human stick deflection takes over from an always-fresh mission stream
    // for `radio_reassert_ms`; autonomy must never lock the operator out.
    if radio_reassert_active {
        return SetpointSource::Radio;
    }
    if mission_fresh {
        return SetpointSource::Mission;
    }
    if console_setpoint_valid {
        return SetpointSource::Console;
    }
    if radio_link_up {
        return SetpointSource::Radio;
    }
    SetpointSource::None
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn disarmed_radio_wins_over_every_source() {
        assert_eq!(
            select_source(false, true, true, true, true),
            SetpointSource::None
        );
    }

    #[test]
    fn precedence_matches_the_protocol() {
        assert_eq!(
            select_source(true, true, false, true, true),
            SetpointSource::Mission
        );
        assert_eq!(
            select_source(true, true, true, true, true),
            SetpointSource::Radio
        );
        assert_eq!(
            select_source(true, false, true, true, true),
            SetpointSource::Radio
        );
        assert_eq!(
            select_source(true, false, false, true, true),
            SetpointSource::Console
        );
        assert_eq!(
            select_source(true, false, false, false, true),
            SetpointSource::Radio
        );
        assert_eq!(
            select_source(true, false, false, false, false),
            SetpointSource::None
        );
    }
}
