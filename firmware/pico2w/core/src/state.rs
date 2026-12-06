//! Safety state machine, fault taxonomy and bounded fault counting.

/// Firmware operating states.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum State {
    Boot,
    SelfTest,
    Idle,
    Balance,
    Damping,
    Fault,
    Shutdown,
    /// Latched emergency stop; only an explicit reset clears it.
    EStop,
}

impl State {
    /// Stable numeric tag used by telemetry lines on the debug console.
    pub const fn tag(self) -> u8 {
        match self {
            Self::Boot => 0,
            Self::SelfTest => 1,
            Self::Idle => 2,
            Self::Balance => 3,
            Self::Damping => 4,
            Self::Fault => 5,
            Self::Shutdown => 6,
            Self::EStop => 7,
        }
    }

    /// Decodes the stable telemetry tag. Unknown values are rejected rather
    /// than mapped to a safe-looking state.
    pub const fn from_tag(tag: u8) -> Option<Self> {
        match tag {
            0 => Some(Self::Boot),
            1 => Some(Self::SelfTest),
            2 => Some(Self::Idle),
            3 => Some(Self::Balance),
            4 => Some(Self::Damping),
            5 => Some(Self::Fault),
            6 => Some(Self::Shutdown),
            7 => Some(Self::EStop),
            _ => None,
        }
    }
}

/// Events accepted by the state machine.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Event {
    SelfTestPassed,
    SelfTestFailed,
    ArmRequest,
    Disarm,
    TiltCutoff,
    TiltRecovered,
    ChargerDetected,
    KillSwitch,
    WatchdogBite,
    FaultCleared,
    ShutdownRequested,
    ResetEStop,
}

/// Applies an event and returns the next state. The E-stop latch wins globally.
pub fn transition(state: State, event: Event) -> State {
    match (state, event) {
        (_, Event::KillSwitch) => State::EStop,
        (State::EStop, Event::ResetEStop) => State::Idle,
        (State::EStop, _) => State::EStop,
        (State::Boot, Event::SelfTestPassed) => State::SelfTest,
        (State::SelfTest, Event::SelfTestPassed) => State::Idle,
        (State::SelfTest, Event::SelfTestFailed) => State::Fault,
        (State::Idle, Event::ArmRequest) => State::Balance,
        (State::Balance, Event::Disarm) => State::Idle,
        (State::Damping, Event::Disarm) => State::Idle,
        (State::Balance, Event::TiltCutoff) => State::Damping,
        (State::Damping, Event::TiltRecovered) => State::Balance,
        (_, Event::WatchdogBite) => State::Fault,
        (_, Event::ChargerDetected) => State::Shutdown,
        (_, Event::ShutdownRequested) => State::Shutdown,
        (State::Fault, Event::FaultCleared) => State::Idle,
        (other, _) => other,
    }
}

/// Fault severity.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Severity {
    Info,
    Warn,
    Critical,
    Latched,
}

/// Stable fault identifiers shared by firmware and host tools.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FaultCode {
    ImuTimeout,
    MainboardLinkLost,
    TiltCutoff,
    WatchdogBite,
    BatteryCritical,
    RadioFailsafe,
    ChargerInterlock,
    CrcFailure,
}

impl FaultCode {
    /// Stable short label used by the console log and bench diagnostics.
    pub const fn label(self) -> &'static str {
        match self {
            Self::ImuTimeout => "imu_timeout",
            Self::MainboardLinkLost => "mainboard_link_lost",
            Self::TiltCutoff => "tilt_cutoff",
            Self::WatchdogBite => "watchdog_bite",
            Self::BatteryCritical => "battery_critical",
            Self::RadioFailsafe => "radio_failsafe",
            Self::ChargerInterlock => "charger_interlock",
            Self::CrcFailure => "crc_failure",
        }
    }

    /// Wire index carried in the DETAIL payload. The order is frozen by
    /// `docs/protocol.md`; never renumber an existing code.
    pub const fn index(self) -> u8 {
        match self {
            Self::ImuTimeout => 0,
            Self::MainboardLinkLost => 1,
            Self::TiltCutoff => 2,
            Self::WatchdogBite => 3,
            Self::BatteryCritical => 4,
            Self::RadioFailsafe => 5,
            Self::ChargerInterlock => 6,
            Self::CrcFailure => 7,
        }
    }

    /// Inverse of [`Self::index`]. `None` for a reserved wire value.
    pub const fn from_index(index: u8) -> Option<Self> {
        match index {
            0 => Some(Self::ImuTimeout),
            1 => Some(Self::MainboardLinkLost),
            2 => Some(Self::TiltCutoff),
            3 => Some(Self::WatchdogBite),
            4 => Some(Self::BatteryCritical),
            5 => Some(Self::RadioFailsafe),
            6 => Some(Self::ChargerInterlock),
            7 => Some(Self::CrcFailure),
            _ => None,
        }
    }
}

/// Severity assigned to each fault identifier.
pub const fn severity(code: FaultCode) -> Severity {
    match code {
        FaultCode::ImuTimeout | FaultCode::MainboardLinkLost | FaultCode::TiltCutoff => {
            Severity::Critical
        }
        FaultCode::WatchdogBite | FaultCode::ChargerInterlock => Severity::Latched,
        FaultCode::BatteryCritical | FaultCode::RadioFailsafe => Severity::Warn,
        FaultCode::CrcFailure => Severity::Info,
    }
}

/// A timestamped fault occurrence.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Fault {
    pub code: FaultCode,
    pub severity: Severity,
    pub timestamp_us: u32,
}

impl Fault {
    /// Creates a fault with the severity assigned to its code.
    pub fn new(code: FaultCode, timestamp_us: u32) -> Self {
        Self {
            code,
            severity: severity(code),
            timestamp_us,
        }
    }
}

/// Per-code fault counters. Frames are counted instead of repeatedly logged.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FaultCounters {
    pub imu_timeout: u32,
    pub mainboard_link_lost: u32,
    pub tilt_cutoff: u32,
    pub watchdog_bite: u32,
    pub battery_critical: u32,
    pub radio_failsafe: u32,
    pub charger_interlock: u32,
    pub crc_failure: u32,
}

impl FaultCounters {
    /// Const empty counters, usable from static firmware state.
    pub const EMPTY: Self = Self {
        imu_timeout: 0,
        mainboard_link_lost: 0,
        tilt_cutoff: 0,
        watchdog_bite: 0,
        battery_critical: 0,
        radio_failsafe: 0,
        charger_interlock: 0,
        crc_failure: 0,
    };
}

impl Default for FaultCounters {
    fn default() -> Self {
        Self::EMPTY
    }
}

impl FaultCounters {
    /// Increments the counter for a fault code.
    pub fn record(&mut self, code: FaultCode) {
        match code {
            FaultCode::ImuTimeout => self.imu_timeout += 1,
            FaultCode::MainboardLinkLost => self.mainboard_link_lost += 1,
            FaultCode::TiltCutoff => self.tilt_cutoff += 1,
            FaultCode::WatchdogBite => self.watchdog_bite += 1,
            FaultCode::BatteryCritical => self.battery_critical += 1,
            FaultCode::RadioFailsafe => self.radio_failsafe += 1,
            FaultCode::ChargerInterlock => self.charger_interlock += 1,
            FaultCode::CrcFailure => self.crc_failure += 1,
        }
    }

    /// Returns the count for a fault code.
    pub fn get(&self, code: FaultCode) -> u32 {
        match code {
            FaultCode::ImuTimeout => self.imu_timeout,
            FaultCode::MainboardLinkLost => self.mainboard_link_lost,
            FaultCode::TiltCutoff => self.tilt_cutoff,
            FaultCode::WatchdogBite => self.watchdog_bite,
            FaultCode::BatteryCritical => self.battery_critical,
            FaultCode::RadioFailsafe => self.radio_failsafe,
            FaultCode::ChargerInterlock => self.charger_interlock,
            FaultCode::CrcFailure => self.crc_failure,
        }
    }
}

/// Fixed-capacity fault ring with no allocation.
#[derive(Clone, Copy, Debug)]
pub struct FaultLog<const N: usize> {
    entries: [Option<Fault>; N],
    next: usize,
    last: Option<Fault>,
    pub counters: FaultCounters,
}

impl<const N: usize> Default for FaultLog<N> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const N: usize> FaultLog<N> {
    /// Creates an empty log. Const so firmware can place it in static state.
    pub const fn new() -> Self {
        Self {
            entries: [None; N],
            next: 0,
            last: None,
            counters: FaultCounters::EMPTY,
        }
    }

    /// Records a fault, overwriting the oldest entry on overflow.
    pub fn record(&mut self, fault: Fault) {
        self.counters.record(fault.code);
        self.entries[self.next] = Some(fault);
        self.next = (self.next + 1) % N;
        self.last = Some(fault);
    }

    /// Returns the most recent fault.
    pub const fn latest(&self) -> Option<Fault> {
        self.last
    }

    /// Returns a recorded fault by slot, where zero is the oldest retained slot.
    pub fn entry(&self, index: usize) -> Option<Fault> {
        if index < N {
            self.entries[(self.next + index) % N]
        } else {
            None
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn telemetry_tags_are_stable_and_unique() {
        let tags = [
            State::Boot.tag(),
            State::SelfTest.tag(),
            State::Idle.tag(),
            State::Balance.tag(),
            State::Damping.tag(),
            State::Fault.tag(),
            State::Shutdown.tag(),
            State::EStop.tag(),
        ];
        assert_eq!(tags, [0, 1, 2, 3, 4, 5, 6, 7]);
    }

    #[test]
    fn telemetry_tags_round_trip_and_unknown_tags_fail() {
        for state in [
            State::Boot,
            State::SelfTest,
            State::Idle,
            State::Balance,
            State::Damping,
            State::Fault,
            State::Shutdown,
            State::EStop,
        ] {
            assert_eq!(State::from_tag(state.tag()), Some(state));
        }
        assert_eq!(State::from_tag(8), None);
    }

    #[test]
    fn nominal_startup_sequence() {
        let mut state = State::Boot;
        state = transition(state, Event::SelfTestPassed);
        assert_eq!(state, State::SelfTest);
        state = transition(state, Event::SelfTestPassed);
        assert_eq!(state, State::Idle);
        state = transition(state, Event::ArmRequest);
        assert_eq!(state, State::Balance);
        state = transition(state, Event::TiltCutoff);
        assert_eq!(state, State::Damping);
        state = transition(state, Event::TiltRecovered);
        assert_eq!(state, State::Balance);
        state = transition(state, Event::Disarm);
        assert_eq!(state, State::Idle);
    }

    #[test]
    fn kill_switch_is_latched_and_overrides_every_event() {
        let mut state = State::Balance;
        state = transition(state, Event::KillSwitch);
        assert_eq!(state, State::EStop);
        for event in [
            Event::ArmRequest,
            Event::FaultCleared,
            Event::ShutdownRequested,
        ] {
            assert_eq!(transition(state, event), State::EStop);
        }
        assert_eq!(transition(state, Event::ResetEStop), State::Idle);
    }

    #[test]
    fn a_lost_authority_disarms_from_damping() {
        assert_eq!(transition(State::Damping, Event::Disarm), State::Idle);
    }

    #[test]
    fn watchdog_and_charger_override_balance() {
        assert_eq!(
            transition(State::Balance, Event::WatchdogBite),
            State::Fault
        );
        assert_eq!(
            transition(State::Balance, Event::ChargerDetected),
            State::Shutdown
        );
    }

    #[test]
    fn faults_are_counted_and_ring_does_not_grow() {
        let mut log = FaultLog::<2>::new();
        log.record(Fault::new(FaultCode::CrcFailure, 10));
        log.record(Fault::new(FaultCode::ImuTimeout, 20));
        log.record(Fault::new(FaultCode::CrcFailure, 30));
        assert_eq!(log.counters.get(FaultCode::CrcFailure), 2);
        assert_eq!(log.latest().map(|fault| fault.timestamp_us), Some(30));
        assert_eq!(log.entry(0).map(|fault| fault.timestamp_us), Some(20));
        assert_eq!(log.entry(1).map(|fault| fault.timestamp_us), Some(30));
        assert_eq!(log.entry(2), None);
    }

    #[test]
    fn severity_mapping_is_stable() {
        assert_eq!(severity(FaultCode::ImuTimeout), Severity::Critical);
        assert_eq!(severity(FaultCode::WatchdogBite), Severity::Latched);
        assert_eq!(severity(FaultCode::CrcFailure), Severity::Info);
    }
}
