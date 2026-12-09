//! The `main.c` control loop.
//!
//! Source of truth: the `while(1)` body in `xbot-fork/Src/main.c`, plus the
//! interactive helpers `poweroffPressCheck`, `poweroff`, `updateCurSpdLim`
//! and `adcCalibLim` from `Src/util.c`. The pure arithmetic lives in
//! `r_foc_core::control`; this module owns the statics and the hardware
//! calls, in the same order and with the same periods as the C code.
//!
//! The loop is gate-driven, not delayed: `main.c` spins on
//! `buzzerTimer - buzzerTimer_prev > 16 * DELAY_IN_MAIN_LOOP`, so the body runs
//! once every 80 buzzer ticks (5 ms) and the MCU idles between them.
#![allow(dead_code)]

use core::cell::RefCell;
use core::sync::atomic::{AtomicU32, AtomicU8, Ordering};

use cortex_m::interrupt::{free, Mutex};
use r_foc_core::comms::{self, TimeoutState};
use r_foc_core::config;
use r_foc_core::control::{
    self, accepted_calibration_type, board_temperature, calibrated_battery_voltage,
    dc_link_currents, limit_factor, CalibrationTracker, DriveFilter,
};
use r_foc_core::eeprom::ee_init;
use r_foc_core::feedback::{status, Feedback, FEEDBACK_LEN};
use r_foc_core::fixmath::filt_low_pass32;
use r_foc_core::input::{calc_avg_speed, check_input_type, input_limits, InputState};
use r_foc_core::persist::{self, PersistedConfig, PersistedInput};

use crate::adc;
use crate::board::Board;
use crate::buzzer;
use crate::flash::{self, FlashBackend};
use crate::foc;
use crate::time;
use crate::usart;

/// `FEEDBACK_TX_TIMEOUT_MS` from `main.c`.
const FEEDBACK_TX_TIMEOUT_MS: u32 = 10;

/// `input1`, `input2`, `inIdx`, `inIdx_prev`, `inputEnable`.
static INPUTS: Mutex<RefCell<InputState>> = Mutex::new(RefCell::new(InputState::new()));

/// `timeoutCntSerial_L`, `timeoutFlgSerial_L`, `ctrlModReq`.
static TIMEOUT: Mutex<RefCell<TimeoutState>> = Mutex::new(RefCell::new(TimeoutState::new()));

/// `Feedback.statusCode`, kept across frames.
static STATUS_CODE: AtomicU8 = AtomicU8::new(status::NO_ERROR_MCB);

/// `feedback_tx_tick`, the millisecond tick of the last feedback transmit.
static FEEDBACK_TX_TICK: AtomicU32 = AtomicU32::new(0);

/// The static wire buffer the DMA reads from. It must not move.
static FEEDBACK_BUF: Mutex<RefCell<[u8; FEEDBACK_LEN]>> =
    Mutex::new(RefCell::new([0; FEEDBACK_LEN]));

/// Loop variables that are `static`/locals in `main.c`.
struct LoopState {
    drive: DriveFilter,
    board_temp_fixdt: i32,
    main_loop_counter: u32,
    buzzer_timer_prev: u32,
    inactivity_counter: u32,
    /// `speedAvg` / `speedAvgAbs` captured by `calcAvgSpeed()` at the top of the
    /// loop iteration. The later checks reuse these values even when
    /// `poweroffPressCheck` blocked for seconds in between.
    speed_avg: i16,
    speed_avg_abs: i16,
    /// `inp_cal_valid`.
    inp_cal_valid: bool,
    /// `cur_spd_valid`: 0 none, 1 current, 2 speed, 3 both.
    cur_spd_valid: u8,
}

impl LoopState {
    fn new() -> Self {
        Self {
            drive: DriveFilter::new(),
            board_temp_fixdt: i32::from(adc::snapshot().temp) << 16,
            main_loop_counter: 0,
            buzzer_timer_prev: 0,
            inactivity_counter: 0,
            speed_avg: 0,
            speed_avg_abs: 0,
            inp_cal_valid: false,
            cur_spd_valid: 0,
        }
    }

    fn reset_validity(&mut self) {
        self.inp_cal_valid = false;
        self.cur_spd_valid = 0;
    }
}

/// `Input_Init` + `HAL_ADC_Start`: the EEPROM branch runs after the USART is
/// already up, exactly where `main.c` calls `Input_Init`.
pub fn init() {
    let mut flash = FlashBackend::new();
    flash::unlock();
    let _ = ee_init(&mut flash);

    let loaded = free(|cs| persist::load_into(&flash, &mut INPUTS.borrow(cs).borrow_mut()));
    match loaded {
        Some(motor_limits) => foc::set_motor_limits(motor_limits.i_max, motor_limits.n_max),
        None => free(|cs| INPUTS.borrow(cs).borrow_mut().detect_types()),
    }

    flash::lock();
}

/// `while(1)` from `main.c`, entered after the startup melody and the
/// button-release wait.
pub fn run(board: &mut Board) -> ! {
    let mut state = LoopState::new();

    loop {
        if buzzer::timer().wrapping_sub(state.buzzer_timer_prev) > 16 * config::DELAY_IN_MAIN_LOOP {
            step(board, &mut state);
        }
    }
}

fn step(board: &mut Board, state: &mut LoopState) {
    read_command_step();
    let (left, right) = outputs();
    (state.speed_avg, state.speed_avg_abs) = calc_avg_speed(left.n_mot, right.n_mot);
    let speed_avg_abs = state.speed_avg_abs;

    let inputs = inputs_snapshot();
    let idx = usize::from(inputs.in_idx);
    let (cmd1, cmd2) = (inputs.input1[idx].cmd, inputs.input2[idx].cmd);

    buzzer::beep_service();

    // ####### MOTOR ENABLING: only with the inputs near centre #######
    if control::motor_enable_allowed(
        foc::enable(),
        left.z_err_code,
        right.z_err_code,
        cmd1,
        cmd2,
        inputs.enable,
    ) {
        buzzer::beep_pair();
        state.drive.reset();
        foc::set_enable(true);
    }

    if !inputs.enable {
        foc::set_enable(false);
    }

    // ####### LOW-PASS FILTER #######
    let (steer, speed) = state.drive.update(cmd1, cmd2, config::RATE, config::FILTER);

    // TANK_STEERING: no mixer.
    let (cmd_l, cmd_r) = (steer, speed);

    // `pwml = cmdL; pwmr = -cmdR;` (no inverted directions in this build). The
    // negation happens in `int`, exactly like the C assignment; the ISR then
    // truncates it to `int16_t` for `r_inpTgt`.
    foc::set_pwm(i32::from(cmd_l), i32::from(cmd_r).wrapping_neg());

    // ####### CALC BOARD TEMPERATURE #######
    let buffer = adc::snapshot();
    filt_low_pass32(
        i32::from(buffer.temp),
        config::TEMP_FILT_COEF,
        &mut state.board_temp_fixdt,
    );
    let board_temp_adc_filt = (state.board_temp_fixdt >> 16) as i16;
    let board_temp_deg_c = board_temperature(board_temp_adc_filt);

    // ####### CALC CALIBRATED BATTERY VOLTAGE #######
    let bat_voltage = foc::battery_voltage();
    let bat_voltage_calib = calibrated_battery_voltage(bat_voltage);

    // ####### CALC DC LINK CURRENT #######
    let left_dc_curr = foc::left_dc_link_current().unwrap_or(0);
    let right_dc_curr = foc::right_dc_link_current().unwrap_or(0);
    let (left_dc_curr, right_dc_curr, _) = dc_link_currents(left_dc_curr, right_dc_curr);

    // ####### FEEDBACK SERIAL OUT (every 2 loop ticks = 10 ms) #######
    if state.main_loop_counter.is_multiple_of(2) {
        let (odom_l, odom_r) = foc::odometry().unwrap_or((0, 0));
        let frame = Feedback {
            start: config::SERIAL_START_FRAME,
            cmd1,
            cmd2,
            speed_r_meas: right.n_mot,
            speed_l_meas: left.n_mot,
            pos_r: odom_r,
            pos_l: odom_l,
            current_r: left_dc_curr,
            current_l: right_dc_curr,
            bat_voltage: bat_voltage_calib,
            board_temp: board_temp_deg_c,
            status_code: STATUS_CODE.load(Ordering::Relaxed),
            is_charging: u8::from(board.charging()),
            checksum: 0,
        };
        send_feedback(frame);
    }

    // ####### POWEROFF BY POWER-BUTTON #######
    poweroff_press_check(board, state);

    // ####### BEEP AND EMERGENCY POWEROFF #######
    if config::TEMP_POWEROFF_ENABLE
        && i32::from(board_temp_deg_c) >= config::TEMP_POWEROFF
        && speed_avg_abs < 20
    {
        STATUS_CODE.store(status::ERROR_MCB_TEMP, Ordering::Relaxed);
        poweroff(board, state);
    } else if config::BAT_DEAD_ENABLE
        && i32::from(bat_voltage) < config::BAT_DEAD
        && speed_avg_abs < 20
    {
        STATUS_CODE.store(status::ERROR_MCB_BATTERY, Ordering::Relaxed);
        poweroff(board, state);
    } else if left.z_err_code != 0 || right.z_err_code != 0 {
        foc::set_enable(false);
        STATUS_CODE.store(
            if left.z_err_code != 0 {
                status::ERROR_MCB_HALL_L
            } else {
                status::ERROR_MCB_HALL_R
            },
            Ordering::Relaxed,
        );
        buzzer::beep_count(1, 24, 1);
    } else if timeout_snapshot().flag_adc {
        buzzer::beep_count(2, 24, 1);
    } else if timeout_snapshot().flag {
        buzzer::beep_count(3, 24, 1);
    } else if timeout_snapshot().flag_gen {
        buzzer::beep_count(4, 24, 1);
    } else if config::TEMP_WARNING_ENABLE && i32::from(board_temp_deg_c) >= config::TEMP_WARNING {
        buzzer::beep_count(5, 24, 1);
    } else if config::BAT_LVL1_ENABLE && i32::from(bat_voltage) < config::BAT_LVL1 {
        buzzer::beep_count(0, 10, 6);
    } else if config::BAT_LVL2_ENABLE && i32::from(bat_voltage) < config::BAT_LVL2 {
        buzzer::beep_count(0, 10, 30);
    } else if config::BEEPS_BACKWARD && ((cmd_r < -50 || cmd_l < -50) && state.speed_avg < 0) {
        buzzer::beep_count(0, 5, 1);
    } else {
        buzzer::beep_count(0, 0, 0);
        STATUS_CODE.store(status::NO_ERROR_MCB, Ordering::Relaxed);
    }

    state.inactivity_counter = state.inactivity_counter.wrapping_add(1);
    if control::abs_c(cmd_l) > 50 || control::abs_c(cmd_r) > 50 {
        state.inactivity_counter = 0;
    }

    // A live serial link owns the robot in every CONTROL_SERIAL_* build.
    if !timeout_snapshot().flag {
        state.inactivity_counter = 0;
    }

    if state.inactivity_counter > control::inactivity_limit() {
        STATUS_CODE.store(status::ERROR_MCB_INACTIVITY, Ordering::Relaxed);
        poweroff(board, state);
    }

    // Update states.
    free(|cs| {
        let mut inputs = INPUTS.borrow(cs).borrow_mut();
        inputs.in_idx_prev = inputs.in_idx;
    });
    state.buzzer_timer_prev = buzzer::timer();
    state.main_loop_counter = state.main_loop_counter.wrapping_add(1);
}

fn outputs() -> (r_foc_core::foc::model::ExtY, r_foc_core::foc::model::ExtY) {
    (
        foc::left_outputs().unwrap_or_default(),
        foc::right_outputs().unwrap_or_default(),
    )
}

fn inputs_snapshot() -> InputState {
    free(|cs| *INPUTS.borrow(cs).borrow())
}

fn timeout_snapshot() -> TimeoutState {
    free(|cs| *TIMEOUT.borrow(cs).borrow())
}

/// Consume the valid-frame reset that the C USART interrupt applies.
fn consume_valid_frame() {
    if usart::take_valid_frame() {
        free(|cs| TIMEOUT.borrow(cs).borrow_mut().on_valid_frame());
    }
}

/// `readCommand`.
fn read_command_step() {
    consume_valid_frame();
    let command = usart::command();
    let limits = input_limits(foc::field_weak_enabled(), config::FIELD_WEAK_HI);
    let (beep, ctrl_mod_req) = free(|cs| {
        let beep = comms::read_command(
            &command,
            &mut INPUTS.borrow(cs).borrow_mut(),
            &mut TIMEOUT.borrow(cs).borrow_mut(),
            limits,
        );
        (beep, TIMEOUT.borrow(cs).borrow().ctrl_mod_req)
    });
    // `handleTimeout` writes the global `ctrlModReq`, which the FOC ISR copies
    // into `rtU_*.z_ctrlModReq` on the next 16 kHz tick.
    foc::set_control_mode_request(ctrl_mod_req);
    if let Some(freq) = beep {
        buzzer::beep_short(freq);
    }
}

/// `readInputRaw` for the calibration loops.
fn read_input_raw_step() {
    consume_valid_frame();
    let command = usart::command();
    free(|cs| {
        comms::read_input_raw(&command, &mut INPUTS.borrow(cs).borrow_mut());
    });
}

fn current_raws() -> (i16, i16) {
    let inputs = inputs_snapshot();
    let idx = usize::from(inputs.in_idx);
    (inputs.input1[idx].raw, inputs.input2[idx].raw)
}

/// `HAL_UART_Transmit_DMA` of the packed feedback frame, with the C transmit
/// timeout recovery.
fn send_feedback(frame: Feedback) {
    if usart::tx_ready() {
        let frame = frame.with_checksum();
        if usart::send(feedback_bytes(&frame)) {
            FEEDBACK_TX_TICK.store(time::now_ms(), Ordering::Relaxed);
        }
    } else if time::now_ms().wrapping_sub(FEEDBACK_TX_TICK.load(Ordering::Relaxed))
        > FEEDBACK_TX_TIMEOUT_MS
    {
        usart::abort_tx();
        FEEDBACK_TX_TICK.store(time::now_ms(), Ordering::Relaxed);
    }
}

/// The DMA source buffer. `feedback_bytes` hands out a `'static` slice into
/// `FEEDBACK_BUF`; that is sound because the buffer has static storage and
/// `usart::send` refuses to start a second transfer while one is in flight.
#[allow(unsafe_code)]
fn feedback_bytes(frame: &Feedback) -> &'static [u8] {
    free(|cs| {
        let mut buffer = FEEDBACK_BUF.borrow(cs).borrow_mut();
        *buffer = frame.encode();
        unsafe { core::slice::from_raw_parts(buffer.as_ptr(), FEEDBACK_LEN) }
    })
}

/// `poweroffPressCheck`.
fn poweroff_press_check(board: &mut Board, state: &mut LoopState) {
    if !board.button_pressed() {
        return;
    }

    let mut cnt_press: u16 = 0;
    while board.button_pressed() {
        time::delay_ms(10);
        if cnt_press == 5 * 100 {
            buzzer::beep_short(5);
        }
        cnt_press = cnt_press.wrapping_add(1);
    }

    if cnt_press > 8 {
        foc::set_enable(false);
    }

    if cnt_press >= 5 * 100 {
        // Double press: adjust the max current and max speed.
        time::delay_ms(1000);
        if board.button_pressed() {
            while board.button_pressed() {
                time::delay_ms(10);
            }
            buzzer::beep_long(8);
            update_cur_spd_lim(board, state);
            buzzer::beep_short(5);
        } else {
            // Long press: calibrate the ADC limits.
            buzzer::beep_long(16);
            adc_calib_lim(board, state);
            buzzer::beep_short(5);
        }
    } else if cnt_press > 8 {
        // Short press: power off (80 ms debounce).
        poweroff(board, state);
    }
}

/// `poweroff`.
fn poweroff(board: &mut Board, state: &mut LoopState) -> ! {
    foc::set_enable(false);
    buzzer::poweroff_melody();
    save_config(state);
    board.power_latch_off();
    loop {
        cortex_m::asm::wfi();
    }
}

/// `saveConfig`, including the `inp_cal_valid || cur_spd_valid` guard.
fn save_config(state: &mut LoopState) {
    if !state.inp_cal_valid && state.cur_spd_valid == 0 {
        return;
    }

    let (i_max, n_max) = foc::motor_limits().unwrap_or((config::I_MOT_MAX, config::N_MOT_MAX));
    let stored = free(|cs| {
        let inputs = INPUTS.borrow(cs).borrow();
        PersistedConfig {
            i_max,
            n_max,
            input1: core::array::from_fn(|i| PersistedInput::from_input(&inputs.input1[i])),
            input2: core::array::from_fn(|i| PersistedInput::from_input(&inputs.input2[i])),
        }
    });

    let mut flash = FlashBackend::new();
    flash::unlock();
    let _ = persist::save(&mut flash, &stored);
    flash::lock();
    state.reset_validity();
}

/// `updateCurSpdLim`.
fn update_cur_spd_lim(board: &mut Board, state: &mut LoopState) {
    let (left, right) = outputs();
    let (_, speed_avg_abs) = calc_avg_speed(left.n_mot, right.n_mot);
    if speed_avg_abs > 5 {
        return;
    }

    state.cur_spd_valid = 0;

    let (raw1, raw2) = current_raws();
    let mut input1_fixdt = i32::from(raw1) << 16;
    let mut input2_fixdt = i32::from(raw2) << 16;

    let mut timeout: u16 = 0;
    while !board.button_pressed() && timeout < 2000 {
        read_input_raw_step();
        let (raw1, raw2) = current_raws();
        filt_low_pass32(i32::from(raw1), config::FILTER, &mut input1_fixdt);
        filt_low_pass32(i32::from(raw2), config::FILTER, &mut input2_fixdt);
        time::delay_ms(5);
        timeout = timeout.wrapping_add(1);
    }

    let inputs = inputs_snapshot();
    let idx = usize::from(inputs.in_idx);
    let input1 = inputs.input1[idx];
    let input2 = inputs.input2[idx];

    let cur_factor = limit_factor(input1_fixdt, input1.min, input1.max, 6553);
    let spd_factor = limit_factor(input2_fixdt, input2.min, input2.max, 3276);

    let (mut i_max, mut n_max) =
        foc::motor_limits().unwrap_or((config::I_MOT_MAX, config::N_MOT_MAX));
    if input1.typ != 0 {
        i_max = control::current_limit(cur_factor);
        state.cur_spd_valid = 1;
    }
    if input2.typ != 0 {
        n_max = control::speed_limit(spd_factor);
        state.cur_spd_valid += 2;
    }
    foc::set_motor_limits(i_max, n_max);
}

/// `adcCalibLim`.
fn adc_calib_lim(board: &mut Board, state: &mut LoopState) {
    let (left, right) = outputs();
    let (_, speed_avg_abs) = calc_avg_speed(left.n_mot, right.n_mot);
    if speed_avg_abs > 5 {
        return;
    }

    read_input_raw_step();
    let (raw1, raw2) = current_raws();
    let mut input1_fixdt = i32::from(raw1) << 16;
    let mut input2_fixdt = i32::from(raw2) << 16;
    let mut input1_tracker = CalibrationTracker::new();
    let mut input2_tracker = CalibrationTracker::new();

    let mut timeout: u16 = 0;
    while !board.button_pressed() && timeout < 4000 {
        read_input_raw_step();
        let (raw1, raw2) = current_raws();
        filt_low_pass32(i32::from(raw1), config::FILTER, &mut input1_fixdt);
        filt_low_pass32(i32::from(raw2), config::FILTER, &mut input2_fixdt);
        input1_tracker.track((input1_fixdt >> 16) as i16);
        input2_tracker.track((input2_fixdt >> 16) as i16);
        time::delay_ms(5);
        timeout = timeout.wrapping_add(1);
    }

    let inputs = inputs_snapshot();
    let idx = usize::from(inputs.in_idx);
    let input1_def = inputs.input1[idx].typ_def;
    let input2_def = inputs.input2[idx].typ_def;

    let input1_typ = accepted_calibration_type(
        check_input_type(input1_tracker.min, input1_tracker.mid, input1_tracker.max),
        input1_def,
    );
    let input2_typ = accepted_calibration_type(
        check_input_type(input2_tracker.min, input2_tracker.mid, input2_tracker.max),
        input2_def,
    );

    if input1_typ != 0 || input2_typ != 0 {
        free(|cs| {
            let mut inputs = INPUTS.borrow(cs).borrow_mut();
            let idx = usize::from(inputs.in_idx);
            inputs.input1[idx].typ = input1_typ;
            inputs.input1[idx].min = input1_tracker.min;
            inputs.input1[idx].mid = input1_tracker.mid;
            inputs.input1[idx].max = input1_tracker.max;

            inputs.input2[idx].typ = input2_typ;
            inputs.input2[idx].min = input2_tracker.min;
            inputs.input2[idx].mid = input2_tracker.mid;
            inputs.input2[idx].max = input2_tracker.max;
        });
        state.inp_cal_valid = true;
    }
}
