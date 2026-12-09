//! USART control protocol and input timeout handling.
//!
//! Source of truth: the `CONTROL_SERIAL_USART2` path in
//! `xbot-fork/Src/util.c` (`SerialCommand`, `usart_process_command`,
//! `usart2_rx_check`, `readInputRaw`, `handleTimeout`) for the active
//! `VARIANT_USART` build.
//!
//! The frame is the packed 9-byte C struct:
//!
//! | Offset | Type | Field |
//! |---|---|---|
//! | 0 | `u16` | `start` = `SERIAL_START_FRAME` |
//! | 2 | `i16` | `steer` |
//! | 4 | `i16` | `speed` |
//! | 6 | `u8` | `enable` |
//! | 7 | `u16` | `checksum` |
//!
//! All multi-byte fields are little-endian, as the C code stores them on the
//! Cortex-M3.

use crate::config;
use crate::input::{calc_input_cmd, InputLimits, InputState};

/// `sizeof(SerialCommand)`: packed, no padding.
pub const COMMAND_LEN: usize = 9;

/// `SerialCommand` from `util.h`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SerialCommand {
    pub start: u16,
    pub steer: i16,
    pub speed: i16,
    pub enable: u8,
    pub checksum: u16,
}

impl SerialCommand {
    /// `commandL` is a zero-initialised `static` in `util.c`, so the control
    /// loop reads this record before the first valid frame arrives.
    pub const ZERO: Self = Self {
        start: 0,
        steer: 0,
        speed: 0,
        enable: 0,
        checksum: 0,
    };

    /// Build a frame with the correct start word and checksum.
    pub fn new(steer: i16, speed: i16, enable: u8) -> Self {
        Self {
            start: config::SERIAL_START_FRAME,
            steer,
            speed,
            enable,
            checksum: command_checksum(config::SERIAL_START_FRAME, steer, speed, enable),
        }
    }

    /// `(uint16_t)(start ^ steer ^ speed ^ enable)` from `usart_process_command`.
    pub fn computed_checksum(&self) -> u16 {
        command_checksum(self.start, self.steer, self.speed, self.enable)
    }

    /// Decode one packed frame. Returns `None` for a wrong start word or
    /// checksum, exactly like the C function that leaves `command_out`
    /// untouched in that case.
    pub fn decode(bytes: &[u8; COMMAND_LEN]) -> Option<Self> {
        let command = Self {
            start: u16::from_le_bytes([bytes[0], bytes[1]]),
            steer: i16::from_le_bytes([bytes[2], bytes[3]]),
            speed: i16::from_le_bytes([bytes[4], bytes[5]]),
            enable: bytes[6],
            checksum: u16::from_le_bytes([bytes[7], bytes[8]]),
        };

        if command.start == config::SERIAL_START_FRAME
            && command.checksum == command.computed_checksum()
        {
            Some(command)
        } else {
            None
        }
    }

    /// Packed little-endian encoding, matching the C memory layout.
    pub fn encode(&self) -> [u8; COMMAND_LEN] {
        let mut bytes = [0u8; COMMAND_LEN];
        bytes[0..2].copy_from_slice(&self.start.to_le_bytes());
        bytes[2..4].copy_from_slice(&self.steer.to_le_bytes());
        bytes[4..6].copy_from_slice(&self.speed.to_le_bytes());
        bytes[6] = self.enable;
        bytes[7..9].copy_from_slice(&self.checksum.to_le_bytes());
        bytes
    }
}

/// `usart_process_command` checksum for the non-iBUS protocol.
pub fn command_checksum(start: u16, steer: i16, speed: i16, enable: u8) -> u16 {
    start ^ (steer as u16) ^ (speed as u16) ^ u16::from(enable)
}

/// `UART_BRR_SAMPLING16` from `stm32f1xx_hal_uart.h`.
///
/// The HAL computes the divider as `PCLK * 25 / (4 * baud)` hundredths, then
/// splits it into the mantissa and the fraction rounded to the nearest
/// sixteenth. The `& 0xF0`/`& 0x0F` split in the C macro only carries a
/// fraction of 16 into the mantissa, which the plain addition does as well.
pub fn uart_brr(pclk_hz: u32, baud: u32) -> u16 {
    let div = pclk_hz * 25 / (4 * baud);
    let mantissa = div / 100;
    let fraction = ((div - mantissa * 100) * 16 + 50) / 100;
    ((mantissa << 4) + fraction) as u16
}

/// DMA position tracking from `usart2_rx_check`.
///
/// The C code keeps a single `old_pos` and hands the bytes between `old_pos`
/// and the current DMA position to `usart_process_command` only when exactly
/// one frame is present. The wrap branch concatenates the tail and the head of
/// the circular buffer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RxRing {
    old_pos: usize,
    restart_requested: bool,
}

impl RxRing {
    pub const fn new() -> Self {
        Self {
            old_pos: 0,
            restart_requested: false,
        }
    }

    /// `usart2_rx_restart_request = 1`: the next check re-synchronises
    /// `old_pos` with the DMA position without emitting a frame.
    pub fn request_restart(&mut self) {
        self.restart_requested = true;
    }

    pub fn old_pos(&self) -> usize {
        self.old_pos
    }

    /// Feed the current DMA position and return one frame if it is complete.
    ///
    /// `pos` is `buffer.len() - dma_counter`, so it is in `0..=buffer.len()`.
    pub fn frame(&mut self, buffer: &[u8], pos: usize) -> Option<[u8; COMMAND_LEN]> {
        let len = buffer.len();
        debug_assert!(pos <= len);
        let pos = pos.min(len);

        if self.restart_requested {
            self.restart_requested = false;
            self.old_pos = pos;
        }

        let mut frame = None;
        if pos != self.old_pos {
            if pos > self.old_pos && pos - self.old_pos == COMMAND_LEN {
                frame = Some(copy_exact(buffer, self.old_pos));
            } else if len - self.old_pos + pos == COMMAND_LEN {
                let mut bytes = [0u8; COMMAND_LEN];
                let head = len - self.old_pos;
                bytes[..head].copy_from_slice(&buffer[self.old_pos..]);
                if pos > 0 {
                    bytes[head..head + pos].copy_from_slice(&buffer[..pos]);
                }
                frame = Some(bytes);
            }
        }

        self.old_pos = pos;
        // The C code wraps the stored position when the DMA counter reaches 0.
        if self.old_pos == len {
            self.old_pos = 0;
        }

        frame
    }
}

impl Default for RxRing {
    fn default() -> Self {
        Self::new()
    }
}

fn copy_exact<const N: usize>(buffer: &[u8], start: usize) -> [u8; N] {
    let mut bytes = [0u8; N];
    bytes.copy_from_slice(&buffer[start..start + N]);
    bytes
}

/// `timeoutCntSerial_L`, `timeoutFlgSerial_L`, `ctrlModReq` and the flags that
/// are permanently zero in this build (`timeoutFlgADC`, `timeoutFlgGen`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TimeoutState {
    pub count: u16,
    pub flag: bool,
    pub flag_adc: bool,
    pub flag_gen: bool,
    pub ctrl_mod_req: u8,
    pub ctrl_mod_req_raw: u8,
}

impl TimeoutState {
    /// `timeoutCntSerial_L` starts at `SERIAL_TIMEOUT`, so the board is in the
    /// safe state until the first valid frame arrives.
    pub const fn new() -> Self {
        Self {
            count: config::SERIAL_TIMEOUT,
            flag: false,
            flag_adc: false,
            flag_gen: false,
            ctrl_mod_req: config::CTRL_MOD_REQ,
            ctrl_mod_req_raw: config::CTRL_MOD_REQ,
        }
    }

    /// `usart_process_command` clears the timeout on a valid frame.
    pub fn on_valid_frame(&mut self) {
        self.flag = false;
        self.count = 0;
    }

    /// `handleTimeout` for this build.
    ///
    /// Returns the blocking beep frequency the caller must play when the input
    /// index changed (8 on the rising edge, 18 on the falling edge), or `None`.
    /// When the timeout is active the input commands are zeroed in place, as
    /// the C function does.
    pub fn handle(&mut self, inputs: &mut InputState) -> Option<u8> {
        // `if (timeoutCntSerial_L++ >= SERIAL_TIMEOUT)`: compare the old value,
        // then increment; on timeout the counter is pinned to the limit.
        let old = self.count;
        if old >= config::SERIAL_TIMEOUT {
            self.flag = true;
            self.count = config::SERIAL_TIMEOUT;
        } else {
            self.count = old + 1;
        }

        if self.flag_adc || self.flag || self.flag_gen {
            self.ctrl_mod_req = config::OPEN_MODE;
            let idx = usize::from(inputs.in_idx);
            if let Some(input) = inputs.input1.get_mut(idx) {
                input.cmd = 0;
            }
            if let Some(input) = inputs.input2.get_mut(idx) {
                input.cmd = 0;
            }
        } else {
            self.ctrl_mod_req = self.ctrl_mod_req_raw;
        }

        if inputs.in_idx != 0 && inputs.in_idx_prev == 0 {
            Some(8)
        } else if inputs.in_idx == 0 && inputs.in_idx_prev != 0 {
            Some(18)
        } else {
            None
        }
    }
}

impl Default for TimeoutState {
    fn default() -> Self {
        Self::new()
    }
}

/// `readInputRaw` for `CONTROL_SERIAL_USART2` (non-iBUS).
///
/// The accepted command, not the raw DMA frame, feeds the inputs. `inIdx` is 0
/// in this build; the slice guard keeps a corrupted index from panicking.
pub fn read_input_raw(command: &SerialCommand, inputs: &mut InputState) {
    let idx = usize::from(inputs.in_idx);
    if let Some(input) = inputs.input1.get_mut(idx) {
        input.raw = command.steer;
    }
    if let Some(input) = inputs.input2.get_mut(idx) {
        input.raw = command.speed;
    }
    inputs.enable = command.enable != 0;
}

/// `readCommand` from `util.c`: raw input, command mapping, timeout handling.
///
/// Returns the beep frequency from [`TimeoutState::handle`], if any.
pub fn read_command(
    command: &SerialCommand,
    inputs: &mut InputState,
    timeout: &mut TimeoutState,
    limits: InputLimits,
) -> Option<u8> {
    read_input_raw(command, inputs);

    let idx = usize::from(inputs.in_idx);
    if let Some(input) = inputs.input1.get_mut(idx) {
        calc_input_cmd(input, limits.min, limits.max);
    }
    if let Some(input) = inputs.input2.get_mut(idx) {
        calc_input_cmd(input, limits.min, limits.max);
    }

    timeout.handle(inputs)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn checksum_matches_the_c_xor() {
        // 0xABCD ^ 0x0064 ^ 0xFF38 ^ 0x0001 = 0x5490
        assert_eq!(command_checksum(0xABCD, 100, -200, 1), 0x5490);
        assert_eq!(command_checksum(0xABCD, 0, 0, 0), 0xABCD);
    }

    #[test]
    fn zero_command_matches_the_static_initialiser() {
        assert_eq!(SerialCommand::ZERO.encode(), [0u8; COMMAND_LEN]);
    }

    #[test]
    fn brr_matches_the_hal_macro() {
        // Values printed by the HAL macro compiled with `cc -O0 -fwrapv`.
        assert_eq!(uart_brr(32_000_000, 230_400), 139);
        assert_eq!(uart_brr(32_000_000, 115_200), 278);
        assert_eq!(uart_brr(32_000_000, 921_600), 35);
        assert_eq!(uart_brr(64_000_000, 115_200), 556);
        assert_eq!(uart_brr(64_000_000, 230_400), 278);
        assert_eq!(uart_brr(8_000_000, 9_600), 833);
        assert_eq!(uart_brr(36_000_000, 1_000_000), 36);
        assert_eq!(uart_brr(32_000_000, 420_000), 76);
    }

    #[test]
    fn active_link_uses_the_hal_brr() {
        // USART2 hangs off APB1 (32 MHz) at 230400 baud.
        assert_eq!(uart_brr(crate::clock::PCLK1_HZ, config::USART2_BAUD), 139);
    }

    #[test]
    fn frame_round_trips() {
        let command = SerialCommand::new(1234, -567, 1);
        let bytes = command.encode();
        assert_eq!(bytes.len(), COMMAND_LEN);
        assert_eq!(SerialCommand::decode(&bytes), Some(command));
    }

    #[test]
    fn wrong_start_or_checksum_is_rejected() {
        let command = SerialCommand::new(100, 200, 1);

        let mut bytes = command.encode();
        bytes[0] ^= 0xFF;
        assert_eq!(SerialCommand::decode(&bytes), None);

        let mut bytes = command.encode();
        bytes[7] ^= 0xFF;
        assert_eq!(SerialCommand::decode(&bytes), None);
    }

    #[test]
    fn negative_fields_use_twos_complement_little_endian() {
        let bytes = SerialCommand::new(-2, -3, 0).encode();
        assert_eq!(&bytes[2..4], &[0xFE, 0xFF]);
        assert_eq!(&bytes[4..6], &[0xFD, 0xFF]);
    }

    #[test]
    fn ring_extracts_a_linear_frame() {
        let mut buffer = [0u8; 64];
        let command = SerialCommand::new(10, 20, 1);
        buffer[10..19].copy_from_slice(&command.encode());

        let mut ring = RxRing::new();
        assert_eq!(ring.frame(&buffer, 10), None);
        assert_eq!(ring.frame(&buffer, 19), Some(command.encode()));
        // No new data at the same position.
        assert_eq!(ring.frame(&buffer, 19), None);
    }

    #[test]
    fn ring_extracts_a_wrapped_frame() {
        let mut buffer = [0u8; 64];
        let command = SerialCommand::new(-30, 40, 1);
        let bytes = command.encode();
        // 6 bytes at the end of the buffer, 3 at the start.
        buffer[58..64].copy_from_slice(&bytes[..6]);
        buffer[0..3].copy_from_slice(&bytes[6..]);

        let mut ring = RxRing::new();
        assert_eq!(ring.frame(&buffer, 58), None);
        assert_eq!(ring.frame(&buffer, 3), Some(bytes));
    }

    #[test]
    fn ring_ignores_partial_and_oversized_deltas() {
        let buffer = [0u8; 64];
        let mut ring = RxRing::new();
        assert_eq!(ring.frame(&buffer, 0), None);
        assert_eq!(ring.frame(&buffer, 4), None);
        assert_eq!(ring.frame(&buffer, 20), None);
    }

    #[test]
    fn ring_resets_on_restart_request() {
        let mut buffer = [0u8; 64];
        let command = SerialCommand::new(1, 2, 1);
        buffer[10..19].copy_from_slice(&command.encode());

        let mut ring = RxRing::new();
        ring.request_restart();
        // The restart adopts the current position, so this frame is skipped.
        assert_eq!(ring.frame(&buffer, 19), None);
        assert_eq!(ring.old_pos(), 19);
    }

    #[test]
    fn timeout_starts_in_the_safe_state() {
        let mut inputs = InputState::new();
        let mut timeout = TimeoutState::new();
        assert_eq!(timeout.count, config::SERIAL_TIMEOUT);

        // The first call saturates immediately: the C counter starts at 20.
        assert_eq!(timeout.handle(&mut inputs), None);
        assert!(timeout.flag);
        assert_eq!(timeout.ctrl_mod_req, config::OPEN_MODE);
    }

    #[test]
    fn valid_frame_clears_the_timeout() {
        let mut timeout = TimeoutState::new();
        timeout.flag = true;
        timeout.count = config::SERIAL_TIMEOUT;

        timeout.on_valid_frame();
        assert!(!timeout.flag);
        assert_eq!(timeout.count, 0);

        let mut inputs = InputState::new();
        for _ in 0..config::SERIAL_TIMEOUT {
            timeout.handle(&mut inputs);
        }
        // 20 calls after the reset leave the flag clear (counter reaches 20).
        assert!(!timeout.flag);
        // The next call detects the timeout.
        timeout.handle(&mut inputs);
        assert!(timeout.flag);
    }

    #[test]
    fn timeout_zeroes_the_active_commands() {
        let mut inputs = InputState::new();
        inputs.input1[0].cmd = 500;
        inputs.input2[0].cmd = -500;

        let mut timeout = TimeoutState::new();
        timeout.handle(&mut inputs);

        assert_eq!(inputs.input1[0].cmd, 0);
        assert_eq!(inputs.input2[0].cmd, 0);
    }

    #[test]
    fn timeout_reports_input_index_edges() {
        let mut inputs = InputState::new();
        let mut timeout = TimeoutState::new();

        inputs.in_idx = 1;
        inputs.in_idx_prev = 0;
        assert_eq!(timeout.handle(&mut inputs), Some(8));

        inputs.in_idx = 0;
        inputs.in_idx_prev = 1;
        assert_eq!(timeout.handle(&mut inputs), Some(18));

        inputs.in_idx = 0;
        inputs.in_idx_prev = 0;
        assert_eq!(timeout.handle(&mut inputs), None);
    }

    #[test]
    fn read_command_maps_and_checks_timeout() {
        use crate::input::input_limits;

        let mut inputs = InputState::new();
        inputs.detect_types();
        let mut timeout = TimeoutState::new();
        timeout.on_valid_frame();

        let command = SerialCommand::new(500, -500, 1);
        let beep = read_command(&command, &mut inputs, &mut timeout, input_limits(false, 0));

        assert_eq!(beep, None);
        assert_eq!(inputs.input1[0].cmd, 500);
        assert_eq!(inputs.input2[0].cmd, -500);
        assert!(inputs.enable);
        assert!(!timeout.flag);
        assert_eq!(timeout.ctrl_mod_req, config::CTRL_MOD_REQ);
    }

    #[test]
    fn read_command_zeroes_on_timeout() {
        use crate::input::input_limits;

        let mut inputs = InputState::new();
        inputs.detect_types();
        // The counter starts at SERIAL_TIMEOUT, so the first call times out.
        let mut timeout = TimeoutState::new();

        let command = SerialCommand::new(500, -500, 1);
        read_command(&command, &mut inputs, &mut timeout, input_limits(false, 0));

        assert!(timeout.flag);
        assert_eq!(timeout.ctrl_mod_req, config::OPEN_MODE);
        assert_eq!(inputs.input1[0].cmd, 0);
        assert_eq!(inputs.input2[0].cmd, 0);
    }

    #[test]
    fn read_input_raw_matches_the_c_assignment() {
        let mut inputs = InputState::new();
        let command = SerialCommand::new(321, -654, 1);

        read_input_raw(&command, &mut inputs);

        assert_eq!(inputs.input1[0].raw, 321);
        assert_eq!(inputs.input2[0].raw, -654);
        assert!(inputs.enable);

        let command = SerialCommand::new(0, 0, 0);
        read_input_raw(&command, &mut inputs);
        assert!(!inputs.enable);
    }
}
