//! Receiver for the 9-byte USART2 command link.
//!
//! The Pico emits one command frame every 10 ms while armed. USART2 receives
//! into a 64-byte circular DMA buffer and signals idle after each burst; the
//! receiver samples the write position once per burst. This module owns the
//! decision logic for that sample, the main-loop timeout and the line-error
//! restart, and nothing else: no registers, no interrupts, no allocator.
//!
//! The contract is `docs/specs/foc/comms.md`; the byte layout is owned by
//! `docs/protocol.md`.

use core::fmt;

/// Start word of every command frame, compared after little-endian decoding.
pub const START_WORD: u16 = 0xABCD;

/// Length of one command frame on the wire, in bytes.
pub const FRAME_LEN: usize = 9;

/// Length of the circular USART2 receive buffer, in bytes.
pub const DMA_BUFFER_LEN: usize = 64;

/// Counter value at which the link times out, in 5 ms main-loop ticks.
pub const TIMEOUT_TICKS: u8 = 20;

/// Circular USART2 receive buffer as handed to [`Link::on_idle`].
pub type DmaBuffer = [u8; DMA_BUFFER_LEN];

/// Field-wise wrapping XOR checksum of the four command fields.
///
/// `steer` and `speed` enter as their two's-complement 16-bit pattern (sign
/// extension); `enable` is zero-extended. The result is neither complemented
/// nor a byte-wise XOR of the wire octets.
///
/// ```
/// # use xbot_foc_core::checksum;
/// assert_eq!(checksum(0xABCD, 100, -100, 1), 0x5434);
/// assert_eq!(checksum(0xABCD, 0, 0, 0xFE), 0xAB33);
/// ```
pub const fn checksum(start: u16, steer: i16, speed: i16, enable: u8) -> u16 {
    start ^ (steer as u16) ^ (speed as u16) ^ (enable as u16)
}

/// Reason a 9-byte delivery was not accepted as a command frame.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FrameError {
    /// The start word was not [`START_WORD`].
    StartWord,
    /// The checksum field did not match the field-wise XOR.
    Checksum,
}

impl fmt::Display for FrameError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::StartWord => f.write_str("command frame start word mismatch"),
            Self::Checksum => f.write_str("command frame checksum mismatch"),
        }
    }
}

/// One validated 9-byte command frame.
///
/// The raw bytes are kept so a caller can forward the frame unchanged; the
/// accessors decode the little-endian fields on demand.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Frame {
    bytes: [u8; FRAME_LEN],
}

impl Frame {
    /// Validate and decode one complete frame.
    ///
    /// The start word is checked before the checksum, so a frame that fails
    /// both is reported as [`FrameError::StartWord`].
    pub const fn decode(bytes: [u8; FRAME_LEN]) -> Result<Self, FrameError> {
        let frame = Self { bytes };
        if frame.start() != START_WORD {
            return Err(FrameError::StartWord);
        }
        let expected = checksum(frame.start(), frame.steer(), frame.speed(), frame.enable());
        if frame.checksum_field() != expected {
            return Err(FrameError::Checksum);
        }
        Ok(frame)
    }

    /// The nine wire bytes, unchanged.
    pub const fn bytes(&self) -> &[u8; FRAME_LEN] {
        &self.bytes
    }

    /// Start word, decoded from bytes 0..2.
    pub const fn start(&self) -> u16 {
        u16::from_le_bytes([self.bytes[0], self.bytes[1]])
    }

    /// Left wheel setpoint (field name `steer`), decoded from bytes 2..4.
    pub const fn steer(&self) -> i16 {
        i16::from_le_bytes([self.bytes[2], self.bytes[3]])
    }

    /// Right wheel setpoint (field name `speed`), decoded from bytes 4..6.
    pub const fn speed(&self) -> i16 {
        i16::from_le_bytes([self.bytes[4], self.bytes[5]])
    }

    /// Enable byte, copied from byte 6.
    pub const fn enable(&self) -> u8 {
        self.bytes[6]
    }

    /// Received checksum field, decoded from bytes 7..9.
    pub const fn checksum_field(&self) -> u16 {
        u16::from_le_bytes([self.bytes[7], self.bytes[8]])
    }

    /// Decoded command carried by this frame.
    pub const fn command(&self) -> Command {
        Command { bytes: self.bytes }
    }
}

/// Last accepted command snapshot.
///
/// The snapshot holds all nine wire bytes of the accepted frame. Until the
/// first valid frame it is all zeroes, which decodes to `steer = 0`,
/// `speed = 0`, `enable = 0`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Command {
    bytes: [u8; FRAME_LEN],
}

impl Command {
    /// The nine bytes of the accepted frame.
    pub const fn bytes(&self) -> &[u8; FRAME_LEN] {
        &self.bytes
    }

    /// Left wheel setpoint from the accepted frame.
    pub const fn steer(&self) -> i16 {
        i16::from_le_bytes([self.bytes[2], self.bytes[3]])
    }

    /// Right wheel setpoint from the accepted frame.
    pub const fn speed(&self) -> i16 {
        i16::from_le_bytes([self.bytes[4], self.bytes[5]])
    }

    /// Enable byte from the accepted frame.
    pub const fn enable(&self) -> u8 {
        self.bytes[6]
    }
}

impl From<&Frame> for Command {
    fn from(frame: &Frame) -> Self {
        Self {
            bytes: *frame.bytes(),
        }
    }
}

/// Outcome of one DMA idle sample, as returned by [`Link::on_idle`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Delivery {
    /// The write position did not move: no new bytes were delivered.
    Idle,
    /// Bytes were delivered, but not as exactly one frame, so the whole
    /// delivery was discarded without a partial parse.
    Dropped,
    /// Exactly one frame was delivered and failed the start word or checksum
    /// check. Receiver state is unchanged.
    Rejected,
    /// Exactly one valid frame was delivered and committed atomically.
    Accepted,
}

/// Control mode request supplied to [`Link::outputs`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ModeRequest {
    /// Zero power: the bridge outputs are held off regardless of the setpoint.
    OpenLoop,
    /// The configured setpoint mode requested by the input stage.
    Configured,
}

/// Per-pass inputs for the control loop, after the link override.
///
/// While the link is timed out, [`Link::outputs`] returns zero setpoints and
/// [`ModeRequest::OpenLoop`]; the enable byte is passed through unchanged, so
/// the safe state never arms the motors by itself.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Outputs {
    /// Left wheel setpoint, in the configured setpoint unit.
    pub steer: i16,
    /// Right wheel setpoint, in the configured setpoint unit.
    pub speed: i16,
    /// Enable byte from the last accepted frame.
    pub enable: u8,
    /// Mode request after the safe-state override.
    pub mode: ModeRequest,
}

/// Timeout state and the circular-DMA position of the command receiver.
///
/// One instance per USART2 link. The firmware layer drives it with three
/// events: an idle sample (position plus buffer), a main-loop tick, and a
/// line-error restart. It owns no buffer; the DMA buffer is passed to
/// [`Link::on_idle`] so the firmware can keep a single static array.
#[derive(Clone, Copy, Debug)]
pub struct Link {
    old_pos: u8,
    rebaseline_pending: bool,
    command: Command,
    timeout_ticks: u8,
    timed_out: bool,
}

impl Default for Link {
    fn default() -> Self {
        Self::new()
    }
}

impl Link {
    /// Create a receiver in its boot state.
    ///
    /// The command snapshot is empty, the timeout counter starts at
    /// [`TIMEOUT_TICKS`] and the flag is still clear: the first [`Link::tick`]
    /// raises it, before any frame can arrive.
    pub const fn new() -> Self {
        Self {
            old_pos: 0,
            rebaseline_pending: false,
            command: Command {
                bytes: [0; FRAME_LEN],
            },
            timeout_ticks: TIMEOUT_TICKS,
            timed_out: false,
        }
    }

    /// Sample the DMA write position after the peripheral reported idle.
    ///
    /// `pos` is `DMA_BUFFER_LEN - remaining_dma_count`; the value
    /// [`DMA_BUFFER_LEN`] is normalised to zero. Positions outside the buffer
    /// are ignored without touching receiver state.
    ///
    /// A delivery is the distance from the previous sample to `pos`, measured
    /// either linearly or across the wrap of the buffer. Only a delivery of
    /// exactly [`FRAME_LEN`] bytes is parsed; every other length is discarded
    /// as a whole and the bytes are never reinterpreted.
    ///
    /// A parsed frame is committed only if its start word and checksum are
    /// valid. A valid frame replaces the snapshot and clears both the timeout
    /// counter and the flag; a rejected frame changes nothing.
    ///
    /// The first sample after [`Link::restart`] rebaselines the position and is
    /// reported as [`Delivery::Dropped`].
    #[must_use]
    pub fn on_idle(&mut self, buffer: &DmaBuffer, pos: u8) -> Delivery {
        let Some(pos) = normalize(pos) else {
            return Delivery::Idle;
        };

        if self.rebaseline_pending {
            self.rebaseline_pending = false;
            self.old_pos = pos;
            return Delivery::Dropped;
        }

        let old_pos = self.old_pos;
        if pos == old_pos {
            return Delivery::Idle;
        }

        let delta = if pos > old_pos {
            pos - old_pos
        } else {
            (DMA_BUFFER_LEN as u8 - old_pos) + pos
        };
        self.old_pos = pos;

        if delta as usize != FRAME_LEN {
            return Delivery::Dropped;
        }

        match Frame::decode(sample(buffer, old_pos, pos)) {
            Ok(frame) => {
                self.command = Command::from(&frame);
                self.timeout_ticks = 0;
                self.timed_out = false;
                Delivery::Accepted
            }
            Err(_) => Delivery::Rejected,
        }
    }

    /// Rebaseline the receiver after a line error, at write position `pos`.
    ///
    /// The firmware calls this from the UART error callback after clearing the
    /// overrun flag and re-arming DMA with the full buffer. The position is
    /// stored as the new baseline and the next idle sample is consumed to
    /// rebaseline again, so the residue of the aborted transfer is never
    /// parsed as a frame, even when it happens to measure nine bytes.
    ///
    /// The command snapshot and the timeout counter are left untouched; only a
    /// valid frame clears them.
    pub fn restart(&mut self, pos: u8) {
        if let Some(pos) = normalize(pos) {
            self.old_pos = pos;
        }
        self.rebaseline_pending = true;
    }

    /// Advance the timeout by one 5 ms main-loop pass.
    ///
    /// The counter increments, saturates at [`TIMEOUT_TICKS`], and the flag is
    /// compared against the value before that increment. Starting from zero
    /// after a valid frame the flag is therefore raised on the 21st tick; at
    /// boot the counter already sits at [`TIMEOUT_TICKS`], so the first tick
    /// raises it. Once set, the flag stays set until a valid frame arrives.
    pub fn tick(&mut self) {
        let expired = self.timeout_ticks >= TIMEOUT_TICKS;
        self.timeout_ticks = self.timeout_ticks.saturating_add(1).min(TIMEOUT_TICKS);
        if expired {
            self.timed_out = true;
        }
    }

    /// The last accepted command snapshot, also while the flag is set.
    #[must_use]
    pub const fn command(&self) -> Command {
        self.command
    }

    /// Whether the link is in the safe state.
    #[must_use]
    pub const fn timed_out(&self) -> bool {
        self.timed_out
    }

    /// Current timeout counter, 0..=[`TIMEOUT_TICKS`].
    #[must_use]
    pub const fn timeout_ticks(&self) -> u8 {
        self.timeout_ticks
    }

    /// Control-loop inputs for this pass.
    ///
    /// Returns the command snapshot with `requested` as the mode. While the
    /// flag is set, both setpoints are forced to zero and the mode to
    /// [`ModeRequest::OpenLoop`]; the enable byte is unchanged.
    #[must_use]
    pub const fn outputs(&self, requested: ModeRequest) -> Outputs {
        if self.timed_out {
            Outputs {
                steer: 0,
                speed: 0,
                enable: self.command.enable(),
                mode: ModeRequest::OpenLoop,
            }
        } else {
            Outputs {
                steer: self.command.steer(),
                speed: self.command.speed(),
                enable: self.command.enable(),
                mode: requested,
            }
        }
    }
}

/// Normalise a sampled write position to `0..DMA_BUFFER_LEN`.
///
/// A full buffer (`DMA_BUFFER_LEN`) means the counter reached zero and maps to
/// zero. Anything beyond the buffer is not a legal sample.
const fn normalize(pos: u8) -> Option<u8> {
    if pos == DMA_BUFFER_LEN as u8 {
        Some(0)
    } else if (pos as usize) < DMA_BUFFER_LEN {
        Some(pos)
    } else {
        None
    }
}

/// Copy the nine bytes of a delivery out of the circular buffer.
///
/// Only called when the delivery length is exactly [`FRAME_LEN`], which bounds
/// both slices.
fn sample(buffer: &DmaBuffer, old_pos: u8, pos: u8) -> [u8; FRAME_LEN] {
    let old_pos = old_pos as usize;
    let pos = pos as usize;
    let mut frame = [0u8; FRAME_LEN];
    if pos > old_pos {
        frame.copy_from_slice(&buffer[old_pos..old_pos + FRAME_LEN]);
    } else {
        let head = DMA_BUFFER_LEN - old_pos;
        frame[..head].copy_from_slice(&buffer[old_pos..]);
        frame[head..].copy_from_slice(&buffer[..pos]);
    }
    frame
}
