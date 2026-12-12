//! Host tests for the USART2 command link, one module per specification table.

use xbot_foc_core::{
    checksum, Command, Delivery, DmaBuffer, Frame, FrameError, Link, ModeRequest, Outputs,
    DMA_BUFFER_LEN, FRAME_LEN, START_WORD, TIMEOUT_TICKS,
};

/// Build a valid frame from its semantic fields.
fn frame(steer: i16, speed: i16, enable: u8) -> [u8; FRAME_LEN] {
    let mut bytes = [0u8; FRAME_LEN];
    bytes[0..2].copy_from_slice(&START_WORD.to_le_bytes());
    bytes[2..4].copy_from_slice(&steer.to_le_bytes());
    bytes[4..6].copy_from_slice(&speed.to_le_bytes());
    bytes[6] = enable;
    let sum = checksum(START_WORD, steer, speed, enable);
    bytes[7..9].copy_from_slice(&sum.to_le_bytes());
    bytes
}

/// Build a valid frame whose checksum field is replaced by `sum`.
fn frame_with_checksum(steer: i16, speed: i16, enable: u8, sum: u16) -> [u8; FRAME_LEN] {
    let mut bytes = frame(steer, speed, enable);
    bytes[7..9].copy_from_slice(&sum.to_le_bytes());
    bytes
}

/// Write `bytes` into a zeroed circular buffer starting at `offset`.
fn buffer_with(offset: usize, bytes: &[u8]) -> DmaBuffer {
    let mut buffer = [0u8; DMA_BUFFER_LEN];
    for (index, byte) in bytes.iter().enumerate() {
        buffer[(offset + index) % DMA_BUFFER_LEN] = *byte;
    }
    buffer
}

/// Read nine bytes of a delivery straight out of the circular buffer.
fn read_delivery(buffer: &DmaBuffer, old_pos: u8) -> [u8; FRAME_LEN] {
    let mut out = [0u8; FRAME_LEN];
    for (index, slot) in out.iter_mut().enumerate() {
        *slot = buffer[(old_pos as usize + index) % DMA_BUFFER_LEN];
    }
    out
}

/// Receiver whose baseline sits at `pos`, reached by discarding a junk
/// delivery, which is how the firmware gets there without a prior frame.
fn link_at(pos: u8) -> Link {
    let mut link = Link::new();
    let _ = link.on_idle(&[0u8; DMA_BUFFER_LEN], pos);
    link
}

/// Delivery length implied by a sample pair, as the specification defines it.
fn delta(old_pos: u8, pos: u8) -> u8 {
    if pos > old_pos {
        pos - old_pos
    } else {
        (DMA_BUFFER_LEN as u8 - old_pos) + pos
    }
}

/// Independent oracle for frame validity: start word and field-wise XOR.
fn oracle_valid(bytes: &[u8; FRAME_LEN]) -> bool {
    let start = u16::from_le_bytes([bytes[0], bytes[1]]);
    if start != START_WORD {
        return false;
    }
    let steer = i16::from_le_bytes([bytes[2], bytes[3]]);
    let speed = i16::from_le_bytes([bytes[4], bytes[5]]);
    let enable = bytes[6];
    let received = u16::from_le_bytes([bytes[7], bytes[8]]);
    received == start ^ steer as u16 ^ speed as u16 ^ enable as u16
}

mod checksum_table {
    use super::*;

    /// Every row of the checksum table, including the LE wire bytes.
    #[test]
    fn table_rows() {
        let rows = [
            (
                100,
                -100,
                1u8,
                0x5434u16,
                [0xCD, 0xAB, 0x64, 0x00, 0x9C, 0xFF, 0x01, 0x34, 0x54],
            ),
            (
                -1000,
                1000,
                0,
                0x543D,
                [0xCD, 0xAB, 0x18, 0xFC, 0xE8, 0x03, 0x00, 0x3D, 0x54],
            ),
            (
                0,
                0,
                0xFE,
                0xAB33,
                [0xCD, 0xAB, 0x00, 0x00, 0x00, 0x00, 0xFE, 0x33, 0xAB],
            ),
        ];

        for (steer, speed, enable, expected, wire) in rows {
            assert_eq!(
                checksum(START_WORD, steer, speed, enable),
                expected,
                "checksum for steer {steer}, speed {speed}, enable {enable}"
            );
            assert_eq!(frame(steer, speed, enable), wire);
            let decoded = Frame::decode(wire).expect("table row decodes");
            assert_eq!(decoded.checksum_field(), expected);
            assert_eq!(decoded.steer(), steer);
            assert_eq!(decoded.speed(), speed);
            assert_eq!(decoded.enable(), enable);
        }
    }

    /// Negative setpoints contribute their two's-complement pattern.
    #[test]
    fn sign_extends_setpoints() {
        assert_eq!(checksum(0, -1, 0, 0), 0xFFFF);
        assert_eq!(checksum(0, 0, -1, 0), 0xFFFF);
        assert_eq!(checksum(0, i16::MIN, i16::MIN, 0), 0);
        assert_eq!(checksum(0, -2, 0, 0), 0xFFFE);
    }

    /// `enable` is zero extended: only the low byte of the checksum moves.
    #[test]
    fn zero_extends_enable() {
        let base = checksum(START_WORD, 0, 0, 0);
        for enable in [0x01u8, 0x7F, 0x80, 0xFE, 0xFF] {
            let sum = checksum(START_WORD, 0, 0, enable);
            assert_eq!(sum, base ^ u16::from(enable));
            assert_eq!(sum >> 8, base >> 8);
        }
    }

    /// The start word is compared after little-endian decoding.
    #[test]
    fn wire_is_little_endian() {
        let bytes = frame(1, 2, 3);
        assert_eq!(&bytes[..2], &[0xCD, 0xAB]);
        assert_eq!(Frame::decode(bytes).expect("valid frame").start(), 0xABCD);
    }

    /// A frame that fails both checks is reported as a start-word failure.
    #[test]
    fn start_word_is_checked_first() {
        let mut bytes = [0u8; FRAME_LEN];
        bytes[0] = 0xCD;
        bytes[1] = 0x00;
        assert_eq!(Frame::decode(bytes), Err(FrameError::StartWord));
    }

    /// The checksum is field-wise, not a byte-wise XOR of the wire octets.
    #[test]
    fn rejects_checksum_mismatch() {
        let mut bytes = frame(100, -100, 1);
        bytes[7] ^= 0x01;
        assert_eq!(Frame::decode(bytes), Err(FrameError::Checksum));
    }
}

mod framing_table {
    use super::*;

    /// Every row of the framing table.
    #[test]
    fn table_rows() {
        let rows = [
            (0u8, 9u8, Delivery::Accepted),
            (10, 19, Delivery::Accepted),
            (55, 0, Delivery::Accepted),
            (60, 5, Delivery::Accepted),
            (0, 8, Delivery::Dropped),
            (0, 10, Delivery::Dropped),
            (0, 18, Delivery::Dropped),
            (5, 5, Delivery::Idle),
        ];

        let payload = frame(11, 22, 1);
        for (old_pos, pos, expected) in rows {
            let mut link = link_at(old_pos);
            let buffer = buffer_with(old_pos as usize, &payload);
            assert_eq!(
                link.on_idle(&buffer, pos),
                expected,
                "sample {old_pos} -> {pos} (delta {})",
                delta(old_pos, pos)
            );
            if expected == Delivery::Accepted {
                assert_eq!(link.command().steer(), 11);
                assert_eq!(link.command().speed(), 22);
                assert_eq!(link.command().enable(), 1);
            } else {
                assert_eq!(link.command(), Command::default());
            }
        }
    }

    /// A wrapped frame is reassembled from both ends of the buffer.
    #[test]
    fn wrapped_frame_crosses_the_boundary() {
        let payload = frame(-321, 654, 1);
        let mut link = link_at(60);
        let buffer = buffer_with(60, &payload);
        assert_eq!(link.on_idle(&buffer, 5), Delivery::Accepted);
        assert_eq!(link.command().steer(), -321);
        assert_eq!(link.command().speed(), 654);
        assert_eq!(*link.command().bytes(), payload);
    }

    /// Short and long deliveries are dropped whole, never partially parsed.
    #[test]
    fn short_and_long_deliveries_are_dropped() {
        let payload = frame(5, 6, 1);
        for pos in [1u8, 4, 8] {
            let mut link = Link::new();
            let buffer = buffer_with(0, &payload);
            assert_eq!(link.on_idle(&buffer, pos), Delivery::Dropped);
            assert_eq!(link.command(), Command::default());
        }
        for pos in [10u8, 17, 63] {
            let mut link = Link::new();
            let buffer = buffer_with(0, &payload);
            assert_eq!(link.on_idle(&buffer, pos), Delivery::Dropped);
            assert_eq!(link.command(), Command::default());
        }
    }

    /// The delivery after a dropped one is measured from the new position, so
    /// dropping is O(1) and the next sender frame recovers.
    #[test]
    fn two_frames_in_one_burst_are_both_dropped_then_link_recovers() {
        let first = frame(1, 2, 1);
        let second = frame(3, 4, 1);
        let third = frame(5, 6, 1);
        let mut burst = [0u8; 27];
        burst[0..9].copy_from_slice(&first);
        burst[9..18].copy_from_slice(&second);
        burst[18..27].copy_from_slice(&third);

        let mut link = Link::new();
        let buffer = buffer_with(0, &burst);
        assert_eq!(link.on_idle(&buffer, 18), Delivery::Dropped);
        assert_eq!(link.command(), Command::default());

        assert_eq!(link.on_idle(&buffer, 27), Delivery::Accepted);
        assert_eq!(link.command().steer(), 5);
        assert_eq!(link.command().speed(), 6);
    }

    /// A full buffer sample is the zero position.
    #[test]
    fn full_buffer_normalises_to_zero() {
        let payload = frame(7, 8, 1);
        let mut link = link_at(55);
        let buffer = buffer_with(55, &payload);
        assert_eq!(link.on_idle(&buffer, 64), Delivery::Accepted);
        assert_eq!(link.command().steer(), 7);
    }

    /// Positions outside the buffer are ignored and keep the baseline.
    #[test]
    fn out_of_range_position_is_ignored() {
        let payload = frame(7, 8, 1);
        let mut link = link_at(0);
        let buffer = buffer_with(0, &payload);
        assert_eq!(link.on_idle(&buffer, 65), Delivery::Idle);
        assert_eq!(link.on_idle(&buffer, 255), Delivery::Idle);
        assert_eq!(link.command(), Command::default());
        // The baseline is still zero, so the next frame is measured from it.
        assert_eq!(link.on_idle(&buffer, 9), Delivery::Accepted);
    }

    /// A full-length delivery with a bad frame changes nothing.
    #[test]
    fn rejected_frame_leaves_snapshot_and_timeout_untouched() {
        let mut link = Link::new();
        let good = buffer_with(0, &frame(100, 200, 1));
        assert_eq!(link.on_idle(&good, 9), Delivery::Accepted);
        let snapshot = link.command();
        link.tick();
        link.tick();
        let ticks = link.timeout_ticks();
        assert!(!link.timed_out());

        let bad = buffer_with(9, &frame_with_checksum(-1, -2, 0, 0));
        assert_eq!(link.on_idle(&bad, 18), Delivery::Rejected);
        assert_eq!(link.command(), snapshot);
        assert_eq!(link.timeout_ticks(), ticks);
        assert!(!link.timed_out());
    }

    /// The link does not clamp setpoints; the input stage does.
    #[test]
    fn out_of_range_setpoints_are_committed_verbatim() {
        let bytes = frame(5000, -5000, 1);
        let mut link = Link::new();
        let buffer = buffer_with(0, &bytes);
        assert_eq!(link.on_idle(&buffer, 9), Delivery::Accepted);
        assert_eq!(link.command().steer(), 5000);
        assert_eq!(link.command().speed(), -5000);
    }
}

mod timeout_table {
    use super::*;

    fn accepted_link() -> Link {
        let mut link = Link::new();
        let buffer = buffer_with(0, &frame(10, 20, 1));
        assert_eq!(link.on_idle(&buffer, 9), Delivery::Accepted);
        link
    }

    /// At boot the counter is already at the limit; the first tick raises the
    /// flag before any frame arrives.
    #[test]
    fn boot_raises_flag_on_first_tick() {
        let mut link = Link::new();
        assert!(!link.timed_out());
        assert_eq!(link.timeout_ticks(), TIMEOUT_TICKS);
        link.tick();
        assert!(link.timed_out());
        assert_eq!(link.timeout_ticks(), TIMEOUT_TICKS);
    }

    /// Ticks 0..=20 clear, tick 21 sets.
    #[test]
    fn flag_arrives_on_the_21st_tick() {
        let mut link = accepted_link();
        assert!(!link.timed_out(), "0 ticks");
        for tick in 1..=20 {
            link.tick();
            assert!(!link.timed_out(), "{tick} ticks");
        }
        link.tick();
        assert!(link.timed_out(), "21 ticks");
    }

    /// The counter saturates; the flag survives further ticks.
    #[test]
    fn counter_saturates_at_the_limit() {
        let mut link = accepted_link();
        for tick in 1..=TIMEOUT_TICKS + 10 {
            link.tick();
            assert!(
                link.timeout_ticks() <= TIMEOUT_TICKS,
                "counter exceeded the limit at tick {tick}"
            );
        }
        assert!(link.timed_out());
        assert_eq!(link.timeout_ticks(), TIMEOUT_TICKS);
    }

    /// A valid frame clears the flag and the counter on the spot.
    #[test]
    fn valid_frame_clears_flag_and_counter() {
        let mut link = Link::new();
        link.tick();
        assert!(link.timed_out());
        let buffer = buffer_with(0, &frame(1, 2, 1));
        assert_eq!(link.on_idle(&buffer, 9), Delivery::Accepted);
        assert!(!link.timed_out());
        assert_eq!(link.timeout_ticks(), 0);
        // The next pass passes the configured mode through again.
        link.tick();
        assert!(!link.timed_out());
        assert_eq!(
            link.outputs(ModeRequest::Configured).mode,
            ModeRequest::Configured
        );
    }

    /// Invalid traffic cannot keep the link alive.
    #[test]
    fn invalid_traffic_does_not_reset_the_counter() {
        let mut link = accepted_link();
        for _ in 0..3 {
            link.tick();
        }
        let ticks = link.timeout_ticks();
        // One wrong-checksum frame and one short delivery, both full length
        // positions, neither may reset the counter.
        let bad = buffer_with(9, &frame_with_checksum(0, 0, 0, 0x1234));
        assert_eq!(link.on_idle(&bad, 18), Delivery::Rejected);
        assert_eq!(link.on_idle(&bad, 20), Delivery::Dropped);
        assert_eq!(link.timeout_ticks(), ticks);
        assert!(!link.timed_out());

        for _ in 0..(21 - 3) {
            link.tick();
        }
        assert!(link.timed_out());
    }

    /// The flag clears only through a valid frame, never through a tick.
    #[test]
    fn flag_stays_set_without_frames() {
        let mut link = accepted_link();
        for _ in 0..21 {
            link.tick();
        }
        assert!(link.timed_out());
        for _ in 0..50 {
            link.tick();
            assert!(link.timed_out());
        }
    }
}

mod safe_state {
    use super::*;

    /// While flagged, both setpoints are forced to zero and the mode to
    /// open-loop; the snapshot itself is retained.
    #[test]
    fn outputs_are_forced_while_flagged() {
        let mut link = Link::new();
        let buffer = buffer_with(0, &frame(123, -456, 1));
        assert_eq!(link.on_idle(&buffer, 9), Delivery::Accepted);
        assert_eq!(
            link.outputs(ModeRequest::Configured),
            Outputs {
                steer: 123,
                speed: -456,
                enable: 1,
                mode: ModeRequest::Configured,
            }
        );

        for _ in 0..21 {
            link.tick();
        }
        assert_eq!(
            link.outputs(ModeRequest::Configured),
            Outputs {
                steer: 0,
                speed: 0,
                enable: 1,
                mode: ModeRequest::OpenLoop,
            }
        );
        // The safe state is an override, not a snapshot rewrite.
        assert_eq!(link.command().steer(), 123);
        assert_eq!(link.command().speed(), -456);
    }

    /// The enable byte is passed through untouched, so the safe state does not
    /// arm the motors by itself.
    #[test]
    fn enable_is_not_forced() {
        let mut link = Link::new();
        let buffer = buffer_with(0, &frame(0, 0, 0));
        assert_eq!(link.on_idle(&buffer, 9), Delivery::Accepted);
        for _ in 0..21 {
            link.tick();
        }
        assert!(link.timed_out());
        assert_eq!(link.outputs(ModeRequest::Configured).enable, 0);
    }
}

mod recovery {
    use super::*;

    /// A restart rebaselines; the first idle after it is not parsed, and the
    /// snapshot and timeout counter survive.
    #[test]
    fn first_idle_after_restart_is_not_parsed() {
        let mut link = Link::new();
        let before = buffer_with(0, &frame(100, -100, 1));
        assert_eq!(link.on_idle(&before, 9), Delivery::Accepted);
        for _ in 0..21 {
            link.tick();
        }
        assert!(link.timed_out());

        let snapshot = link.command();
        let ticks = link.timeout_ticks();

        link.restart(9);
        // Nine fresh bytes arrive; without the rebaseline this would parse.
        let residue = buffer_with(9, &frame(200, 300, 1));
        assert_eq!(link.on_idle(&residue, 18), Delivery::Dropped);

        assert_eq!(link.command(), snapshot);
        assert!(link.timed_out());
        assert_eq!(link.timeout_ticks(), ticks);
    }

    /// The first frame after the rebaselined idle is accepted and clears the
    /// flag.
    #[test]
    fn frame_after_restart_is_accepted() {
        let mut link = Link::new();
        let before = buffer_with(0, &frame(1, 2, 1));
        assert_eq!(link.on_idle(&before, 9), Delivery::Accepted);
        for _ in 0..21 {
            link.tick();
        }
        assert!(link.timed_out());

        link.restart(9);
        let residue = buffer_with(9, &frame(3, 4, 1));
        assert_eq!(link.on_idle(&residue, 18), Delivery::Dropped);

        let next = buffer_with(18, &frame(5, 6, 1));
        assert_eq!(link.on_idle(&next, 27), Delivery::Accepted);
        assert!(!link.timed_out());
        assert_eq!(link.timeout_ticks(), 0);
        assert_eq!(link.command().steer(), 5);
        assert_eq!(link.command().speed(), 6);
    }

    /// A bad frame after a restart is rejected and leaves the flag set.
    #[test]
    fn wrong_checksum_while_flagged_stays_flagged() {
        let mut link = Link::new();
        for _ in 0..21 {
            link.tick();
        }
        assert!(link.timed_out());
        link.restart(0);
        assert_eq!(link.on_idle(&[0u8; DMA_BUFFER_LEN], 9), Delivery::Dropped);
        let bad = buffer_with(9, &frame_with_checksum(0, 0, 1, 0xDEAD));
        assert_eq!(link.on_idle(&bad, 18), Delivery::Rejected);
        assert!(link.timed_out());
        assert_eq!(link.command(), Command::default());
    }
}

mod properties {
    use super::*;

    /// Deterministic pseudo-random generator; the seeds are fixed so a failure
    /// reproduces.
    struct Lcg(u32);

    impl Lcg {
        fn next_u32(&mut self) -> u32 {
            self.0 = self.0.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            self.0
        }

        fn next_u8(&mut self) -> u8 {
            (self.next_u32() >> 24) as u8
        }

        fn below(&mut self, bound: u8) -> u8 {
            (self.next_u32() % u32::from(bound)) as u8
        }

        fn bytes(&mut self) -> [u8; FRAME_LEN] {
            let mut bytes = [0u8; FRAME_LEN];
            for byte in &mut bytes {
                *byte = self.next_u8();
            }
            bytes
        }
    }

    /// Arbitrary bytes decode exactly when start and checksum match, and a
    /// decoded frame always round-trips.
    #[test]
    fn decode_accepts_iff_start_and_checksum_match() {
        let mut rng = Lcg(0x1234_5678);
        for _ in 0..512 {
            let bytes = rng.bytes();
            match Frame::decode(bytes) {
                Ok(frame) => {
                    assert!(oracle_valid(&bytes));
                    assert_eq!(*frame.bytes(), bytes);
                    assert_eq!(
                        frame.checksum_field(),
                        checksum(START_WORD, frame.steer(), frame.speed(), frame.enable())
                    );
                }
                Err(_) => assert!(!oracle_valid(&bytes)),
            }
        }
    }

    /// Arbitrary samples accept exactly one valid nine-byte delivery; the
    /// snapshot changes only on acceptance.
    #[test]
    fn delivery_matches_the_oracle() {
        let mut rng = Lcg(0x0BAD_F00D);
        for _ in 0..512 {
            let mut buffer = [0u8; DMA_BUFFER_LEN];
            for byte in &mut buffer {
                *byte = rng.next_u8();
            }
            let old_pos = rng.below(DMA_BUFFER_LEN as u8);
            let pos = rng.below(DMA_BUFFER_LEN as u8);
            let length = delta(old_pos, pos);

            let mut link = link_at(old_pos);
            let before = link.command();
            let outcome = link.on_idle(&buffer, pos);

            if pos == old_pos {
                assert_eq!(outcome, Delivery::Idle);
                assert_eq!(link.command(), before);
                continue;
            }
            if length as usize != FRAME_LEN {
                assert_eq!(outcome, Delivery::Dropped);
                assert_eq!(link.command(), before);
                continue;
            }

            let bytes = read_delivery(&buffer, old_pos);
            if oracle_valid(&bytes) {
                assert_eq!(outcome, Delivery::Accepted);
                assert_eq!(*link.command().bytes(), bytes);
            } else {
                assert_eq!(outcome, Delivery::Rejected);
                assert_eq!(link.command(), before);
            }
        }
    }

    /// The flag is monotone between valid frames: a run of arbitrary events
    /// never clears it except through an accepted frame, and the counter stays
    /// in range.
    #[test]
    fn flag_and_counter_invariants() {
        let mut rng = Lcg(0xFEED_BEEF);
        let mut link = Link::new();
        let mut flag = false;
        for _ in 0..1024 {
            match rng.below(3) {
                0 => {
                    link.tick();
                    flag |= link.timed_out();
                }
                1 => link.restart(rng.below(DMA_BUFFER_LEN as u8)),
                _ => {
                    let mut buffer = [0u8; DMA_BUFFER_LEN];
                    for byte in &mut buffer {
                        *byte = rng.next_u8();
                    }
                    let pos = rng.below(DMA_BUFFER_LEN as u8);
                    if link.on_idle(&buffer, pos) == Delivery::Accepted {
                        flag = false;
                    }
                }
            }
            assert!(link.timeout_ticks() <= TIMEOUT_TICKS);
            assert!(
                flag || !link.timed_out(),
                "flag was raised without reaching the limit"
            );
        }
    }
}
