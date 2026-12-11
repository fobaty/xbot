//! Synthetic wire frames for tests and for the throughput example.
//!
//! Real captures are not committed, so the tests and `examples/soak.rs`
//! synthesise frames with the same encoder the vendor SDK expects. The CRC
//! comes from the production implementation, which is itself checked against
//! the vendor table.

use crate::crc::crc8;
use crate::{FRAME_LEN, HEADER, POINTS_PER_FRAME, VERSION_LEN};

/// Encodes one frame. `start_deg` and `span_deg` are in degrees and are
/// quantised to the 0.01-degree wire unit.
pub fn encode(
    start_deg: f32,
    span_deg: f32,
    speed_dps: f32,
    timestamp_ms: u16,
    distances: &[u16; POINTS_PER_FRAME],
    intensities: &[u8; POINTS_PER_FRAME],
) -> [u8; FRAME_LEN] {
    let angle = |degrees: f32| -> u16 {
        let raw = (degrees * 100.0).round() as u32 % 36_000;
        raw as u16
    };

    let mut bytes = [0u8; FRAME_LEN];
    bytes[0] = HEADER;
    bytes[1] = VERSION_LEN;
    bytes[2..4].copy_from_slice(&(speed_dps.round() as u16).to_le_bytes());
    bytes[4..6].copy_from_slice(&angle(start_deg).to_le_bytes());
    for index in 0..POINTS_PER_FRAME {
        let offset = 6 + index * 3;
        bytes[offset..offset + 2].copy_from_slice(&distances[index].to_le_bytes());
        bytes[offset + 2] = intensities[index];
    }
    bytes[42..44].copy_from_slice(&angle(start_deg + span_deg).to_le_bytes());
    bytes[44..46].copy_from_slice(&timestamp_ms.to_le_bytes());
    bytes[46] = crc8(&bytes[..FRAME_LEN - 1]);
    bytes
}

/// Builds a full revolution at 2 degrees per frame, the nominal 10 Hz geometry.
pub fn revolution<F>(mut distance: F) -> Vec<[u8; FRAME_LEN]>
where
    F: FnMut(usize, usize) -> u16,
{
    (0..180)
        .map(|frame_index| {
            let mut distances = [0u16; POINTS_PER_FRAME];
            for (point_index, distance_mm) in distances.iter_mut().enumerate() {
                *distance_mm = distance(frame_index, point_index);
            }
            encode(
                frame_index as f32 * 2.0,
                2.0,
                3600.0,
                frame_index as u16,
                &distances,
                &[0; POINTS_PER_FRAME],
            )
        })
        .collect()
}
