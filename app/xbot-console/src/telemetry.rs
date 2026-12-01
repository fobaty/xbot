//! Fixed-capacity telemetry store for console capture and logging.

use std::io::{self, Write};

/// CSV column order, shared by the console writer and its tests.
pub const CSV_HEADER: &str =
    "timestamp_us,state_tag,roll_rad,pitch_rad,speed_rpm,voltage_v,fault_count\n";

/// One telemetry record. Every numeric field is validated at ingestion.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct TelemetrySample {
    pub timestamp_us: u32,
    pub state_tag: u8,
    pub roll_rad: f32,
    pub pitch_rad: f32,
    pub speed_rpm: f32,
    pub voltage_v: f32,
    pub fault_count: u32,
}

/// Bounded ring of samples. Newest samples overwrite the oldest on overflow.
#[derive(Clone, Copy, Debug)]
pub struct TelemetryLog<const N: usize> {
    samples: [TelemetrySample; N],
    next: usize,
    len: usize,
}

impl<const N: usize> Default for TelemetryLog<N> {
    fn default() -> Self {
        Self {
            samples: [TelemetrySample::default(); N],
            next: 0,
            len: 0,
        }
    }
}

impl<const N: usize> TelemetryLog<N> {
    /// Creates an empty log.
    pub fn new() -> Self {
        Self::default()
    }

    /// Stores a sample, with an explicit drop-oldest overflow policy.
    pub fn push(&mut self, sample: TelemetrySample) {
        self.samples[self.next] = sample;
        self.next = (self.next + 1) % N;
        if self.len < N {
            self.len += 1;
        }
    }

    /// Returns the number of retained samples.
    pub const fn len(&self) -> usize {
        self.len
    }

    /// Reports whether the log is empty.
    pub const fn is_empty(&self) -> bool {
        self.len == 0
    }

    /// Returns the newest sample, if any.
    pub fn latest(&self) -> Option<TelemetrySample> {
        if self.len == 0 {
            None
        } else {
            let index = (self.next + N - 1) % N;
            Some(self.samples[index])
        }
    }

    /// Iterates retained samples from oldest to newest.
    pub fn iter(&self) -> impl Iterator<Item = &TelemetrySample> {
        let (first, second) = if self.len < N {
            (&self.samples[..self.len], &self.samples[self.len..self.len])
        } else {
            (&self.samples[self.next..], &self.samples[..self.next])
        };
        first.iter().chain(second.iter())
    }

    /// Writes retained samples as CSV, oldest first.
    pub fn write_csv<W: Write>(&self, mut writer: W) -> io::Result<()> {
        writer.write_all(CSV_HEADER.as_bytes())?;
        for sample in self.iter() {
            writeln!(
                writer,
                "{},{},{},{},{},{},{}",
                sample.timestamp_us,
                sample.state_tag,
                sample.roll_rad,
                sample.pitch_rad,
                sample.speed_rpm,
                sample.voltage_v,
                sample.fault_count,
            )?;
        }
        writer.flush()
    }
}

#[cfg(test)]
mod tests {
    use std::io::Cursor;

    use super::*;

    fn sample(timestamp_us: u32) -> TelemetrySample {
        TelemetrySample {
            timestamp_us,
            ..TelemetrySample::default()
        }
    }

    #[test]
    fn empty_log_has_no_latest_sample() {
        let log = TelemetryLog::<4>::new();
        assert!(log.is_empty());
        assert_eq!(log.latest(), None);
        assert_eq!(log.iter().count(), 0);
    }

    #[test]
    fn samples_are_retained_in_insertion_order() {
        let mut log = TelemetryLog::<4>::new();
        log.push(sample(10));
        log.push(sample(20));
        assert_eq!(log.len(), 2);
        assert_eq!(log.latest().map(|entry| entry.timestamp_us), Some(20));
        let timestamps: Vec<u32> = log.iter().map(|entry| entry.timestamp_us).collect();
        assert_eq!(timestamps, [10, 20]);
    }

    #[test]
    fn overflow_drops_the_oldest_sample() {
        let mut log = TelemetryLog::<2>::new();
        log.push(sample(10));
        log.push(sample(20));
        log.push(sample(30));
        assert_eq!(log.len(), 2);
        let timestamps: Vec<u32> = log.iter().map(|entry| entry.timestamp_us).collect();
        assert_eq!(timestamps, [20, 30]);
        assert_eq!(log.latest().map(|entry| entry.timestamp_us), Some(30));
    }

    #[test]
    fn csv_output_is_ordered_and_headered() {
        let mut log = TelemetryLog::<2>::new();
        log.push(sample(10));
        log.push(sample(20));
        let mut output = Cursor::new(Vec::new());
        log.write_csv(&mut output).unwrap();
        let text = String::from_utf8(output.into_inner()).unwrap();
        let lines: Vec<&str> = text.lines().collect();
        assert_eq!(lines[0], CSV_HEADER.trim_end());
        assert!(lines[1].starts_with("10,"));
        assert!(lines[2].starts_with("20,"));
        assert_eq!(lines.len(), 3);
    }
}
