//! Fixed-size sample history for the live plots.

use std::collections::VecDeque;

pub const CAPACITY: usize = 600;

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Sample {
    pub t: f64,
    pub roll_deg: f32,
    pub pitch_deg: f32,
    pub gyro: [f32; 3],
    pub speed_r_rpm: f32,
    pub speed_l_rpm: f32,
    pub battery_v: f32,
    pub board_temp_c: f32,
}

#[derive(Debug, Default)]
pub struct History {
    samples: VecDeque<Sample>,
    latest: Sample,
}

impl History {
    pub fn push(&mut self, sample: Sample) {
        if self.samples.len() == CAPACITY {
            self.samples.pop_front();
        }
        self.samples.push_back(sample);
        self.latest = sample;
    }

    pub fn samples(&self) -> impl Iterator<Item = &Sample> {
        self.samples.iter()
    }

    pub fn latest(&self) -> Sample {
        self.latest
    }

    pub fn clear(&mut self) {
        self.samples.clear();
        self.latest = Sample::default();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn drops_oldest_sample_at_capacity() {
        let mut history = History::default();
        for index in 0..CAPACITY + 5 {
            history.push(Sample {
                t: index as f64,
                ..Sample::default()
            });
        }
        assert_eq!(history.samples().count(), CAPACITY);
        assert_eq!(history.samples().next().unwrap().t, 5.0);
        assert_eq!(history.latest().t, (CAPACITY + 4) as f64);
    }

    #[test]
    fn clear_removes_every_sample() {
        let mut history = History::default();
        history.push(Sample {
            t: 1.0,
            ..Sample::default()
        });
        history.clear();
        assert_eq!(history.samples().count(), 0);
        assert_eq!(history.latest(), Sample::default());
    }
}
