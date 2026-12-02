//! Bounded rolling history and compact sparklines for the instrument panel.
//!
//! The console keeps a short window of recent values so the operator can see
//! a trend without opening the recorded CSV. Samples with no fresh telemetry
//! are skipped, leaving the existing trace intact instead of drawing zeroes.

use std::collections::VecDeque;

use eframe::egui::{self, Align2, Color32, FontId, Pos2, RichText, Sense, Shape, Stroke, Vec2};

use crate::theme;

/// One sampling window. At the console's 100 ms cadence this is one minute.
pub const CAPACITY: usize = 600;

/// One point copied from the live model.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Sample {
    pub pitch_deg: Option<f32>,
    pub roll_deg: Option<f32>,
    pub battery_v: Option<f32>,
    pub current_a: Option<f32>,
    pub wheel_rpm: Option<f32>,
    pub board_temp_c: Option<f32>,
}

/// Fixed-capacity series with drop-oldest overflow.
#[derive(Clone, Debug, Default)]
pub struct Series {
    values: VecDeque<f32>,
}

impl Series {
    /// Creates an empty series.
    pub fn new() -> Self {
        Self::default()
    }

    /// Appends a finite value and prunes the oldest beyond [`CAPACITY`].
    pub fn push(&mut self, value: f32) {
        if !value.is_finite() {
            return;
        }
        if self.values.len() == CAPACITY {
            self.values.pop_front();
        }
        self.values.push_back(value);
    }

    /// Retained values, oldest first.
    pub fn iter(&self) -> impl Iterator<Item = f32> + '_ {
        self.values.iter().copied()
    }

    /// Number of retained values.
    pub fn len(&self) -> usize {
        self.values.len()
    }

    /// True when no values are retained.
    pub fn is_empty(&self) -> bool {
        self.values.is_empty()
    }

    /// Newest value, when present.
    pub fn latest(&self) -> Option<f32> {
        self.values.back().copied()
    }

    /// Smallest retained value.
    pub fn min(&self) -> Option<f32> {
        self.values.iter().copied().reduce(f32::min)
    }

    /// Largest retained value.
    pub fn max(&self) -> Option<f32> {
        self.values.iter().copied().reduce(f32::max)
    }

    /// Clears the series.
    pub fn clear(&mut self) {
        self.values.clear();
    }
}

/// All live series shown in the trend panel.
#[derive(Clone, Debug, Default)]
pub struct History {
    pub pitch: Series,
    pub roll: Series,
    pub battery: Series,
    pub current: Series,
    pub wheel: Series,
    pub board_temp: Series,
}

impl History {
    /// Creates an empty history.
    pub fn new() -> Self {
        Self::default()
    }

    /// Copies one sample, skipping axes with no live value.
    pub fn push(&mut self, sample: Sample) {
        if let Some(value) = sample.pitch_deg {
            self.pitch.push(value);
        }
        if let Some(value) = sample.roll_deg {
            self.roll.push(value);
        }
        if let Some(value) = sample.battery_v {
            self.battery.push(value);
        }
        if let Some(value) = sample.current_a {
            self.current.push(value);
        }
        if let Some(value) = sample.wheel_rpm {
            self.wheel.push(value);
        }
        if let Some(value) = sample.board_temp_c {
            self.board_temp.push(value);
        }
    }

    /// Drops every trace, for example on a link reset.
    pub fn clear(&mut self) {
        self.pitch.clear();
        self.roll.clear();
        self.battery.clear();
        self.current.clear();
        self.wheel.clear();
        self.board_temp.clear();
    }
}

/// Draws a compact labelled sparkline.
pub fn sparkline(
    ui: &mut egui::Ui,
    title: &str,
    unit: &str,
    series: &Series,
    color: Color32,
    height: f32,
    fixed_range: Option<(f32, f32)>,
) {
    ui.horizontal(|ui| {
        ui.label(RichText::new(title).size(9.0).strong().color(theme::MUTED));
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
            let latest = series
                .latest()
                .map_or_else(|| "--".to_owned(), |value| format!("{value:+.1}{unit}"));
            ui.label(RichText::new(latest).monospace().size(10.0).color(color));
        });
    });
    let width = ui.available_width().max(80.0);
    let (rect, _) = ui.allocate_exact_size(Vec2::new(width, height.max(24.0)), Sense::hover());
    let painter = ui.painter_at(rect);
    painter.rect_filled(rect, egui::CornerRadius::same(5), theme::BG);
    painter.rect_stroke(
        rect,
        egui::CornerRadius::same(5),
        Stroke::new(1.0, theme::BORDER),
        egui::StrokeKind::Inside,
    );

    if series.len() < 2 {
        painter.text(
            rect.center(),
            Align2::CENTER_CENTER,
            "collecting",
            FontId::proportional(8.5),
            theme::MUTED,
        );
        return;
    }

    let (min, max) = fixed_range
        .or_else(|| series.min().zip(series.max()))
        .unwrap_or((-1.0, 1.0));
    let span = (max - min).abs().max(1e-6);
    let inner = rect.shrink2(Vec2::new(2.0, 4.0));
    let count = series.len().max(2) as f32;
    let points: Vec<Pos2> = series
        .iter()
        .enumerate()
        .map(|(index, value)| {
            let x = inner.left() + inner.width() * index as f32 / (count - 1.0);
            let y = inner.bottom() - ((value - min) / span).clamp(0.0, 1.0) * inner.height();
            Pos2::new(x, y)
        })
        .collect();
    painter.add(Shape::line(points, Stroke::new(1.4, color)));
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn series_drops_the_oldest_value() {
        let mut series = Series::new();
        for index in 0..(CAPACITY + 5) {
            series.push(index as f32);
        }
        assert_eq!(series.len(), CAPACITY);
        assert_eq!(series.iter().next(), Some(5.0));
        assert_eq!(series.latest(), Some((CAPACITY + 4) as f32));
    }

    #[test]
    fn non_finite_values_are_ignored() {
        let mut series = Series::new();
        series.push(f32::NAN);
        series.push(f32::INFINITY);
        assert!(series.is_empty());
        series.push(1.5);
        assert_eq!(series.latest(), Some(1.5));
    }

    #[test]
    fn history_skips_missing_axes() {
        let mut history = History::new();
        history.push(Sample {
            pitch_deg: Some(1.0),
            board_temp_c: Some(30.0),
            ..Sample::default()
        });
        assert_eq!(history.pitch.len(), 1);
        assert_eq!(history.board_temp.len(), 1);
        assert_eq!(history.roll.len(), 0);
        history.clear();
        assert!(history.pitch.is_empty());
    }
}
