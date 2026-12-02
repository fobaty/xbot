//! Two-axis joystick widget for debug setpoints.
//!
//! The mapping is pure and host-tested. The widget is spring-return: the
//! caller zeroes the setpoint when the pointer is released, so a dropped
//! pointer event cannot leave a stale command in the firmware.

use eframe::egui::{self, Align2, Color32, FontId, Pos2, Rect, Sense, Stroke, Vec2};

use crate::theme;

/// Radius fraction below which the stick is treated as centred.
pub const DEADBAND: f32 = 0.06;

/// Normalised setpoint pair: `throttle` is forward-positive, `steer` is
/// right-positive, matching the console `SET` wire format.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Axes {
    pub throttle: f32,
    pub steer: f32,
}

impl Axes {
    /// Euclidean stick magnitude, clamped to one by [`axes_from_offset`].
    pub fn magnitude(self) -> f32 {
        (self.throttle * self.throttle + self.steer * self.steer).sqrt()
    }

    /// True when both axes are effectively centred.
    pub fn is_centred(self) -> bool {
        self.magnitude() <= DEADBAND
    }
}

/// Maps a pointer offset from the stick centre to normalised axes.
///
/// The stick travel is circular: an offset outside `radius` is projected onto
/// the unit circle instead of being clamped per axis, so diagonals cannot
/// exceed full deflection.
pub fn axes_from_offset(offset: Vec2, radius: f32) -> Axes {
    if radius <= 0.0 || !radius.is_finite() {
        return Axes::default();
    }
    let mut steer = offset.x / radius;
    let mut throttle = -offset.y / radius;
    let magnitude = (steer * steer + throttle * throttle).sqrt();
    if !magnitude.is_finite() || magnitude <= DEADBAND {
        return Axes::default();
    }
    if magnitude > 1.0 {
        steer /= magnitude;
        throttle /= magnitude;
    }
    Axes { throttle, steer }
}

/// Result of one joystick frame.
pub struct JoystickOutput {
    /// Click/drag response, used for focus and release handling.
    pub response: egui::Response,
    /// Current stick position.
    pub axes: Axes,
    /// True while the pointer holds the stick.
    pub active: bool,
}

/// Draws the joystick and returns the current axes.
///
/// When `active` is true the stick follows the pointer, clamped to the circle.
/// When the pointer is released the widget draws a centred stick and returns
/// centred axes; the caller must still send the zero setpoint once.
pub fn joystick(ui: &mut egui::Ui, diameter: f32, axes: Axes) -> JoystickOutput {
    let diameter = diameter.max(100.0);
    let (rect, response) = ui.allocate_exact_size(Vec2::splat(diameter), Sense::drag());
    let center = rect.center();
    let radius = diameter * 0.40;
    let pointer_down = response.is_pointer_button_down_on() || response.dragged();
    let pointer = ui.ctx().pointer_interact_pos();

    let next = if pointer_down {
        pointer.map_or(axes, |position| axes_from_offset(position - center, radius))
    } else if response.drag_stopped() || response.clicked() {
        Axes::default()
    } else {
        axes
    };
    let active = pointer_down;
    let shown = if active { next } else { axes };

    paint(ui, rect, center, radius, shown, active);

    JoystickOutput {
        response,
        axes: next,
        active,
    }
}

fn paint(ui: &egui::Ui, rect: Rect, center: Pos2, radius: f32, axes: Axes, active: bool) {
    let painter = ui.painter_at(rect);
    painter.rect_filled(rect, egui::CornerRadius::same(12), theme::CARD_HIGH);
    painter.rect_stroke(
        rect,
        egui::CornerRadius::same(12),
        Stroke::new(1.0, theme::BORDER),
        egui::StrokeKind::Inside,
    );

    let ring = if active { theme::ACCENT } else { theme::BORDER };
    painter.circle_stroke(center, radius, Stroke::new(1.5, ring));
    painter.circle_stroke(
        center,
        radius * DEADBAND,
        Stroke::new(1.0, theme::MUTED.gamma_multiply(0.6)),
    );
    painter.line_segment(
        [
            center - Vec2::new(radius, 0.0),
            center + Vec2::new(radius, 0.0),
        ],
        Stroke::new(1.0, theme::BORDER),
    );
    painter.line_segment(
        [
            center - Vec2::new(0.0, radius),
            center + Vec2::new(0.0, radius),
        ],
        Stroke::new(1.0, theme::BORDER),
    );

    let stick = center + Vec2::new(axes.steer, -axes.throttle) * radius;
    painter.line_segment([center, stick], Stroke::new(2.0, theme::ACCENT));
    painter.circle_filled(stick, 8.0, theme::ACCENT);
    painter.circle_stroke(stick, 8.0, Stroke::new(1.0, theme::BG));

    let label = FontId::proportional(8.5);
    let color = theme::MUTED;
    painter.text(
        center + Vec2::new(0.0, -radius - 9.0),
        Align2::CENTER_CENTER,
        "FWD",
        label.clone(),
        color,
    );
    painter.text(
        center + Vec2::new(0.0, radius + 9.0),
        Align2::CENTER_CENTER,
        "REV",
        label.clone(),
        color,
    );
    painter.text(
        center + Vec2::new(-radius - 14.0, 0.0),
        Align2::CENTER_CENTER,
        "L",
        label.clone(),
        color,
    );
    painter.text(
        center + Vec2::new(radius + 14.0, 0.0),
        Align2::CENTER_CENTER,
        "R",
        label,
        color,
    );
}

/// Colour for a stick magnitude: neutral near the centre, warning at full
/// deflection, so the operator can see when the setpoint is large.
pub fn magnitude_color(axes: Axes) -> Color32 {
    if axes.magnitude() >= 0.85 {
        theme::AMBER
    } else if axes.is_centred() {
        theme::MUTED
    } else {
        theme::ACCENT
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn centre_and_deadband_are_zero() {
        assert_eq!(axes_from_offset(Vec2::ZERO, 100.0), Axes::default());
        assert_eq!(
            axes_from_offset(Vec2::new(3.0, 2.0), 100.0),
            Axes::default()
        );
    }

    #[test]
    fn axes_follow_the_pointer_signs() {
        let forward = axes_from_offset(Vec2::new(0.0, -50.0), 100.0);
        assert_eq!(
            forward,
            Axes {
                throttle: 0.5,
                steer: 0.0
            }
        );
        let right = axes_from_offset(Vec2::new(50.0, 0.0), 100.0);
        assert_eq!(
            right,
            Axes {
                throttle: 0.0,
                steer: 0.5
            }
        );
    }

    #[test]
    fn diagonal_travel_is_circular_not_square() {
        let corner = axes_from_offset(Vec2::new(100.0, -100.0), 100.0);
        assert!((corner.magnitude() - 1.0).abs() < 1e-6);
        assert!((corner.throttle - std::f32::consts::FRAC_1_SQRT_2).abs() < 1e-5);
        assert!((corner.steer - std::f32::consts::FRAC_1_SQRT_2).abs() < 1e-5);
    }

    #[test]
    fn invalid_radius_and_non_finite_offsets_are_safe() {
        assert_eq!(
            axes_from_offset(Vec2::new(10.0, 10.0), 0.0),
            Axes::default()
        );
        let huge = axes_from_offset(Vec2::new(f32::INFINITY, 0.0), 100.0);
        assert_eq!(huge, Axes::default());
    }
}
