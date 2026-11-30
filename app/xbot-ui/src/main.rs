//! XBOT bench UI. Development tool only: it cannot arm the robot.

mod app;
mod history;
mod link;

use egui::{Color32, FontFamily, FontId, Style, TextStyle, Theme};

use app::BenchApp;

fn bench_style(ctx: &egui::Context) {
    let mut style: Style = (*ctx.style_of(Theme::Light)).clone();
    let paper = Color32::from_rgb(233, 231, 224);
    let ink = Color32::from_rgb(28, 34, 40);
    style.visuals.widgets.noninteractive.bg_fill = paper;
    style.visuals.widgets.inactive.bg_fill = Color32::from_rgb(221, 218, 209);
    style.visuals.widgets.hovered.bg_fill = Color32::from_rgb(213, 209, 198);
    style.visuals.selection.bg_fill = Color32::from_rgb(23, 107, 99);
    style.visuals.selection.stroke.color = paper;
    style.visuals.text_cursor.stroke.color = ink;
    style.visuals.panel_fill = paper;
    style
        .text_styles
        .insert(TextStyle::Body, FontId::new(13.0, FontFamily::Proportional));
    style.text_styles.insert(
        TextStyle::Monospace,
        FontId::new(13.0, FontFamily::Monospace),
    );
    style.text_styles.insert(
        TextStyle::Heading,
        FontId::new(19.0, FontFamily::Proportional),
    );
    style.text_styles.insert(
        TextStyle::Small,
        FontId::new(11.0, FontFamily::Proportional),
    );
    ctx.set_style_of(Theme::Light, style.clone());
    ctx.set_style_of(Theme::Dark, style);
}

fn main() -> eframe::Result<()> {
    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default().with_inner_size([1280.0, 840.0]),
        ..Default::default()
    };
    eframe::run_native(
        "XBOT Bench",
        options,
        Box::new(|context| {
            bench_style(&context.egui_ctx);
            Ok(Box::new(BenchApp::new()) as Box<dyn eframe::App>)
        }),
    )
}
