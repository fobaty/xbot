//! Bench UI: telemetry plots, setpoint controls and the event log.

use std::time::Instant;

use egui::Color32;
use egui_plot::{Line, Plot, PlotPoints};
use jbot_consol::model::{parse_section_line, ConsoleState, SectionData};

use crate::history::{History, Sample};
use crate::link::{LinkEvent, SerialLink};

const INK: Color32 = Color32::from_rgb(28, 34, 40);
const MUTED: Color32 = Color32::from_rgb(104, 112, 118);
const TEAL: Color32 = Color32::from_rgb(23, 107, 99);
const ORANGE: Color32 = Color32::from_rgb(199, 68, 28);
const AMBER: Color32 = Color32::from_rgb(183, 134, 43);
const GRID: Color32 = Color32::from_rgb(210, 207, 198);

fn state_name(tag: u8) -> &'static str {
    match tag {
        0 => "BOOT",
        1 => "SELF_TEST",
        2 => "IDLE",
        3 => "BALANCE",
        4 => "DAMPING",
        5 => "FAULT",
        6 => "SHUTDOWN",
        7 => "E_STOP",
        _ => "UNKNOWN",
    }
}

fn state_color(tag: u8) -> Color32 {
    match tag {
        3 => TEAL,
        4 => AMBER,
        5 | 7 => ORANGE,
        _ => MUTED,
    }
}

pub struct BenchApp {
    ports: Vec<String>,
    selected_port: String,
    link: Option<SerialLink>,
    state: ConsoleState,
    history: History,
    started: Instant,
    operator: bool,
    throttle: f32,
    steer: f32,
    errors_only: bool,
    status: String,
}

impl BenchApp {
    pub fn new() -> Self {
        let ports = serialport::available_ports()
            .unwrap_or_default()
            .into_iter()
            .map(|port| port.port_name)
            .collect::<Vec<_>>();
        let selected_port = ports
            .iter()
            .find(|name| name.contains("usbmodem") || name.contains("ttyACM"))
            .cloned()
            .or_else(|| ports.first().cloned())
            .unwrap_or_default();
        Self {
            ports,
            selected_port,
            link: None,
            state: ConsoleState::new(),
            history: History::default(),
            started: Instant::now(),
            operator: false,
            throttle: 0.0,
            steer: 0.0,
            errors_only: false,
            status: "Not connected".to_owned(),
        }
    }

    fn send(&mut self, command: &str) {
        match self.link.as_ref() {
            Some(link) => {
                if let Err(error) = link.send(command) {
                    self.status = format!("Write failed: {error}");
                }
            }
            None => self.status = "Connect the Pico first".to_owned(),
        }
    }

    fn connect(&mut self) {
        match SerialLink::connect(&self.selected_port) {
            Ok(link) => {
                self.link = Some(link);
                self.state = ConsoleState::new();
                self.history.clear();
                self.started = Instant::now();
                self.operator = false;
                self.status = format!("Connected to {}", self.selected_port);
                self.send("TELEM ALL");
                self.send("LOG ON");
            }
            Err(error) => self.status = error,
        }
    }

    fn disconnect(&mut self) {
        self.link = None;
        self.status = "Disconnected".to_owned();
        self.ports = serialport::available_ports()
            .unwrap_or_default()
            .into_iter()
            .map(|port| port.port_name)
            .collect();
    }

    fn drain_events(&mut self) {
        while let Some(event) = self.link.as_ref().and_then(SerialLink::try_recv) {
            match event {
                LinkEvent::Line(line) => {
                    let section = parse_section_line(&line).ok();
                    self.state.apply_line(&line);
                    if matches!(
                        section,
                        Some(SectionData::Imu(_)) | Some(SectionData::Mb(_))
                    ) {
                        self.push_sample();
                    }
                }
                LinkEvent::Error(error) => self.status = format!("Link: {error}"),
            }
        }
    }

    fn push_sample(&mut self) {
        let imu = self.state.imu.unwrap_or_default();
        let mb = self.state.mb.unwrap_or_default();
        self.history.push(Sample {
            t: self.started.elapsed().as_secs_f64(),
            roll_deg: imu.roll_rad.to_degrees(),
            pitch_deg: imu.pitch_rad.to_degrees(),
            gyro: [imu.gyro_x_rad_s, imu.gyro_y_rad_s, imu.gyro_z_rad_s],
            speed_r_rpm: mb.speed_r_rpm as f32,
            speed_l_rpm: mb.speed_l_rpm as f32,
            battery_v: mb.battery_v,
            board_temp_c: mb.board_temp_c as f32,
        });
    }

    fn status_bar(&mut self, ui: &mut egui::Ui) {
        egui::Panel::top("status").show(ui, |ui| {
            ui.horizontal(|ui| {
                ui.label(egui::RichText::new("XBOT / BENCH").strong().size(17.0));
                ui.separator();
                let (tag, faults, link_age) = self
                    .state
                    .core
                    .map(|core| (core.state_tag, core.fault_count, core.link_age_ms))
                    .unwrap_or_default();
                ui.label(
                    egui::RichText::new(state_name(tag))
                        .color(state_color(tag))
                        .strong()
                        .size(15.0),
                );
                ui.label(egui::RichText::new(format!("faults {faults}")).color(INK));
                ui.label(format!("link {link_age} ms"));
                ui.separator();
                ui.label(egui::RichText::new(&self.status).color(MUTED));
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    let connected = self.link.is_some();
                    let label = if connected { "Disconnect" } else { "Connect" };
                    if ui.button(label).clicked() {
                        if connected {
                            self.disconnect();
                        } else {
                            self.connect();
                        }
                    }
                });
            });
        });
    }

    fn control_panel(&mut self, ui: &mut egui::Ui) {
        egui::Panel::left("controls")
            .default_size(288.0)
            .show(ui, |ui| {
                ui.heading("Link");
                if self.link.is_none() {
                    egui::ComboBox::from_label("Port")
                        .selected_text(&self.selected_port)
                        .show_ui(ui, |ui| {
                            for port in &self.ports {
                                ui.selectable_value(&mut self.selected_port, port.clone(), port);
                            }
                        });
                    if ui.button("Open console").clicked() {
                        self.connect();
                    }
                } else {
                    ui.monospace(&self.selected_port);
                }
                ui.separator();

                ui.heading("Control");
                ui.colored_label(
                    ORANGE,
                    "ARM comes only from the transmitter. USB never arms.",
                );
                let was_operator = self.operator;
                ui.checkbox(&mut self.operator, "Operator consent");
                if self.operator != was_operator {
                    self.send(if self.operator {
                        "OPERATOR ON"
                    } else {
                        "OPERATOR OFF"
                    });
                }
                ui.add(egui::Slider::new(&mut self.throttle, -1000.0..=1000.0).text("Throttle"));
                ui.add(egui::Slider::new(&mut self.steer, -1000.0..=1000.0).text("Steer"));
                ui.horizontal(|ui| {
                    if ui
                        .add_enabled(self.operator, egui::Button::new("Send setpoint"))
                        .clicked()
                    {
                        self.send(&format!("SET {} {}", self.throttle, self.steer));
                    }
                    if ui.button("Zero").clicked() {
                        self.throttle = 0.0;
                        self.steer = 0.0;
                        if self.operator {
                            self.send("SET 0 0");
                        }
                    }
                });
                ui.horizontal(|ui| {
                    if ui.button("Ping").clicked() {
                        self.send("PING");
                    }
                    if ui.button("Status").clicked() {
                        self.send("STATUS");
                    }
                });
                ui.separator();

                ui.heading("Radio / setpoints");
                let core = self.state.core.unwrap_or_default();
                self.readout(ui, "Operator", if core.operator { "on" } else { "off" });
                self.readout(
                    ui,
                    "Setpoint",
                    if core.has_setpoint { "present" } else { "none" }.to_owned(),
                );
                self.readout(ui, "Throttle", format!("{:.0}", core.throttle));
                self.readout(ui, "Steer", format!("{:.0}", core.steer));
                self.readout(ui, "Age", format!("{} ms", core.setpoint_age_ms));
                self.readout(ui, "Arm attempts", core.arm_attempts.to_string());
                ui.colored_label(MUTED, "Raw CRSF channels are not sent over USB.");
            });
    }

    fn readout(&self, ui: &mut egui::Ui, label: &str, value: impl Into<String>) {
        ui.horizontal(|ui| {
            ui.label(egui::RichText::new(label).color(MUTED));
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                ui.label(
                    egui::RichText::new(value.into())
                        .text_style(egui::TextStyle::Monospace)
                        .color(INK),
                );
            });
        });
    }

    fn plots(&mut self, ui: &mut egui::Ui) {
        egui::CentralPanel::default().show(ui, |ui| {
            ui.heading("Attitude and drive");
            ui.separator();
            egui::Grid::new("metrics")
                .num_columns(2)
                .spacing([14.0, 10.0])
                .show(ui, |ui| {
                    self.attitude_plot(ui);
                    self.gyro_plot(ui);
                    ui.end_row();
                    self.drive_plot(ui);
                    self.power_panel(ui);
                });
        });
    }

    fn line(&self, values: Vec<[f64; 2]>, name: &str, color: Color32) -> Line<'_> {
        Line::new(name.to_owned(), PlotPoints::from(values))
            .color(color)
            .width(1.6)
    }

    fn attitude_plot(&self, ui: &mut egui::Ui) {
        let samples: Vec<[f64; 2]> = self
            .history
            .samples()
            .map(|sample| [sample.t, sample.pitch_deg as f64])
            .collect();
        let roll: Vec<[f64; 2]> = self
            .history
            .samples()
            .map(|sample| [sample.t, sample.roll_deg as f64])
            .collect();
        Plot::new("attitude").height(190.0).show(ui, |plot_ui| {
            plot_ui.line(self.line(samples, "pitch °", TEAL));
            plot_ui.line(self.line(roll, "roll °", ORANGE));
        });
    }

    fn gyro_plot(&self, ui: &mut egui::Ui) {
        let axes = [
            ("gyro x", 0, TEAL),
            ("gyro y", 1, ORANGE),
            ("gyro z", 2, AMBER),
        ];
        Plot::new("gyro").height(190.0).show(ui, |plot_ui| {
            for (name, index, color) in axes {
                let points: Vec<[f64; 2]> = self
                    .history
                    .samples()
                    .map(|sample| [sample.t, f64::from(sample.gyro[index])])
                    .collect();
                plot_ui.line(self.line(points, name, color));
            }
        });
    }

    fn drive_plot(&self, ui: &mut egui::Ui) {
        let right: Vec<[f64; 2]> = self
            .history
            .samples()
            .map(|sample| [sample.t, f64::from(sample.speed_r_rpm)])
            .collect();
        let left: Vec<[f64; 2]> = self
            .history
            .samples()
            .map(|sample| [sample.t, f64::from(sample.speed_l_rpm)])
            .collect();
        Plot::new("drive").height(190.0).show(ui, |plot_ui| {
            plot_ui.line(self.line(right, "right rpm", TEAL));
            plot_ui.line(self.line(left, "left rpm", ORANGE));
        });
    }

    fn power_panel(&self, ui: &mut egui::Ui) {
        let latest = self.history.latest();
        ui.vertical(|ui| {
            ui.label(egui::RichText::new("Mainboard").strong());
            ui.add_space(12.0);
            ui.label("Battery");
            ui.label(
                egui::RichText::new(format!("{:.2} V", latest.battery_v))
                    .text_style(egui::TextStyle::Monospace)
                    .size(28.0)
                    .color(INK),
            );
            ui.add_space(10.0);
            ui.label("Board temperature");
            ui.label(
                egui::RichText::new(format!("{} °C", latest.board_temp_c as i32))
                    .text_style(egui::TextStyle::Monospace)
                    .size(22.0)
                    .color(MUTED),
            );
            ui.add_space(10.0);
            ui.separator();
            ui.label(egui::RichText::new("Grid").color(GRID));
        });
    }

    fn events(&mut self, ui: &mut egui::Ui) {
        egui::Panel::bottom("events")
            .default_size(190.0)
            .show(ui, |ui| {
                ui.horizontal(|ui| {
                    ui.heading("Events");
                    ui.checkbox(&mut self.errors_only, "Warnings and errors only");
                });
                egui::ScrollArea::vertical()
                    .stick_to_bottom(true)
                    .show(ui, |ui| {
                        for entry in self.state.logs() {
                            if self.errors_only && !matches!(entry.level, 'W' | 'E') {
                                continue;
                            }
                            let color = match entry.level {
                                'E' => ORANGE,
                                'W' => AMBER,
                                _ => MUTED,
                            };
                            ui.horizontal(|ui| {
                                ui.label(
                                    egui::RichText::new(format!("{}", entry.level))
                                        .color(color)
                                        .strong(),
                                );
                                ui.label(
                                    egui::RichText::new(&entry.message)
                                        .text_style(egui::TextStyle::Monospace),
                                );
                            });
                        }
                    });
            });
    }
}

impl Default for BenchApp {
    fn default() -> Self {
        Self::new()
    }
}

impl eframe::App for BenchApp {
    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        self.drain_events();
        self.status_bar(ui);
        self.events(ui);
        self.control_panel(ui);
        self.plots(ui);
        if self.link.is_some() {
            ui.ctx()
                .request_repaint_after(std::time::Duration::from_millis(100));
        }
    }
}
