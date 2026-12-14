//! Native egui rendering for the warehouse map and fleet telemetry.

use crate::network::{ConnectionEvent, spawn_connection};
use eframe::egui::{
    self, Align, Align2, Color32, CornerRadius, FontFamily, FontId, Frame, Layout, Margin, Pos2,
    Rect, RichText, Sense, Shape, Stroke, StrokeKind, Vec2,
};
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::Receiver;
use std::sync::Arc;
use warehouse_core::{
    GridPos, KinematicState, PackageStatus, Robot, RobotStatus, SimulationSnapshot, Tile,
};
use warehouse_protocol::ServerHello;

const BACKGROUND: Color32 = Color32::from_rgb(6, 15, 23);
const PANEL: Color32 = Color32::from_rgb(11, 26, 37);
const PANEL_RAISED: Color32 = Color32::from_rgb(15, 34, 47);
const BORDER: Color32 = Color32::from_rgb(31, 59, 74);
const TEXT: Color32 = Color32::from_rgb(232, 241, 244);
const MUTED: Color32 = Color32::from_rgb(121, 148, 160);
const ORANGE: Color32 = Color32::from_rgb(255, 151, 68);
const TEAL: Color32 = Color32::from_rgb(57, 212, 192);
const BLUE: Color32 = Color32::from_rgb(75, 169, 255);
const VIOLET: Color32 = Color32::from_rgb(176, 132, 255);
const YELLOW: Color32 = Color32::from_rgb(244, 206, 84);
const CORAL: Color32 = Color32::from_rgb(255, 109, 111);
const ROBOT_COLORS: [Color32; 6] = [ORANGE, BLUE, VIOLET, TEAL, YELLOW, CORAL];

/// Native application state. Network I/O runs off the render thread so a
/// disconnected or delayed stream never blocks the GUI.
pub struct WarehouseApp {
    events: Receiver<ConnectionEvent>,
    snapshot: Option<SimulationSnapshot>,
    connection: String,
    server_hello: Option<ServerHello>,
    selected_robot: Option<u32>,
    show_routes: bool,
    screenshot_path: Option<PathBuf>,
    screenshot_requested: bool,
    screenshot_saved: Arc<AtomicBool>,
    frames_rendered: u64,
}

impl WarehouseApp {
    /// Creates the viewer and starts its reconnecting TCP client.
    pub fn new(address: String, screenshot_path: Option<PathBuf>) -> Self {
        Self {
            events: spawn_connection(address),
            snapshot: None,
            connection: "CONNECTING".to_owned(),
            server_hello: None,
            selected_robot: None,
            show_routes: true,
            screenshot_path,
            screenshot_requested: false,
            screenshot_saved: Arc::new(AtomicBool::new(false)),
            frames_rendered: 0,
        }
    }

    /// Creates a deterministic offline frame for headless rendering and
    /// visual-regression checks. The map and renderer are the same code used
    /// by the live client.
    pub fn offline(snapshot: SimulationSnapshot) -> Self {
        let (_sender, receiver) = std::sync::mpsc::channel();
        let selected_robot = snapshot.robots.first().map(|robot| robot.id);
        Self {
            events: receiver,
            snapshot: Some(snapshot),
            connection: "CAPTURE".to_owned(),
            server_hello: None,
            selected_robot,
            show_routes: true,
            screenshot_path: None,
            screenshot_requested: false,
            screenshot_saved: Arc::new(AtomicBool::new(false)),
            frames_rendered: 0,
        }
    }

    fn drain_network(&mut self) {
        while let Ok(event) = self.events.try_recv() {
            match event {
                ConnectionEvent::Status(status) => self.connection = status,
                ConnectionEvent::Snapshot(snapshot) => {
                    if self.selected_robot.is_none() {
                        self.selected_robot = snapshot.robots.first().map(|robot| robot.id);
                    }
                    self.snapshot = Some(*snapshot);
                }
                ConnectionEvent::Hello(hello) => self.server_hello = Some(hello),
            }
        }
    }

    fn maybe_capture(&mut self, context: &egui::Context) {
        if self.screenshot_saved.load(Ordering::Relaxed) {
            context.send_viewport_cmd(egui::ViewportCommand::Close);
            return;
        }
        if self.screenshot_requested
            || self.snapshot.is_none()
            || self.frames_rendered < 12
        {
            return;
        }
        let Some(path) = self.screenshot_path.clone() else {
            return;
        };
        self.screenshot_requested = true;
        let saved = self.screenshot_saved.clone();
        let callback_context = context.clone();
        context.request_screenshot(move |image| {
            let mut rgba = Vec::with_capacity(image.pixels.len() * 4);
            for pixel in &image.pixels {
                rgba.extend_from_slice(&[pixel.r(), pixel.g(), pixel.b(), pixel.a()]);
            }
            let result = image::save_buffer_with_format(
                &path,
                &rgba,
                image.size[0] as u32,
                image.size[1] as u32,
                image::ExtendedColorType::Rgba8,
                image::ImageFormat::Png,
            );
            if let Err(error) = result {
                eprintln!("could not save viewer screenshot: {error}");
            }
            saved.store(true, Ordering::Relaxed);
            callback_context.request_repaint();
        });
    }
}

impl eframe::App for WarehouseApp {
    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        self.frames_rendered += 1;
        self.drain_network();
        let context = ui.ctx().clone();
        context.request_repaint_after(std::time::Duration::from_millis(40));
        configure_style(&context);

        egui::Panel::top("header")
            .exact_size(72.0)
            .frame(
                Frame::NONE
                    .fill(BACKGROUND)
                    .inner_margin(Margin::symmetric(28, 14)),
            )
            .show(ui, |ui| self.header(ui));

        egui::Panel::right("telemetry")
            .exact_size(286.0)
            .resizable(false)
            .frame(
                Frame::NONE
                    .fill(PANEL)
                    .inner_margin(Margin::same(22))
                    .stroke(Stroke::new(1.0, BORDER)),
            )
            .show(ui, |ui| self.telemetry(ui));

        egui::CentralPanel::default()
            .frame(Frame::NONE.fill(BACKGROUND).inner_margin(Margin::same(20)))
            .show(ui, |ui| self.map(ui));

        self.maybe_capture(&context);
    }
}

impl WarehouseApp {
    fn header(&self, ui: &mut egui::Ui) {
        ui.horizontal(|ui| {
            let (logo_rect, _) = ui.allocate_exact_size(Vec2::new(7.0, 40.0), Sense::hover());
            ui.painter().rect_filled(logo_rect, CornerRadius::same(3), ORANGE);
            ui.add_space(12.0);
            ui.vertical(|ui| {
                ui.label(
                    RichText::new("SMART WAREHOUSE")
                        .font(FontId::new(21.0, FontFamily::Proportional))
                        .strong()
                        .color(TEXT),
                );
                ui.label(
                    RichText::new("LIVE FLEET OPERATIONS")
                        .font(FontId::new(11.0, FontFamily::Monospace))
                        .color(MUTED),
                );
            });
            ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                let connected = self.connection == "CONNECTED";
                let captured = self.connection == "CAPTURE";
                let color = if connected || captured { TEAL } else { ORANGE };
                let connection_label = if connected {
                    "LIVE 20 Hz"
                } else if captured {
                    "CAPTURED STATE"
                } else {
                    "RECONNECTING"
                };
                ui.label(
                    RichText::new(connection_label)
                        .font(FontId::new(11.0, FontFamily::Monospace))
                        .strong()
                        .color(color),
                );
                let (dot, _) = ui.allocate_exact_size(Vec2::splat(8.0), Sense::hover());
                ui.painter().circle_filled(dot.center(), 4.0, color);
                ui.add_space(12.0);
                if let Some(snapshot) = &self.snapshot {
                    ui.label(
                        RichText::new(format!("T+{:05.1}s", snapshot.sim_time))
                            .font(FontId::new(12.0, FontFamily::Monospace))
                            .color(MUTED),
                    );
                }
            });
        });
    }

    fn telemetry(&mut self, ui: &mut egui::Ui) {
        let Some(snapshot) = self.snapshot.clone() else {
            ui.add_space(36.0);
            ui.label(
                RichText::new("WAITING FOR STATE")
                    .font(FontId::new(12.0, FontFamily::Monospace))
                    .color(ORANGE),
            );
            ui.add_space(8.0);
            ui.label(
                RichText::new(&self.connection)
                    .font(FontId::new(12.0, FontFamily::Proportional))
                    .color(MUTED),
            );
            return;
        };

        ui.label(section_label("DELIVERED"));
        ui.add_space(2.0);
        ui.horizontal(|ui| {
            ui.label(
                RichText::new(format!("{:02}", snapshot.stats.delivered))
                    .font(FontId::new(48.0, FontFamily::Monospace))
                    .strong()
                    .color(TEXT),
            );
            ui.add_space(8.0);
            ui.label(
                RichText::new(format!("/ {:02}", snapshot.packages.len()))
                    .font(FontId::new(17.0, FontFamily::Monospace))
                    .color(MUTED),
            );
        });
        ui.add_space(12.0);
        let progress = snapshot.stats.delivered as f32 / snapshot.packages.len().max(1) as f32;
        let (bar, _) = ui.allocate_exact_size(Vec2::new(ui.available_width(), 5.0), Sense::hover());
        ui.painter().rect_filled(bar, CornerRadius::same(3), PANEL_RAISED);
        let filled = Rect::from_min_size(bar.min, Vec2::new(bar.width() * progress, bar.height()));
        ui.painter().rect_filled(filled, CornerRadius::same(3), TEAL);

        ui.add_space(24.0);
        ui.horizontal(|ui| {
            metric(ui, "QUEUE", snapshot.stats.waiting, ORANGE);
            ui.add_space(16.0);
            metric(ui, "ACTIVE", snapshot.stats.in_transit + snapshot.stats.en_route_pickup, BLUE);
        });

        ui.add_space(26.0);
        ui.label(section_label("ROBOTS"));
        ui.add_space(8.0);
        for robot in &snapshot.robots {
            self.robot_row(ui, robot);
            ui.add_space(5.0);
        }

        ui.add_space(15.0);
        ui.separator();
        ui.add_space(12.0);
        ui.label(section_label("SELECTED UNIT"));
        ui.add_space(6.0);
        if let Some(robot) = self.selected_robot.and_then(|id| {
            snapshot.robots.iter().find(|robot| robot.id == id)
        }) {
            ui.label(
                RichText::new(format!("ROBOT {:02}", robot.id))
                    .font(FontId::new(18.0, FontFamily::Monospace))
                    .strong()
                    .color(robot_color(robot.id)),
            );
            ui.label(
                RichText::new(robot_status(robot.status))
                    .font(FontId::new(12.0, FontFamily::Proportional))
                    .color(TEXT),
            );
            if let Some(package_id) = robot.package_id {
                ui.label(
                    RichText::new(format!("PACKAGE #{package_id}  /  {} WAYPOINTS", robot.route.len()))
                        .font(FontId::new(11.0, FontFamily::Monospace))
                        .color(MUTED),
                );
            } else {
                ui.label(
                    RichText::new("AWAITING ASSIGNMENT")
                        .font(FontId::new(11.0, FontFamily::Monospace))
                        .color(MUTED),
                );
            }
            let speed = robot.position.vx.hypot(robot.position.vy);
            ui.label(
                RichText::new(format!("VELOCITY  {speed:.2} CELL/S"))
                    .font(FontId::new(11.0, FontFamily::Monospace))
                    .color(MUTED),
            );
        }

        ui.with_layout(Layout::bottom_up(Align::LEFT), |ui| {
            let protocol = self
                .server_hello
                .as_ref()
                .map(|hello| format!("PROTOCOL v{}  /  TICK {} Hz", hello.protocol_version, hello.tick_rate_hz))
                .unwrap_or_else(|| "PROTOCOL v1".to_owned());
            ui.label(
                RichText::new(format!(
                    "{protocol}\n{}  /  PRESSURE {:.2}",
                    snapshot.integrator.label(),
                    snapshot.traffic_pressure
                ))
                .font(FontId::new(10.0, FontFamily::Monospace))
                .color(MUTED),
            );
            ui.add_space(7.0);
            ui.checkbox(&mut self.show_routes, "SHOW ROUTES");
        });
    }

    fn robot_row(&mut self, ui: &mut egui::Ui, robot: &Robot) {
        let selected = self.selected_robot == Some(robot.id);
        let desired = Vec2::new(ui.available_width(), 31.0);
        let (rect, response) = ui.allocate_exact_size(desired, Sense::click());
        if response.clicked() {
            self.selected_robot = Some(robot.id);
        }
        if response.hovered() || selected {
            ui.painter().rect_filled(
                rect,
                CornerRadius::same(6),
                if selected { PANEL_RAISED } else { Color32::from_rgb(13, 32, 43) },
            );
        }
        ui.painter().circle_filled(
            Pos2::new(rect.left() + 10.0, rect.center().y),
            5.0,
            robot_color(robot.id),
        );
        ui.painter().text(
            Pos2::new(rect.left() + 25.0, rect.center().y),
            Align2::LEFT_CENTER,
            format!("R{:02}", robot.id),
            FontId::new(12.0, FontFamily::Monospace),
            TEXT,
        );
        ui.painter().text(
            Pos2::new(rect.right() - 8.0, rect.center().y),
            Align2::RIGHT_CENTER,
            robot_status(robot.status),
            FontId::new(10.0, FontFamily::Monospace),
            if robot.status == RobotStatus::Idle { MUTED } else { robot_color(robot.id) },
        );
    }

    fn map(&mut self, ui: &mut egui::Ui) {
        let Some(snapshot) = self.snapshot.clone() else {
            ui.centered_and_justified(|ui| {
                ui.spinner();
            });
            return;
        };
        ui.horizontal(|ui| {
            ui.vertical(|ui| {
                ui.label(
                    RichText::new("WAREHOUSE FLOOR")
                        .font(FontId::new(22.0, FontFamily::Proportional))
                        .strong()
                        .color(TEXT),
                );
                ui.label(
                    RichText::new("A* ROUTING  /  NAVIER PRESSURE FIELD  /  VELOCITY VERLET")
                        .font(FontId::new(10.0, FontFamily::Monospace))
                        .color(MUTED),
                );
            });
            ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                legend(ui, "DELIVERY", TEAL, false);
                legend(ui, "PICKUP", ORANGE, true);
                legend(ui, "RACK", MUTED, false);
            });
        });
        ui.add_space(11.0);

        let available = ui.available_rect_before_wrap();
        let rows = snapshot.warehouse.rows() as f32;
        let columns = snapshot.warehouse.columns() as f32;
        let tile = ((available.width() - 12.0) / columns)
            .min((available.height() - 12.0) / rows)
            .floor()
            .max(4.0);
        let board_size = Vec2::new(columns * tile, rows * tile);
        let board = Rect::from_center_size(available.center(), board_size);
        let painter = ui.painter_at(available);
        painter.rect_filled(board.expand(8.0), CornerRadius::same(12), PANEL);
        painter.rect_stroke(
            board.expand(8.0),
            CornerRadius::same(12),
            Stroke::new(1.0, BORDER),
            StrokeKind::Inside,
        );

        for (index, category) in snapshot.warehouse.tiles().iter().enumerate() {
            let row = index / snapshot.warehouse.columns();
            let column = index % snapshot.warehouse.columns();
            let tile_rect = Rect::from_min_size(
                Pos2::new(
                    board.left() + column as f32 * tile,
                    board.top() + row as f32 * tile,
                ),
                Vec2::splat(tile - 1.0),
            );
            draw_tile(&painter, tile_rect, *category);
        }

        for package in &snapshot.packages {
            if package.status == PackageStatus::Waiting {
                draw_package(&painter, board, tile, package.pickup, ORANGE, 0.65);
            }
        }

        for robot in &snapshot.robots {
            if self.show_routes && !robot.route.is_empty() {
                let mut points = Vec::with_capacity(robot.route.len() + 1);
                points.push(map_point(board, tile, robot.position));
                points.extend(
                    robot
                        .route
                        .iter()
                        .map(|position| grid_point(board, tile, *position)),
                );
                let color = robot_color(robot.id).gamma_multiply(0.60);
                painter.add(Shape::line(points, Stroke::new(1.4, color)));
            }
        }

        for robot in &snapshot.robots {
            draw_robot(
                &painter,
                board,
                tile,
                robot,
                self.selected_robot == Some(robot.id),
            );
        }

        let click_position = ui.input(|input| {
            input
                .pointer
                .primary_clicked()
                .then(|| input.pointer.interact_pos())
                .flatten()
        });
        if let Some(click) = click_position
            && let Some(robot) = snapshot.robots.iter().find(|robot| {
                map_point(board, tile, robot.position).distance(click) < tile * 0.42
            })
        {
            self.selected_robot = Some(robot.id);
        }
    }
}

fn configure_style(context: &egui::Context) {
    let mut visuals = egui::Visuals::dark();
    visuals.panel_fill = PANEL;
    visuals.window_fill = PANEL;
    visuals.extreme_bg_color = BACKGROUND;
    visuals.faint_bg_color = PANEL_RAISED;
    visuals.widgets.inactive.fg_stroke = Stroke::new(1.0, MUTED);
    visuals.widgets.hovered.fg_stroke = Stroke::new(1.0, TEXT);
    visuals.selection.bg_fill = ORANGE.gamma_multiply(0.35);
    visuals.selection.stroke = Stroke::new(1.0, ORANGE);
    context.set_visuals(visuals);
    context.global_style_mut(|style| {
        style.spacing.item_spacing = Vec2::new(8.0, 5.0);
        style.text_styles.insert(
            egui::TextStyle::Body,
            FontId::new(13.0, FontFamily::Proportional),
        );
    });
}

fn section_label(text: &str) -> RichText {
    RichText::new(text)
        .font(FontId::new(10.0, FontFamily::Monospace))
        .strong()
        .color(MUTED)
}

fn metric(ui: &mut egui::Ui, label: &str, value: usize, color: Color32) {
    ui.vertical(|ui| {
        ui.label(section_label(label));
        ui.label(
            RichText::new(format!("{value:02}"))
                .font(FontId::new(25.0, FontFamily::Monospace))
                .strong()
                .color(color),
        );
    });
}

fn legend(ui: &mut egui::Ui, label: &str, color: Color32, diamond: bool) {
    ui.label(
        RichText::new(label)
            .font(FontId::new(9.0, FontFamily::Monospace))
            .color(MUTED),
    );
    let (rect, _) = ui.allocate_exact_size(Vec2::splat(8.0), Sense::hover());
    if diamond {
        let center = rect.center();
        let radius = 3.5;
        ui.painter().add(Shape::convex_polygon(
            vec![
                center + Vec2::new(0.0, -radius),
                center + Vec2::new(radius, 0.0),
                center + Vec2::new(0.0, radius),
                center + Vec2::new(-radius, 0.0),
            ],
            color,
            Stroke::NONE,
        ));
    } else {
        ui.painter().circle_filled(rect.center(), 3.5, color);
    }
}

fn robot_status(status: RobotStatus) -> &'static str {
    match status {
        RobotStatus::Idle => "IDLE",
        RobotStatus::ToPickup => "PICKUP",
        RobotStatus::ToDelivery => "DELIVER",
    }
}

fn robot_color(id: u32) -> Color32 {
    ROBOT_COLORS[(id as usize).saturating_sub(1) % ROBOT_COLORS.len()]
}

fn grid_point(board: Rect, tile: f32, position: GridPos) -> Pos2 {
    Pos2::new(
        board.left() + (position.column as f32 + 0.5) * tile,
        board.top() + (position.row as f32 + 0.5) * tile,
    )
}

fn map_point(board: Rect, tile: f32, position: KinematicState) -> Pos2 {
    Pos2::new(
        board.left() + position.x as f32 * tile,
        board.top() + position.y as f32 * tile,
    )
}

fn draw_tile(painter: &egui::Painter, rect: Rect, category: Tile) {
    match category {
        Tile::Floor => {
            painter.rect_filled(rect, CornerRadius::ZERO, Color32::from_rgb(8, 24, 34));
            painter.rect_stroke(
                rect,
                CornerRadius::ZERO,
                Stroke::new(0.45, Color32::from_rgb(19, 42, 54)),
                StrokeKind::Inside,
            );
        }
        Tile::Obstacle => {
            painter.rect_filled(rect.shrink(1.0), CornerRadius::same(2), Color32::from_rgb(28, 50, 62));
            let center = rect.center();
            painter.line_segment(
                [
                    Pos2::new(center.x, rect.top() + 3.0),
                    Pos2::new(center.x, rect.bottom() - 3.0),
                ],
                Stroke::new(1.0, Color32::from_rgb(48, 77, 89)),
            );
        }
        Tile::PickupPoint | Tile::DeliveryPoint => {
            painter.rect_filled(rect, CornerRadius::ZERO, Color32::from_rgb(8, 29, 37));
            let color = if category == Tile::PickupPoint { ORANGE } else { TEAL };
            painter.rect_stroke(
                rect.shrink(3.0),
                CornerRadius::same(3),
                Stroke::new(1.2, color.gamma_multiply(0.65)),
                StrokeKind::Inside,
            );
            let center = rect.center();
            if category == Tile::DeliveryPoint {
                painter.circle_stroke(center, rect.width() * 0.17, Stroke::new(1.7, color));
                painter.circle_filled(center, 1.7, color);
            } else {
                painter.rect_filled(
                    Rect::from_center_size(center, Vec2::splat(rect.width() * 0.29)),
                    CornerRadius::same(1),
                    color.gamma_multiply(0.8),
                );
            }
        }
    }
}

fn draw_package(
    painter: &egui::Painter,
    board: Rect,
    tile: f32,
    position: GridPos,
    color: Color32,
    scale: f32,
) {
    let center = grid_point(board, tile, position) + Vec2::splat(tile * 0.25);
    let size = tile * 0.20 * scale;
    painter.rect_filled(
        Rect::from_center_size(center, Vec2::splat(size)),
        CornerRadius::same(1),
        color,
    );
}

fn draw_robot(
    painter: &egui::Painter,
    board: Rect,
    tile: f32,
    robot: &Robot,
    selected: bool,
) {
    let center = map_point(board, tile, robot.position);
    let radius = (tile * 0.31).clamp(5.0, 13.0);
    let color = robot_color(robot.id);
    painter.circle_filled(center + Vec2::new(1.5, 2.5), radius + 2.0, Color32::from_black_alpha(110));
    if selected {
        painter.circle_stroke(center, radius + 4.0, Stroke::new(2.0, TEXT));
    }
    painter.circle_filled(center, radius, color);
    painter.circle_filled(center, radius * 0.48, Color32::from_rgb(9, 23, 32));
    painter.text(
        center,
        Align2::CENTER_CENTER,
        robot.id.to_string(),
        FontId::new((radius * 0.92).max(8.0), FontFamily::Monospace),
        color,
    );
    if robot.status == RobotStatus::ToDelivery {
        let package_center = center + Vec2::new(radius * 1.0, -radius * 0.85);
        painter.rect_filled(
            Rect::from_center_size(package_center, Vec2::splat(radius * 0.65)),
            CornerRadius::same(2),
            ORANGE,
        );
    }
}
