//! Connects to a running server and renders one `egui` viewport headlessly.
//!
//! This tool is useful when a desktop window server is unavailable. It reads a
//! real authoritative snapshot over the same TCP protocol as the interactive
//! client, runs the same native view tree through `egui_kittest`, and writes a
//! PNG for documentation or visual inspection.

use eframe::egui::{
    Color32, TextureId,
    epaint::{ImageData, Primitive, Vertex},
};
use egui_kittest::TestRenderer;
use std::error::Error;
use std::collections::HashMap;
use std::io::{BufRead, BufReader, Write};
use std::path::PathBuf;
use warehouse_viewer::ui::WarehouseApp;
use warehouse_protocol::{ClientMessage, PROTOCOL_VERSION, ServerMessage};

fn main() -> Result<(), Box<dyn Error>> {
    let mut server = "127.0.0.1:9001".to_owned();
    let mut output = PathBuf::from("outputs/warehouse-live.png");
    let mut args = std::env::args().skip(1);
    while let Some(argument) = args.next() {
        match argument.as_str() {
            "--server" => server = args.next().ok_or("--server requires ADDRESS")?,
            "--output" => output = PathBuf::from(args.next().ok_or("--output requires PATH")?),
            unknown => return Err(format!("unknown argument: {unknown}").into()),
        }
    }

    let mut stream = std::net::TcpStream::connect(&server)?;
    let subscribe = ClientMessage::Subscribe {
        protocol_version: PROTOCOL_VERSION,
        client_name: "warehouse-headless-capture".to_owned(),
    };
    stream.write_all(subscribe.to_line()?.as_bytes())?;

    let mut snapshot = None;
    for line in BufReader::new(stream).lines() {
        let Ok(message) = ServerMessage::from_json(&line?) else {
            continue;
        };
        if let ServerMessage::Snapshot(state) = message {
            snapshot = Some(state);
            break;
        }
    }
    let snapshot = snapshot.ok_or("server closed before sending a snapshot")?;

    let mut harness = egui_kittest::Harness::builder()
        .with_size(eframe::egui::Vec2::new(1280.0, 800.0))
        .with_render_cursor(false)
        .renderer(SoftwareRenderer::default())
        .build_eframe(|_| WarehouseApp::offline(snapshot));
    harness.step();
    harness.step();
    let image = harness.render()?;
    if let Some(parent) = output.parent() {
        std::fs::create_dir_all(parent)?;
    }
    image.save(&output)?;
    println!("captured {}x{} view to {}", image.width(), image.height(), output.display());
    Ok(())
}

/// Software `egui` renderer used when headless CI has no GPU adapter.
///
/// The implementation rasterizes epaint's textured triangles into a CPU image.
/// It honors clip rectangles, texture-atlas updates, premultiplied alpha, and
/// bilinear font sampling. The image therefore comes from the actual egui view
/// tree rather than a separate mock drawing.
#[derive(Default)]
struct SoftwareRenderer {
    textures: HashMap<TextureId, CpuTexture>,
}

struct CpuTexture {
    size: [usize; 2],
    pixels: Vec<Color32>,
}

impl TestRenderer for SoftwareRenderer {
    fn handle_delta(&mut self, delta: &mut eframe::egui::TexturesDelta) {
        for (id, updates) in delta.set.drain() {
            for update in updates {
                let ImageData::Color(image) = update.image;
                match update.pos {
                    None => {
                        self.textures.insert(
                            id,
                            CpuTexture {
                                size: image.size,
                                pixels: image.pixels.clone(),
                            },
                        );
                    }
                    Some([left, top]) => {
                        if let Some(texture) = self.textures.get_mut(&id) {
                            for y in 0..image.size[1] {
                                for x in 0..image.size[0] {
                                    let dx = left + x;
                                    let dy = top + y;
                                    if dx < texture.size[0] && dy < texture.size[1] {
                                        texture.pixels[dy * texture.size[0] + dx] =
                                            image.pixels[y * image.size[0] + x];
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }
        for id in delta.free.drain() {
            self.textures.remove(&id);
        }
    }

    fn render(
        &mut self,
        context: &eframe::egui::Context,
        output: &eframe::egui::FullOutput,
    ) -> Result<image::RgbaImage, String> {
        let scale = context.pixels_per_point();
        let size = context.content_rect().size() * scale;
        let width = size.x.round().max(1.0) as usize;
        let height = size.y.round().max(1.0) as usize;
        let mut frame = vec![[0_u8; 4]; width * height];
        let primitives = context.tessellate(output.shapes.clone(), scale);

        for clipped in primitives {
            let Primitive::Mesh(mesh) = clipped.primitive else {
                continue;
            };
            let clip_min = clipped.clip_rect.min * scale;
            let clip_max = clipped.clip_rect.max * scale;
            let clip = [
                clip_min.x.floor().max(0.0) as usize,
                clip_min.y.floor().max(0.0) as usize,
                clip_max.x.ceil().min(width as f32) as usize,
                clip_max.y.ceil().min(height as f32) as usize,
            ];
            let texture = self.textures.get(&mesh.texture_id);
            for triangle in mesh.indices.as_chunks::<3>().0 {
                let vertices = [
                    mesh.vertices[triangle[0] as usize],
                    mesh.vertices[triangle[1] as usize],
                    mesh.vertices[triangle[2] as usize],
                ];
                raster_triangle(&mut frame, width, height, clip, vertices, texture, scale);
            }
        }

        let mut image = image::RgbaImage::new(width as u32, height as u32);
        for (target, pixel) in image.pixels_mut().zip(frame) {
            let alpha = pixel[3];
            if alpha == 0 {
                *target = image::Rgba([0, 0, 0, 0]);
            } else {
                // The framebuffer stores premultiplied sRGBA. PNG expects
                // straight alpha. Most application pixels are opaque, while
                // feathered edges are restored here.
                let unpremultiply =
                    |channel: u8| ((u16::from(channel) * 255) / u16::from(alpha)).min(255) as u8;
                *target = image::Rgba([
                    unpremultiply(pixel[0]),
                    unpremultiply(pixel[1]),
                    unpremultiply(pixel[2]),
                    alpha,
                ]);
            }
        }
        Ok(image)
    }
}

#[allow(clippy::too_many_arguments)]
fn raster_triangle(
    frame: &mut [[u8; 4]],
    width: usize,
    height: usize,
    clip: [usize; 4],
    vertices: [Vertex; 3],
    texture: Option<&CpuTexture>,
    scale: f32,
) {
    let points = vertices.map(|vertex| vertex.pos * scale);
    let min_x = points
        .iter()
        .map(|point| point.x)
        .fold(f32::INFINITY, f32::min)
        .floor()
        .max(clip[0] as f32) as usize;
    let min_y = points
        .iter()
        .map(|point| point.y)
        .fold(f32::INFINITY, f32::min)
        .floor()
        .max(clip[1] as f32) as usize;
    let max_x = points
        .iter()
        .map(|point| point.x)
        .fold(f32::NEG_INFINITY, f32::max)
        .ceil()
        .min(clip[2] as f32) as usize;
    let max_y = points
        .iter()
        .map(|point| point.y)
        .fold(f32::NEG_INFINITY, f32::max)
        .ceil()
        .min(clip[3] as f32) as usize;
    let area = edge(points[0], points[1], points[2]);
    if area.abs() < f32::EPSILON {
        return;
    }

    for y in min_y..max_y.min(height) {
        for x in min_x..max_x.min(width) {
            let point = eframe::egui::pos2(x as f32 + 0.5, y as f32 + 0.5);
            let w0 = edge(points[1], points[2], point) / area;
            let w1 = edge(points[2], points[0], point) / area;
            let w2 = 1.0 - w0 - w1;
            if w0 >= -1e-4 && w1 >= -1e-4 && w2 >= -1e-4 {
                let uv = vertices[0].uv.to_vec2() * w0
                    + vertices[1].uv.to_vec2() * w1
                    + vertices[2].uv.to_vec2() * w2;
                let tint = interpolate_color(vertices, [w0, w1, w2]);
                let texel = texture
                    .map(|texture| sample_bilinear(texture, uv.x, uv.y))
                    .unwrap_or(Color32::WHITE);
                let src = [
                    multiply_channel(texel.r(), tint.r()),
                    multiply_channel(texel.g(), tint.g()),
                    multiply_channel(texel.b(), tint.b()),
                    multiply_channel(texel.a(), tint.a()),
                ];
                blend(&mut frame[y * width + x], src);
            }
        }
    }
}

fn edge(a: eframe::egui::Pos2, b: eframe::egui::Pos2, p: eframe::egui::Pos2) -> f32 {
    (p.x - a.x) * (b.y - a.y) - (p.y - a.y) * (b.x - a.x)
}

fn interpolate_color(vertices: [Vertex; 3], weights: [f32; 3]) -> Color32 {
    let components = [
        vertices[0].color.r(),
        vertices[0].color.g(),
        vertices[0].color.b(),
        vertices[0].color.a(),
    ];
    let channels: [u8; 4] = std::array::from_fn(|channel| {
        let first = components[channel] as f32 * weights[0];
        let second = vertices[1].color.to_array()[channel] as f32 * weights[1];
        let third = vertices[2].color.to_array()[channel] as f32 * weights[2];
        (first + second + third).round().clamp(0.0, 255.0) as u8
    });
    Color32::from_rgba_premultiplied(
        channels[0], channels[1], channels[2], channels[3],
    )
}

fn sample_bilinear(texture: &CpuTexture, u: f32, v: f32) -> Color32 {
    if texture.size[0] == 0 || texture.size[1] == 0 {
        return Color32::TRANSPARENT;
    }
    let x = (u.clamp(0.0, 1.0) * texture.size[0] as f32 - 0.5).max(0.0);
    let y = (v.clamp(0.0, 1.0) * texture.size[1] as f32 - 0.5).max(0.0);
    let x0 = x.floor() as usize;
    let y0 = y.floor() as usize;
    let x1 = (x0 + 1).min(texture.size[0] - 1);
    let y1 = (y0 + 1).min(texture.size[1] - 1);
    let x0 = x0.min(texture.size[0] - 1);
    let y0 = y0.min(texture.size[1] - 1);
    let tx = x.fract();
    let ty = y.fract();
    let sample = |sx: usize, sy: usize| texture.pixels[sy * texture.size[0] + sx].to_array();
    let a = sample(x0, y0);
    let b = sample(x1, y0);
    let c = sample(x0, y1);
    let d = sample(x1, y1);
    let channels: [u8; 4] = std::array::from_fn(|channel| {
        let top = a[channel] as f32 * (1.0 - tx) + b[channel] as f32 * tx;
        let bottom = c[channel] as f32 * (1.0 - tx) + d[channel] as f32 * tx;
        (top * (1.0 - ty) + bottom * ty).round() as u8
    });
    Color32::from_rgba_premultiplied(
        channels[0], channels[1], channels[2], channels[3],
    )
}

fn multiply_channel(texture: u8, tint: u8) -> u8 {
    ((u16::from(texture) * u16::from(tint) + 127) / 255) as u8
}

fn blend(destination: &mut [u8; 4], source: [u8; 4]) {
    let inverse = 255_u16 - u16::from(source[3]);
    for channel in 0..4 {
        destination[channel] = (u16::from(source[channel])
            + (u16::from(destination[channel]) * inverse + 127) / 255)
            .min(255) as u8;
    }
}
