//! Native `egui` viewer for the Smart Warehouse simulation.
//!
//! Run `warehouse-viewer --server 127.0.0.1:9001` for the interactive client.
//! Supplying `--snapshot PATH` renders the live stream and requests one native
//! framebuffer capture, which is useful for documentation and CI evidence.

use std::error::Error;
use std::path::PathBuf;
use warehouse_viewer::ui::WarehouseApp;

fn main() -> Result<(), Box<dyn Error>> {
    let mut server = "127.0.0.1:9001".to_owned();
    let mut screenshot_path = None;
    let mut args = std::env::args().skip(1);
    while let Some(argument) = args.next() {
        match argument.as_str() {
            "--server" => server = args.next().ok_or("--server requires ADDRESS")?,
            "--snapshot" => {
                screenshot_path =
                    Some(PathBuf::from(args.next().ok_or("--snapshot requires PATH")?));
            }
            "--help" | "-h" => {
                println!(
                    "Smart Warehouse viewer\n\n\
                     Usage: warehouse-viewer [--server ADDRESS] [--snapshot PATH]\n\n\
                     --server   simulation server (default 127.0.0.1:9001)\n\
                     --snapshot save one live viewport PNG and exit"
                );
                return Ok(());
            }
            unknown => return Err(format!("unknown argument: {unknown}").into()),
        }
    }

    let options = eframe::NativeOptions {
        viewport: eframe::egui::ViewportBuilder::default()
            .with_title("Smart Warehouse | Live Fleet")
            .with_inner_size([1280.0, 800.0])
            .with_min_inner_size([980.0, 640.0]),
        centered: true,
        ..Default::default()
    };
    eframe::run_native(
        "Smart Warehouse",
        options,
        Box::new(move |_creation| {
            Ok(Box::new(WarehouseApp::new(
                server.clone(),
                screenshot_path.clone(),
            )) as Box<dyn eframe::App>)
        }),
    )?;
    Ok(())
}
