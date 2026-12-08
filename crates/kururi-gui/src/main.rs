#![cfg_attr(not(debug_assertions), windows_subsystem = "windows")]

mod app;
mod fonts;
mod i18n_ui;
mod panels;
mod state;
mod worker;

use crate::app::KururiApp;

fn main() -> eframe::Result {
    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_title("Kururi — MMD Motion & Camera Sizing")
            .with_inner_size([1180.0, 780.0])
            .with_min_inner_size([860.0, 580.0])
            .with_drag_and_drop(true),
        ..Default::default()
    };

    eframe::run_native(
        "Kururi",
        options,
        Box::new(|cc| Ok(Box::new(KururiApp::new(cc)))),
    )
}
