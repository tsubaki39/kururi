#![cfg_attr(not(debug_assertions), windows_subsystem = "windows")]

rust_i18n::i18n!("../../locales/gui", fallback = "en-US");

/// Concise UI translation helper returning `&str` directly for `egui` widgets.
macro_rules! tr {
    ($($tt:tt)*) => {
        &*rust_i18n::t!($($tt)*)
    };
}

mod app;
mod fonts;
mod panels;
mod state;
mod theme;
mod worker;

use kururi_core::Locale;

use crate::app::KururiApp;

fn main() -> eframe::Result {
    rust_i18n::set_locale(Locale::default().code());
    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_title(tr!("app_title"))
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
