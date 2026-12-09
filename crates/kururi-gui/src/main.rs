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

use std::sync::Arc;

use kururi_core::Locale;

use crate::app::KururiApp;

const LOGO_PNG_BYTES: &[u8] = include_bytes!("../../../assets/logo_256.png");

/// Decodes the embedded 256×256 Kururi PNG logo into RGBA8 pixels.
pub fn load_logo_rgba() -> Option<(Vec<u8>, u32, u32)> {
    let img = image::load_from_memory_with_format(LOGO_PNG_BYTES, image::ImageFormat::Png).ok()?;
    let rgba = img.to_rgba8();
    let (w, h) = rgba.dimensions();
    Some((rgba.into_raw(), w, h))
}

fn main() -> eframe::Result {
    let locale = Locale::detect();
    rust_i18n::set_locale(locale.code());
    let mut viewport = egui::ViewportBuilder::default()
        .with_title(tr!("app_title"))
        .with_inner_size([1180.0, 780.0])
        .with_min_inner_size([860.0, 580.0])
        .with_drag_and_drop(true);

    if let Some((rgba, width, height)) = load_logo_rgba() {
        viewport = viewport.with_icon(Arc::new(egui::IconData {
            rgba,
            width,
            height,
        }));
    }

    let options = eframe::NativeOptions {
        viewport,
        ..Default::default()
    };

    eframe::run_native(
        "Kururi",
        options,
        Box::new(|cc| Ok(Box::new(KururiApp::new(cc)))),
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn embedded_logo_decodes_to_256_rgba() {
        let (rgba, w, h) = load_logo_rgba().expect("valid embedded PNG logo");
        assert_eq!((w, h), (256, 256));
        assert_eq!(rgba.len(), 256 * 256 * 4);
    }
}
