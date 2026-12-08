use std::path::{Path, PathBuf};
use std::sync::Arc;

use egui::{FontData, FontDefinitions, FontFamily};

/// Candidate system CJK font files ordered by rendering quality and CJK coverage per OS.
fn candidate_cjk_font_paths() -> &'static [&'static str] {
    #[cfg(target_os = "windows")]
    {
        &[
            r"C:\Windows\Fonts\msyh.ttc",
            r"C:\Windows\Fonts\YuGothM.ttc",
            r"C:\Windows\Fonts\meiryo.ttc",
            r"C:\Windows\Fonts\msgothic.ttc",
            r"C:\Windows\Fonts\simhei.ttf",
        ]
    }
    #[cfg(target_os = "macos")]
    {
        &[
            "/System/Library/Fonts/PingFang.ttc",
            "/System/Library/Fonts/Hiragino Sans GB.ttc",
            "/System/Library/Fonts/ヒラギノ角ゴシック W3.ttc",
            "/Library/Fonts/Arial Unicode.ttf",
        ]
    }
    #[cfg(all(not(target_os = "windows"), not(target_os = "macos")))]
    {
        &[
            "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",
            "/usr/share/fonts/noto-cjk/NotoSansCJK-Regular.ttc",
            "/usr/share/fonts/truetype/noto/NotoSansCJK-Regular.ttc",
            "/usr/share/fonts/truetype/wqy/wqy-microhei.ttc",
        ]
    }
}

/// Finds the first readable system CJK font file on the current machine.
pub fn find_system_cjk_font() -> Option<PathBuf> {
    candidate_cjk_font_paths()
        .iter()
        .map(Path::new)
        .find(|p| p.is_file())
        .map(Path::to_path_buf)
}

/// Registers the detected system CJK font as a fallback for both Proportional and Monospace text.
///
/// Returns the loaded font file path if successful.
pub fn configure_cjk_fonts(ctx: &egui::Context) -> Option<PathBuf> {
    let font_path = find_system_cjk_font()?;
    let bytes = std::fs::read(&font_path).ok()?;

    let mut fonts = FontDefinitions::default();
    let key = "system_cjk".to_owned();
    fonts
        .font_data
        .insert(key.clone(), Arc::new(FontData::from_owned(bytes)));

    if let Some(prop) = fonts.families.get_mut(&FontFamily::Proportional) {
        prop.push(key.clone());
    }
    if let Some(mono) = fonts.families.get_mut(&FontFamily::Monospace) {
        mono.push(key);
    }

    ctx.set_fonts(fonts);
    Some(font_path)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn candidate_cjk_font_paths_are_non_empty() {
        assert!(!candidate_cjk_font_paths().is_empty());
    }

    #[cfg(target_os = "windows")]
    #[test]
    fn finds_system_cjk_font_on_windows() {
        let found = find_system_cjk_font();
        assert!(
            found.is_some(),
            "expected at least one standard Windows CJK font in C:\\Windows\\Fonts"
        );
    }
}
