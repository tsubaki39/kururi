use serde::{Deserialize, Serialize};

/// Supported UI / CLI / log locales.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "kebab-case")]
pub enum Locale {
    #[default]
    ZhCn,
    JaJp,
    EnUs,
}

impl Locale {
    pub fn parse(s: &str) -> Option<Self> {
        match s.trim().to_ascii_lowercase().as_str() {
            "zh" | "zh-cn" | "zh_cn" | "cn" => Some(Self::ZhCn),
            "ja" | "ja-jp" | "ja_jp" | "jp" => Some(Self::JaJp),
            "en" | "en-us" | "en_us" => Some(Self::EnUs),
            _ => None,
        }
    }

    /// BCP-47 locale tag matching the `locales/*.toml` filenames.
    pub const fn code(self) -> &'static str {
        match self {
            Self::ZhCn => "zh-CN",
            Self::JaJp => "ja-JP",
            Self::EnUs => "en-US",
        }
    }
}
