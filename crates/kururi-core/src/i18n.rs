/// Supported UI / CLI / log locales.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Locale {
    ZhCn,
    JaJp,
    #[default]
    EnUs,
}

impl Locale {
    /// Parses a BCP-47 or POSIX locale tag (e.g. `zh-CN`, `zh_CN.UTF-8`, `ja_JP`, `en-GB`).
    ///
    /// Returns `None` for unrecognized tags or neutral POSIX locales (`C`, `POSIX`).
    pub fn parse(s: &str) -> Option<Self> {
        let base = s
            .trim()
            .split(['.', '@'])
            .next()
            .unwrap_or("")
            .to_ascii_lowercase();
        if base.is_empty() || base == "c" || base == "posix" {
            return None;
        }
        let primary = base.split(['-', '_']).next().unwrap_or("");
        match primary {
            "zh" | "cn" => Some(Self::ZhCn),
            "ja" | "jp" => Some(Self::JaJp),
            "en" => Some(Self::EnUs),
            _ => None,
        }
    }

    /// Detects the active locale from standard POSIX env vars (`LC_ALL`, `LC_MESSAGES`, `LANG`)
    /// or the operating system locale, falling back to `Locale::EnUs`.
    pub fn detect() -> Self {
        for key in ["LC_ALL", "LC_MESSAGES", "LANG"] {
            if let Ok(val) = std::env::var(key) {
                let trimmed = val.trim();
                if !trimmed.is_empty() {
                    return Self::parse(trimmed).unwrap_or(Self::EnUs);
                }
            }
        }
        sys_locale::get_locale()
            .as_deref()
            .and_then(Self::parse)
            .unwrap_or(Self::EnUs)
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn default_locale_is_en_us() {
        assert_eq!(Locale::default(), Locale::EnUs);
    }

    #[test]
    fn parses_posix_and_bcp47_tags_with_en_fallback() {
        assert_eq!(Locale::parse("zh-CN"), Some(Locale::ZhCn));
        assert_eq!(Locale::parse("zh_CN.UTF-8"), Some(Locale::ZhCn));
        assert_eq!(Locale::parse("zh-Hans-SG"), Some(Locale::ZhCn));
        assert_eq!(Locale::parse("ja_JP.UTF-8"), Some(Locale::JaJp));
        assert_eq!(Locale::parse("ja"), Some(Locale::JaJp));
        assert_eq!(Locale::parse("en-GB"), Some(Locale::EnUs));
        assert_eq!(Locale::parse("en_US.UTF-8"), Some(Locale::EnUs));
        assert_eq!(Locale::parse("fr-FR"), None);
        assert_eq!(Locale::parse("C.UTF-8"), None);
        assert_eq!(Locale::parse("POSIX"), None);
        assert_eq!(Locale::parse(""), None);
    }
}
