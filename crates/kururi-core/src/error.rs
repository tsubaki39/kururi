use thiserror::Error;

use crate::i18n::Locale;

/// Unified error type for Kururi's sizing engine.
#[derive(Debug, Error)]
pub enum CoreError {
    #[error("MMD format error: {0}")]
    Mmd(#[from] kururi_mmd::MmdError),

    #[error("I/O error: {0}")]
    Io(#[from] std::io::Error),

    #[error("configuration error: {0}")]
    Config(String),

    #[error("missing required bone '{bone}' in model '{model}'")]
    MissingBone { model: String, bone: String },

    #[error("sizing operation cancelled by caller")]
    Cancelled,
}

impl CoreError {
    /// Formats this error message in the requested UI/CLI locale.
    pub fn localized(&self, locale: Locale) -> String {
        let loc = locale.code();
        match self {
            Self::Mmd(e) => rust_i18n::t!("err.mmd", locale = loc, err = e).into_owned(),
            Self::Io(e) => rust_i18n::t!("err.io", locale = loc, err = e).into_owned(),
            Self::Config(msg) => {
                rust_i18n::t!("err.config", locale = loc, msg = msg).into_owned()
            }
            Self::MissingBone { model, bone } => rust_i18n::t!(
                "err.missing_bone",
                locale = loc,
                model = model,
                bone = bone
            )
            .into_owned(),
            Self::Cancelled => rust_i18n::t!("err.cancelled", locale = loc).into_owned(),
        }
    }
}

pub type Result<T> = std::result::Result<T, CoreError>;

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn core_error_localized_all_locales() {
        let err = CoreError::Cancelled;
        assert_ne!(err.localized(Locale::ZhCn), err.localized(Locale::EnUs));
        assert_ne!(err.localized(Locale::JaJp), err.localized(Locale::EnUs));
        assert_ne!(err.localized(Locale::ZhCn), err.localized(Locale::JaJp));
    }
}
