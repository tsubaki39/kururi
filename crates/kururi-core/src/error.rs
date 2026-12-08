use thiserror::Error;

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

pub type Result<T> = std::result::Result<T, CoreError>;
