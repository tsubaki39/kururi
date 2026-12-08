use thiserror::Error;

/// Unified error type for all MMD format parsing and serialization operations.
#[derive(Debug, Error)]
pub enum MmdError {
    #[error("I/O error: {0}")]
    Io(#[from] std::io::Error),

    #[error("CSV error: {0}")]
    Csv(#[from] csv::Error),

    #[error("invalid file signature: expected {expected}, found {found:?}")]
    InvalidSignature {
        expected: &'static str,
        found: Vec<u8>,
    },

    #[error("unsupported {format} version: {version}")]
    UnsupportedVersion { format: &'static str, version: f32 },

    #[error("unexpected EOF while reading {context} at offset {offset}")]
    UnexpectedEof { context: &'static str, offset: u64 },

    #[error("invalid {field} value ({value}) at offset {offset}")]
    InvalidField {
        field: &'static str,
        value: i64,
        offset: u64,
    },

    #[error("text decoding error ({encoding}) at offset {offset}")]
    Encoding { encoding: &'static str, offset: u64 },

    #[error("parse error: {0}")]
    Parse(String),
}

pub type Result<T> = std::result::Result<T, MmdError>;
