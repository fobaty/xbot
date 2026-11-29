//! Typed errors shared by the core modules.

use core::fmt;

/// Reasons a pure core operation can fail.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CoreError {
    /// A frame or buffer had an unexpected size.
    InvalidLength,
    /// A protocol version is not supported.
    UnsupportedVersion,
    /// A checksum or CRC did not match.
    ChecksumMismatch,
    /// Framing bytes were malformed.
    FramingError,
    /// A NaN or infinity reached a control or transport path.
    NonFiniteValue,
    /// A value was outside its permitted interval.
    OutOfRange,
    /// A caller-provided buffer was too small.
    BufferFull,
    /// A frame ended before its declared length.
    TruncatedFrame,
    /// A state transition is not permitted.
    InvalidTransition,
    /// Configuration values were inconsistent.
    InvalidConfiguration,
}

impl fmt::Display for CoreError {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        let text = match self {
            Self::InvalidLength => "invalid length",
            Self::UnsupportedVersion => "unsupported version",
            Self::ChecksumMismatch => "checksum mismatch",
            Self::FramingError => "framing error",
            Self::NonFiniteValue => "non-finite value",
            Self::OutOfRange => "out of range",
            Self::BufferFull => "buffer full",
            Self::TruncatedFrame => "truncated frame",
            Self::InvalidTransition => "invalid transition",
            Self::InvalidConfiguration => "invalid configuration",
        };
        formatter.write_str(text)
    }
}

#[cfg(test)]
impl std::error::Error for CoreError {}

#[cfg(test)]
mod tests {
    use super::CoreError;

    #[test]
    fn display_covers_every_variant() {
        let variants = [
            CoreError::InvalidLength,
            CoreError::UnsupportedVersion,
            CoreError::ChecksumMismatch,
            CoreError::FramingError,
            CoreError::NonFiniteValue,
            CoreError::OutOfRange,
            CoreError::BufferFull,
            CoreError::TruncatedFrame,
            CoreError::InvalidTransition,
            CoreError::InvalidConfiguration,
        ];
        for variant in variants {
            let rendered = std::format!("{variant}");
            assert!(!rendered.is_empty());
        }
    }
}
