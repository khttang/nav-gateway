//! Why settings were refused. Each component checks its own settings when it is created,
//! so that every front end gets the same checks.

use core::fmt;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SettingsError {
    /// `name` must be from `min` to `max`.
    OutOfRange {
        name: &'static str,
        min: u64,
        max: u64,
    },
    /// The configuration must have from 1 to `MAX_ITEMS` items (spec p. 10).
    ItemCount,
    /// A key is in the configuration items twice (spec p. 10).
    DuplicateKey(u8),
    /// The storage lent for fixes must hold at least this many.
    FixStorageTooSmall { needed: usize },
}

impl fmt::Display for SettingsError {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        match self {
            Self::OutOfRange { name, min, max } => write!(f, "{name} must be from {min} to {max}"),
            Self::ItemCount => write!(
                f,
                "items must have from 1 to {} entries",
                crate::gnss::config::MAX_ITEMS
            ),
            Self::DuplicateKey(key) => write!(f, "key {key} is in items twice"),
            Self::FixStorageTooSmall { needed } => {
                write!(f, "fix storage must hold at least {needed} fixes")
            }
        }
    }
}

/// Checks that `value` is from `min` to `max`.
pub(crate) fn in_range(
    name: &'static str,
    value: impl Into<u64>,
    min: u64,
    max: u64,
) -> Result<(), SettingsError> {
    if (min..=max).contains(&value.into()) {
        Ok(())
    } else {
        Err(SettingsError::OutOfRange { name, min, max })
    }
}
