//! IO and scheduler semantic tokens.

use core::num::NonZeroU32;

/// VESC thread priority.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[repr(transparent)]
pub struct ThreadPriority(i8);

impl ThreadPriority {
    /// Lowest accepted VESC thread priority.
    pub const MIN: i8 = -5;

    /// Highest accepted VESC thread priority.
    pub const MAX: i8 = 5;

    /// Create a checked thread priority.
    ///
    /// # Errors
    ///
    /// Returns [`ThreadPriorityError`] when `priority` is outside the supported range.
    pub const fn try_new(priority: i8) -> Result<Self, ThreadPriorityError> {
        if priority >= Self::MIN && priority <= Self::MAX {
            Ok(Self(priority))
        } else {
            Err(ThreadPriorityError { value: priority })
        }
    }

    /// Encode the priority for the firmware boundary.
    #[must_use]
    pub const fn as_i8(self) -> i8 {
        self.0
    }
}

impl TryFrom<i8> for ThreadPriority {
    type Error = ThreadPriorityError;

    fn try_from(value: i8) -> Result<Self, Self::Error> {
        Self::try_new(value)
    }
}

/// Error returned when a thread priority is outside -5..=5.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ThreadPriorityError {
    value: i8,
}

impl ThreadPriorityError {
    /// Return the rejected priority.
    #[must_use]
    pub const fn value(self) -> i8 {
        self.value
    }
}

impl core::fmt::Display for ThreadPriorityError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        #[cfg(any(test, feature = "fmt"))]
        {
            write!(f, "thread priority {} is outside -5..=5", self.value)
        }
        #[cfg(not(any(test, feature = "fmt")))]
        {
            f.write_str("thread priority is outside -5..=5")
        }
    }
}

impl core::error::Error for ThreadPriorityError {}

macro_rules! nonzero_u32_token {
    ($name:ident, $error:ident, $doc:literal, $error_doc:literal) => {
        #[doc = $doc]
        #[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
        #[repr(transparent)]
        pub struct $name(NonZeroU32);

        impl $name {
            /// Wrap a pre-validated non-zero value.
            #[must_use]
            pub const fn new(value: NonZeroU32) -> Self {
                Self(value)
            }

            /// Create a checked non-zero token.
            ///
            /// # Errors
            ///
            /// Returns an error when `value` is zero.
            pub const fn try_new(value: u32) -> Result<Self, $error> {
                match NonZeroU32::new(value) {
                    Some(value) => Ok(Self(value)),
                    None => Err($error { value }),
                }
            }

            /// Return the underlying [`NonZeroU32`].
            #[must_use]
            pub const fn get(self) -> NonZeroU32 {
                self.0
            }

            /// Encode the token for the firmware boundary.
            #[must_use]
            pub const fn as_u32(self) -> u32 {
                self.0.get()
            }
        }

        impl From<NonZeroU32> for $name {
            fn from(value: NonZeroU32) -> Self {
                Self(value)
            }
        }

        impl TryFrom<u32> for $name {
            type Error = $error;

            fn try_from(value: u32) -> Result<Self, Self::Error> {
                Self::try_new(value)
            }
        }

        #[doc = $error_doc]
        #[derive(Debug, Clone, Copy, PartialEq, Eq)]
        pub struct $error {
            value: u32,
        }

        impl $error {
            /// Return the rejected value.
            #[must_use]
            pub const fn value(self) -> u32 {
                self.value
            }
        }

        impl core::fmt::Display for $error {
            fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
                f.write_str(concat!(stringify!($name), " must be non-zero"))
            }
        }

        impl core::error::Error for $error {}
    };
}

nonzero_u32_token!(
    BaudRate,
    BaudRateError,
    "Serial baud rate.",
    "Error returned when a baud rate is zero."
);
nonzero_u32_token!(
    PacketLength,
    PacketLengthError,
    "Packet length.",
    "Error returned when a packet length is zero."
);
