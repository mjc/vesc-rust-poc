//! Typed `no_std` wire and companion-EEPROM codecs for Float Out Boy.

#![no_std]
#![deny(warnings, clippy::pedantic)]
#![forbid(unused_extern_crates)]
#![deny(unsafe_code)]
// Embedded package code has no unwinder or operator console. Reject explicit
// crash paths in production while still allowing ordinary assertions in tests.
#![cfg_attr(
    not(test),
    deny(
        clippy::allow_attributes,
        clippy::allow_attributes_without_reason,
        clippy::arithmetic_side_effects,
        clippy::as_conversions,
        clippy::expect_used,
        clippy::indexing_slicing,
        clippy::mem_forget,
        clippy::missing_safety_doc,
        clippy::multiple_unsafe_ops_per_block,
        clippy::panic,
        clippy::todo,
        clippy::undocumented_unsafe_blocks,
        clippy::unimplemented,
        clippy::unreachable,
        clippy::unwrap_used
    )
)]

#[cfg(test)]
extern crate std;

macro_rules! trail_bitmask {
    (
        $(#[$meta:meta])*
        $vis:vis struct $name:ident($storage:ty);
        $(
            $(#[$const_meta:meta])*
            const $const_name:ident = $const_val:expr;
        )*
    ) => {
        $(#[$meta])*
        #[derive(Debug, Default, Clone, Copy, PartialEq, Eq, Hash)]
        #[repr(transparent)]
        $vis struct $name($storage);

        impl $name {
            /// Empty bitmask with no bits set.
            pub const EMPTY: Self = Self(0);

            /// Bitmask containing all declared named flags.
            pub const ALL: Self = Self(0 $(| ($const_val))*);

            $(
                $(#[$const_meta])*
                pub const $const_name: Self = Self($const_val);
            )*

            /// Construct a typed mask from raw wire bits.
            #[must_use]
            pub const fn from_bits(bits: $storage) -> Self {
                Self(bits)
            }

            /// Construct a typed mask from raw wire bits, discarding unknown bits.
            #[must_use]
            pub const fn from_bits_truncate(bits: $storage) -> Self {
                Self(bits & Self::ALL.0)
            }

            /// Construct a typed mask from raw wire bits if no unknown bits are set.
            #[must_use]
            pub const fn try_from_bits(bits: $storage) -> Option<Self> {
                if (bits & Self::ALL.0) == bits {
                    Some(Self(bits))
                } else {
                    None
                }
            }

            /// Extract the raw wire bits.
            #[must_use]
            pub const fn bits(self) -> $storage {
                self.0
            }

            /// Returns `true` when no bits are set.
            #[must_use]
            pub const fn is_empty(self) -> bool {
                self.0 == 0
            }

            /// Returns `true` when every bit in [`Self::ALL`] is set.
            #[must_use]
            pub const fn is_all(self) -> bool {
                (self.0 & Self::ALL.0) == Self::ALL.0
            }

            /// Returns `true` when every bit in `other` is set in `self`.
            #[must_use]
            pub const fn contains(self, other: Self) -> bool {
                (self.0 & other.0) == other.0
            }

            /// Returns `true` when any bit in `other` is set in `self`.
            #[must_use]
            pub const fn intersects(self, other: Self) -> bool {
                (self.0 & other.0) != 0
            }

            /// Return the bitwise OR of `self` and `other` in `const` contexts.
            #[must_use]
            pub const fn union(self, other: Self) -> Self {
                Self(self.0 | other.0)
            }

            /// Return the bitwise AND of `self` and `other` in `const` contexts.
            #[must_use]
            pub const fn intersection(self, other: Self) -> Self {
                Self(self.0 & other.0)
            }

            /// Return the bits in `self` that are not in `other` in `const` contexts.
            #[must_use]
            pub const fn difference(self, other: Self) -> Self {
                Self(self.0 & !other.0)
            }

            /// Return the bitwise complement masked to [`Self::ALL`] in `const` contexts.
            #[must_use]
            pub const fn complement(self) -> Self {
                Self(!self.0 & Self::ALL.0)
            }

            /// Return a copy with all bits in `other` set.
            #[must_use]
            pub const fn with(self, other: Self) -> Self {
                self.union(other)
            }

            /// Return a copy with all bits in `other` cleared.
            #[must_use]
            pub const fn without(self, other: Self) -> Self {
                self.difference(other)
            }

            /// Return a copy with all bits in `other` either set or cleared.
            #[must_use]
            pub const fn with_set(self, other: Self, enabled: bool) -> Self {
                if enabled {
                    self.union(other)
                } else {
                    self.difference(other)
                }
            }

            /// Set all bits from `other` into `self` in `const` contexts.
            pub const fn insert(&mut self, other: Self) {
                self.0 |= other.0;
            }

            /// Clear all bits from `other` in `self` in `const` contexts.
            pub const fn remove(&mut self, other: Self) {
                self.0 &= !other.0;
            }

            /// Set or clear all bits from `other` in `self` in `const` contexts.
            pub const fn set(&mut self, other: Self, enabled: bool) {
                if enabled {
                    self.0 |= other.0;
                } else {
                    self.0 &= !other.0;
                }
            }
        }

        impl core::ops::BitOr for $name {
            type Output = Self;

            #[inline]
            fn bitor(self, rhs: Self) -> Self::Output {
                Self(self.0 | rhs.0)
            }
        }

        impl core::ops::BitOrAssign for $name {
            #[inline]
            fn bitor_assign(&mut self, rhs: Self) {
                self.0 |= rhs.0;
            }
        }

        impl core::ops::BitAnd for $name {
            type Output = Self;

            #[inline]
            fn bitand(self, rhs: Self) -> Self::Output {
                Self(self.0 & rhs.0)
            }
        }

        impl core::ops::BitAndAssign for $name {
            #[inline]
            fn bitand_assign(&mut self, rhs: Self) {
                self.0 &= rhs.0;
            }
        }

        impl core::ops::BitXor for $name {
            type Output = Self;

            #[inline]
            fn bitxor(self, rhs: Self) -> Self::Output {
                Self(self.0 ^ rhs.0)
            }
        }

        impl core::ops::BitXorAssign for $name {
            #[inline]
            fn bitxor_assign(&mut self, rhs: Self) {
                self.0 ^= rhs.0;
            }
        }

        impl core::ops::Sub for $name {
            type Output = Self;

            #[inline]
            fn sub(self, rhs: Self) -> Self::Output {
                Self(self.0 & !rhs.0)
            }
        }

        impl core::ops::SubAssign for $name {
            #[inline]
            fn sub_assign(&mut self, rhs: Self) {
                self.0 &= !rhs.0;
            }
        }

        impl core::ops::Not for $name {
            type Output = Self;

            #[inline]
            fn not(self) -> Self::Output {
                self.complement()
            }
        }

        #[cfg(any(test, feature = "fmt"))]
        impl core::fmt::LowerHex for $name {
            fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
                core::fmt::LowerHex::fmt(&self.0, f)
            }
        }

        #[cfg(any(test, feature = "fmt"))]
        impl core::fmt::UpperHex for $name {
            fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
                core::fmt::UpperHex::fmt(&self.0, f)
            }
        }

        #[cfg(any(test, feature = "fmt"))]
        impl core::fmt::Display for $name {
            fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
                write!(
                    f,
                    "0x{:0width$x}",
                    self.0,
                    width = const { core::mem::size_of::<$storage>().saturating_mul(2) }
                )
            }
        }
    };
}

pub(crate) use trail_bitmask;

pub mod trail;
pub mod trail_contact;
pub mod trail_presets;
pub mod trail_telemetry;
