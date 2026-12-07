/// Declare a `u8` wire enum with exact ID conversion in both directions.
#[macro_export]
macro_rules! wire_enum {
    (
        $(#[$enum_attribute:meta])*
        $visibility:vis enum $name:ident {
            $(
                $(#[$variant_attribute:meta])*
                $variant:ident = $id:literal,
            )+
        }
    ) => {
        $(#[$enum_attribute])*
        #[repr(u8)]
        #[derive(
            ::core::fmt::Debug,
            ::core::clone::Clone,
            ::core::marker::Copy,
            ::core::cmp::PartialEq,
            ::core::cmp::Eq,
            ::core::cmp::PartialOrd,
            ::core::cmp::Ord,
            ::core::hash::Hash,
        )]
        $visibility enum $name {
            $(
                $(#[$variant_attribute])*
                $variant = $id,
            )+
        }

        impl $name {
            /// Return the wire ID.
            #[must_use]
            pub const fn id(self) -> u8 {
                match self {
                    $(Self::$variant => $id,)+
                }
            }

            /// Decode a wire ID, returning `None` when the byte is unknown.
            #[must_use]
            pub const fn from_wire_id(value: u8) -> ::core::option::Option<Self> {
                match value {
                    $($id => ::core::option::Option::Some(Self::$variant),)+
                    _ => ::core::option::Option::None,
                }
            }
        }

        impl ::core::convert::From<$name> for u8 {
            #[inline]
            fn from(value: $name) -> Self {
                value.id()
            }
        }

        impl ::core::convert::TryFrom<u8> for $name {
            type Error = $crate::UnknownWireId;

            #[inline]
            fn try_from(value: u8) -> ::core::result::Result<Self, $crate::UnknownWireId> {
                Self::from_wire_id(value)
                    .ok_or_else(|| $crate::UnknownWireId::new(value))
            }
        }
    };
}
