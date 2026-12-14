//! Lean, zero-allocation derive macros for VESC wire messages and custom configs.
//!
//! This crate intentionally depends only on `proc-macro2`, `quote`, and `syn`.
//! All generated code is `no_std`, allocation-free, avoids `unsafe`, `as` casts,
//! panics, indexing, and 64-bit float math, and targets VESC `thumbv7em-none-eabihf`
//! packages under strict Clippy pedantic lints.

mod common;
mod config;
mod message;

use proc_macro::TokenStream;
use syn::{DeriveInput, parse_macro_input};

/// Derive fixed-layout wire encoding and decoding for a VESC message struct.
///
/// Generates inherent items on the annotated struct:
/// - `pub const WIRE_LEN: usize`
/// - `pub fn encode(&self, out: &mut [u8]) -> Option<usize>`
/// - `pub fn to_wire_bytes(&self) -> [u8; Self::WIRE_LEN]`
/// - `pub fn decode(bytes: &[u8]) -> Option<Self>`
///
/// # Container attributes (`#[vesc_message(...)]`)
/// - `prefix = [b0, b1, ...]`: fixed leading byte prefix written on encode and verified on decode.
/// - `id = expr`: shorthand for a 1-byte prefix (`prefix = [expr]`).
/// - `endian = "be" | "le"`: multi-byte numeric endianness (defaults to `"be"`).
/// - `allow_trailing`: allow trailing bytes in `decode` (default requires exact `WIRE_LEN`).
/// - `crate = path`: override the `vescpkg_rs` crate path (defaults to `::vescpkg_rs`).
///
/// # Field attributes (`#[vesc_message(...)]`)
/// - Primitives (`bool`, `u8`, `i8`, `u16`, `i16`, `u32`, `i32`, `f32`, `[u8; N]`) need no
///   attribute. `bool` encodes as `0`/`1` and decodes strictly (`0` or `1`; other bytes return `None`).
/// - `nested`: delegate to a nested field type implementing `WIRE_LEN`, `encode`, and `decode`.
/// - `float32_auto`: VESC compact 32-bit float encoding on an `f32` field.
/// - `wire = u8 | i8 | u16 | i16 | u32 | i32 | f32`: wire representation for newtypes/enums or
///   scaled floats. Defaults to `Wire::from(val)` on encode and `Field::try_from(raw).ok()?` on decode.
/// - `scale = 100.0`: VESC scaled float codec (rounds and saturates `val * scale` into `wire`,
///   defaulting `wire` to `i16`). Works on `f32`, `CustomConfigScaledValue` unit types, or any type
///   with `encode`/`decode`/`try_decode`.
/// - `offset = 128.0`: optional additive float bias for scaled fields (`val * scale + offset`).
/// - `encode = fn_expr`: custom encoder `fn(FieldTy) -> WireTy` (or `-> f32` when `scale` is set).
/// - `decode = fn_expr`: infallible decoder `fn(WireTy) -> FieldTy` (or `fn(f32) -> FieldTy` with `scale`).
/// - `try_decode = fn_expr`: fallible decoder returning `Option<FieldTy>` or `Result<FieldTy, _>`.
#[proc_macro_derive(VescMessage, attributes(vesc_message))]
pub fn derive_vesc_message(input: TokenStream) -> TokenStream {
    let input = parse_macro_input!(input as DeriveInput);
    message::expand(&input)
        .unwrap_or_else(syn::Error::into_compile_error)
        .into()
}

/// Derive fixed-layout wire encoding and decoding for a VESC message struct using `::vesc_protocol`.
///
/// This entrypoint behaves identically to [`VescMessage`], except its default runtime helper
/// crate path is `::vesc_protocol` rather than `::vescpkg_rs` (still overridable with
/// `#[vesc_message(crate = ...)]`).
#[proc_macro_derive(VescProtocolMessage, attributes(vesc_message))]
pub fn derive_vesc_protocol_message(input: TokenStream) -> TokenStream {
    let input = parse_macro_input!(input as DeriveInput);
    message::expand_protocol(&input)
        .unwrap_or_else(syn::Error::into_compile_error)
        .into()
}

/// Derive a typed VESC custom-config layout, zero-copy view, editor, and codec.
///
/// Supports both sequential configs (auto-computed `CONFIG_LEN`) and explicit-offset configs
/// such as Refloat / Float Out Boy's 282-byte image with a 4-byte signature.
///
/// # Container attributes (`#[vesc_config(...)]`)
/// - `len = expr`: fixed image length in bytes. When omitted, computed sequentially from fields.
/// - `signature = [b0, b1, b2, b3]`: 4-byte VESC custom-config signature at bytes `0..4`.
/// - `view = Ident`: custom name for the zero-copy borrowed view struct (defaults to `<Name>View`).
/// - `editor = Ident`: custom name for the zero-copy mutable editor struct (defaults to `<Name>Editor`).
/// - `image = Ident`: optional `#[repr(transparent)]` owned `CustomConfigImage` wrapper carrying
///   all field descriptors and `&self` zero-copy getters directly.
/// - `crate = path`: override the `vescpkg_rs` crate path (defaults to `::vescpkg_rs`).
///
/// # Field attributes (`#[vesc_config(...)]`)
/// - `offset = expr`: explicit byte offset into the image (otherwise placed sequentially).
/// - `const_name = IDENT`: custom name for the generated `*_FIELD` descriptor constant.
/// - `scale = 100.0`: scaled field (defaults to `CustomConfigScaledField<T>` on signed big-endian
///   `i16`, or raw big-endian `wire` integer when `f32` / `wire` / `read` / `write` is specified).
/// - `raw = Type`: underlying `CustomConfigScaledValue` type when `scale` is combined with `map`.
/// - `wire = u8 | i8 | u16 | i16 | u32 | i32 | f32 | bool`: explicit wire representation.
/// - `duration` / `voltage` / `erpm` / `sample_rate`: use `vescpkg_rs`'s unsigned-`u16`
///   `CustomConfigDurationField` / `CustomConfigVoltageField` / `CustomConfigElectricalSpeedField`
///   / `CustomConfigSampleRateField` descriptors.
/// - `enum_byte`: use `CustomConfigEnumField<T>` (`From<u8> + Default + Into<u8>`).
/// - `wire_byte`: use `CustomConfigWireByteField` (`WireByte`).
/// - `map = fn_expr` / `read = fn_expr`: transform the decoded raw/wire value into the field type.
/// - `try_read = fn_expr`: fallible transform returning `Option<FieldTy>` or `Result<FieldTy, _>`.
/// - `write = fn_expr`: inverse transform from the field type to the raw/wire value.
#[proc_macro_derive(VescConfig, attributes(vesc_config))]
pub fn derive_vesc_config(input: TokenStream) -> TokenStream {
    let input = parse_macro_input!(input as DeriveInput);
    config::expand(&input)
        .unwrap_or_else(syn::Error::into_compile_error)
        .into()
}
