//! Compile settings metadata on the host so firmware only needs fixed-size data.
#![forbid(unsafe_code)]

mod image;
mod import;
mod xml;

#[derive(Clone, Copy, PartialEq, Eq)]
enum Kind {
    Bool,
    U8,
    U16,
    I32,
    F32,
}

struct Field {
    name: String,
    label: String,
    unit: String,
    kind: Kind,
    default: String,
    min: String,
    max: String,
}

mod parse;

use proc_macro2::TokenStream;
use quote::quote;
use syn::{Data, DeriveInput, Error, Fields, Result, parse_macro_input};

/// Generate defaults, validated serialization and VESC XML for named settings.
///
/// To keep an existing VESC wire layout, wrap `CustomConfigImage<LEN>` in a
/// tuple struct and supply `#[vesc(schema = "settings.xml", validate = Self::valid)]`.
/// The validator accepts `&self` and returns `bool`. The SDK checks the length
/// and signature before consulting it. The optional `descriptor = "settings.dat"`
/// keeps a deployed compressed descriptor after verifying the serialized
/// layout and defaults. File paths are relative to the crate manifest.
///
/// This form supports scaled 16-bit doubles, signed and unsigned 8-, 16- and
/// 32-bit integers, byte enums and booleans. Each serialized parameter exposes
/// `OFFSET_NAME` and `WIDTH_NAME` constants, plus `SCALE_NAME` for scaled doubles.
/// Parameter names are uppercased with dots replaced by underscores.
#[proc_macro_derive(VescConfig, attributes(vesc))]
pub fn derive(input: proc_macro::TokenStream) -> proc_macro::TokenStream {
    expand(&parse_macro_input!(input as DeriveInput))
        .unwrap_or_else(Error::into_compile_error)
        .into()
}

impl Field {
    fn default_bytes(&self) -> Vec<u8> {
        // parse::bounded has already checked the value in its destination type.
        match self.kind {
            Kind::Bool | Kind::U8 => vec![self.default.parse().unwrap()],
            Kind::U16 => self.default.parse::<u16>().unwrap().to_be_bytes().to_vec(),
            Kind::I32 => self.default.parse::<i32>().unwrap().to_be_bytes().to_vec(),
            Kind::F32 => self.default.parse::<f32>().unwrap().to_be_bytes().to_vec(),
        }
    }

    fn literal(&self, value: &str) -> TokenStream {
        match self.kind {
            Kind::Bool => {
                let b = value == "1";
                quote!(#b)
            }
            Kind::F32 => {
                let f = value.parse::<f32>().unwrap();
                quote!(#f)
            }
            _ => value.parse().unwrap(),
        }
    }
}

fn named_fields(input: &DeriveInput) -> Result<&syn::FieldsNamed> {
    let name = &input.ident;
    let Data::Struct(data) = &input.data else {
        return Err(Error::new_spanned(name, "VescConfig requires a struct"));
    };
    let Fields::Named(fields) = &data.fields else {
        return Err(Error::new_spanned(name, "expected named fields"));
    };
    if fields.named.is_empty() || !input.generics.params.is_empty() {
        return Err(Error::new_spanned(
            name,
            "expected a nonempty struct without generics",
        ));
    }
    Ok(fields)
}

fn expand(input: &DeriveInput) -> Result<TokenStream> {
    let mut options = input.attrs.iter().filter(|a| a.path().is_ident("vesc"));
    if let Some(attr) = options.next() {
        if let Some(extra) = options.next() {
            return Err(Error::new_spanned(
                extra,
                "combine schema options into one #[vesc(...)] attribute",
            ));
        }
        return image::expand(input, attr);
    }
    expand_fields(input)
}

fn expand_fields(input: &DeriveInput) -> Result<TokenStream> {
    let name = &input.ident;
    let fields = named_fields(input)?;
    let schema = fields
        .named
        .iter()
        .map(Field::parse)
        .collect::<Result<Vec<_>>>()?;
    let mut default_bytes = vec![0; 4];
    let (mut defaults, mut checks, mut encode, mut decode) = (
        TokenStream::new(),
        TokenStream::new(),
        TokenStream::new(),
        TokenStream::new(),
    );
    for (field, meta) in fields.named.iter().zip(&schema) {
        let ident = field.ident.as_ref().unwrap();
        let ty = &field.ty;
        let label = &meta.name;
        let offset = default_bytes.len();
        default_bytes.extend(meta.default_bytes());
        let end = default_bytes.len();
        if end > 510 {
            return Err(Error::new_spanned(
                ident,
                "VESC custom configuration exceeds 510 bytes including the signature",
            ));
        }
        let value = meta.literal(&meta.default);
        defaults.extend(quote!(#ident: #value,));
        let invalid = quote!(::vescpkg_rs::ConfigError::InvalidValue(#label));
        if meta.kind == Kind::Bool {
            encode.extend(quote!(bytes[#offset] = u8::from(self.#ident);));
            decode.extend(quote!(#ident: match bytes[#offset] {
                0 => false, 1 => true, _ => return Err(#invalid),
            },));
        } else {
            let min = meta.literal(&meta.min);
            let max = meta.literal(&meta.max);
            checks.extend(quote! {
                if !(#min..=#max).contains(&self.#ident) {
                    return Err(#invalid);
                }
            });
            if meta.kind == Kind::F32 {
                checks.extend(quote! {
                    if ::vescpkg_rs::protocol_buffer::float32_auto_bits(self.#ident) != self.#ident.to_bits() {
                        return Err(#invalid);
                    }
                });
            }
            encode
                .extend(quote!(bytes[#offset..#end].copy_from_slice(&self.#ident.to_be_bytes());));
            let indexes = offset..end;
            decode.extend(quote!(#ident: <#ty>::from_be_bytes([#(bytes[#indexes]),*]),));
        }
    }
    let (signature, xml) = xml::generate(&schema);
    default_bytes[..4].copy_from_slice(&signature.to_be_bytes());
    let len = default_bytes.len();
    let xml = syn::LitByteStr::new(&xml, name.span());
    let image = syn::LitByteStr::new(&default_bytes, name.span());
    Ok(quote! {
        impl ::core::default::Default for #name {
            fn default() -> Self { Self { #defaults } }
        }
        impl ::vescpkg_rs::VescConfig for #name {
            type Bytes = [u8; #len];
            const LEN: usize = #len;
            const SIGNATURE: u32 = #signature;
            const DEFAULT_BYTES: Self::Bytes = *#image;
            const XML: &'static [u8] = #xml;

            fn validate(&self) -> ::core::result::Result<(), ::vescpkg_rs::ConfigError> {
                #checks
                Ok(())
            }

            fn encode(&self) -> ::core::result::Result<Self::Bytes, ::vescpkg_rs::ConfigError> {
                <Self as ::vescpkg_rs::VescConfig>::validate(self)?;
                let mut bytes = [0u8; #len];
                bytes[..4].copy_from_slice(&#signature.to_be_bytes());
                #encode
                Ok(bytes)
            }

            fn decode(bytes: &[u8]) -> ::core::result::Result<Self, ::vescpkg_rs::ConfigError> {
                let bytes: &[u8; #len] = bytes.try_into().map_err(|_| ::vescpkg_rs::ConfigError::Length)?;
                if bytes[..4] != #signature.to_be_bytes() {
                    return Err(::vescpkg_rs::ConfigError::Signature);
                }
                let value = Self { #decode };
                <Self as ::vescpkg_rs::VescConfig>::validate(&value)?;
                Ok(value)
            }
        }
    })
}
