//! Derive a byte-backed configuration from a VESC client's existing schema.

use std::{collections::HashSet, path::PathBuf};

use proc_macro2::TokenStream;
use quote::{format_ident, quote};
use syn::{Attribute, Data, DeriveInput, Error, Fields, LitStr, Path, Result};

use crate::{import, xml};

fn verify_descriptor(
    schema: &import::Schema,
    compressed: &[u8],
) -> std::result::Result<(), String> {
    let descriptor = import::parse(compressed)?;
    if &descriptor == schema {
        Ok(())
    } else {
        Err(
            "descriptor and schema disagree on serialized fields, scales, signature or defaults"
                .into(),
        )
    }
}

fn read_input(file: &LitStr) -> Result<(LitStr, Vec<u8>)> {
    let manifest = std::env::var_os("CARGO_MANIFEST_DIR")
        .ok_or_else(|| Error::new(file.span(), "expected a Cargo package"))?;
    let path = PathBuf::from(manifest).join(file.value());
    let bytes = std::fs::read(&path)
        .map_err(|e| Error::new(file.span(), format!("cannot read {}: {e}", path.display())))?;
    let path = path
        .to_str()
        .ok_or_else(|| Error::new(file.span(), "expected UTF-8 schema path"))?;
    Ok((LitStr::new(path, file.span()), bytes))
}

pub(super) fn expand(input: &DeriveInput, attr: &Attribute) -> Result<TokenStream> {
    if !matches!(&input.data, Data::Struct(data) if matches!(&data.fields, Fields::Unnamed(fields) if fields.unnamed.len() == 1))
        || !input.generics.params.is_empty()
    {
        return Err(Error::new_spanned(
            &input.ident,
            "use a tuple struct wrapping CustomConfigImage<LEN>",
        ));
    }
    let mut file = None;
    let mut validate = None;
    let mut descriptor = None;
    attr.parse_nested_meta(|meta| {
        if meta.path.is_ident("schema") && file.is_none() {
            file = Some(meta.value()?.parse::<LitStr>()?);
        } else if meta.path.is_ident("descriptor") && descriptor.is_none() {
            descriptor = Some(meta.value()?.parse::<LitStr>()?);
        } else if meta.path.is_ident("validate") && validate.is_none() {
            validate = Some(meta.value()?.parse::<Path>()?);
        } else {
            return Err(meta.error("expected schema, optional descriptor and validate"));
        }
        Ok(())
    })?;
    let file = file.ok_or_else(|| Error::new_spanned(attr, "missing schema path"))?;
    let validate = validate.ok_or_else(|| Error::new_spanned(attr, "missing validate function"))?;
    let (source, bytes) = read_input(&file)?;
    let schema = import::parse_xml(&bytes).map_err(|e| Error::new(file.span(), e))?;
    let (xml_len, image) = if let Some(descriptor) = descriptor {
        let (path, compressed) = read_input(&descriptor)?;
        verify_descriptor(&schema, &compressed).map_err(|e| Error::new(descriptor.span(), e))?;
        (compressed.len(), quote!(*include_bytes!(#path)))
    } else {
        let compressed = xml::compress(&bytes);
        let blob = syn::LitByteStr::new(&compressed, file.span());
        (compressed.len(), quote!(*#blob))
    };
    let len = schema.defaults.len();
    if len > 510 {
        return Err(Error::new(
            file.span(),
            "VESC custom configuration exceeds 510 bytes including the signature",
        ));
    }
    let constants = layout(&schema.fields, &file)?;
    let name = &input.ident;
    let signature = schema.signature;
    let contract = crate::settings_record(&name.to_string(), signature, len, false, &[]);
    let defaults = syn::LitByteStr::new(&schema.defaults, file.span());
    Ok(quote! {
        #contract
        // Keep Cargo's dependency tracking without embedding the uncompressed XML.
        const _: &[u8] = include_bytes!(#source);
        impl #name { #constants }

        impl ::core::default::Default for #name {
            fn default() -> Self {
                Self(::vescpkg_rs::CustomConfigImage::from_raw_bytes(
                    <Self as ::vescpkg_rs::VescConfig>::DEFAULT_BYTES
                ))
            }
        }

        impl ::vescpkg_rs::VescConfig for #name {
            type Bytes = [u8; #len];
            const LEN: usize = #len;
            const SIGNATURE: u32 = #signature;
            const DEFAULT_BYTES: Self::Bytes = *#defaults;
            const XML_UNCOMPRESSED: &'static [u8] = include_bytes!(#source);
            const XML: &'static [u8] = {
                ::vescpkg_rs::firmware_section_static!(
                    ".text.vesc_config_xml",
                    static CONFIG_XML: [u8; #xml_len] = #image
                );
                &CONFIG_XML
            };

            fn validate(&self) -> ::core::result::Result<(), ::vescpkg_rs::ConfigError> {
                if !self.0.as_bytes().starts_with(&#signature.to_be_bytes()) {
                    return Err(::vescpkg_rs::ConfigError::Signature);
                }
                if !#validate(self) {
                    return Err(::vescpkg_rs::ConfigError::InvalidValue(stringify!(#name)));
                }
                Ok(())
            }

            fn encode(&self) -> ::core::result::Result<Self::Bytes, ::vescpkg_rs::ConfigError> {
                <Self as ::vescpkg_rs::VescConfig>::validate(self)?;
                Ok(*self.0.as_bytes())
            }

            fn decode(bytes: &[u8]) -> ::core::result::Result<Self, ::vescpkg_rs::ConfigError> {
                let bytes: &[u8; #len] = bytes.try_into().map_err(|_| ::vescpkg_rs::ConfigError::Length)?;
                let value = Self(::vescpkg_rs::CustomConfigImage::from_raw_bytes(*bytes));
                <Self as ::vescpkg_rs::VescConfig>::validate(&value)?;
                Ok(value)
            }
        }
    })
}

fn layout(fields: &[import::Field], file: &LitStr) -> Result<TokenStream> {
    let mut generated = TokenStream::new();
    let mut names = HashSet::new();
    for field in fields {
        let key = field.name.to_ascii_uppercase().replace('.', "_");
        if !key.chars().all(|c| c.is_ascii_alphanumeric() || c == '_') || !names.insert(key.clone())
        {
            return Err(Error::new(
                file.span(),
                format!("invalid or ambiguous VESC parameter name: {}", field.name),
            ));
        }
        let offset_name = format_ident!("OFFSET_{key}");
        let width_name = format_ident!("WIDTH_{key}");
        let offset = field.offset;
        let width = field.width;
        generated.extend(quote! {
            pub(crate) const #offset_name: usize = #offset;
            pub(crate) const #width_name: usize = #width;
        });
        if let Some(scale) = field.scale {
            let scale_name = format_ident!("SCALE_{key}");
            generated.extend(quote! { pub(crate) const #scale_name: f32 = #scale; });
        }
    }
    Ok(generated)
}

#[cfg(test)]
mod tests {
    use super::*;
    const XML: &[u8] = include_bytes!("../../float-out-boy/src/conf/settings.xml");
    const DESCRIPTOR: &[u8] =
        include_bytes!("../../float-out-boy/src/conf/float_out_boy_config.dat");

    #[test]
    fn pinned_descriptor_must_match_layout_scales_and_defaults() {
        let mut schema = import::parse_xml(XML).unwrap();
        assert!(verify_descriptor(&schema, DESCRIPTOR).is_ok());
        schema.fields[0].scale = Some(20.0);
        assert!(verify_descriptor(&schema, DESCRIPTOR).is_err());
        schema.fields[0].scale = Some(10.0);
        schema.defaults[5] ^= 1;
        assert!(verify_descriptor(&schema, DESCRIPTOR).is_err());
    }
}
