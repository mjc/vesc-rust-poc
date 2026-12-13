//! Typed enum choices for generated VESC configuration fields.

use proc_macro2::TokenStream;
use quote::quote;
use syn::{Data, DeriveInput, Error, Expr, ExprLit, Fields, Lit, Result};

struct ChoiceVariant {
    ident: syn::Ident,
    value: u8,
    label: String,
    is_default: bool,
}

fn has_u8_repr(input: &DeriveInput) -> bool {
    input.attrs.iter().any(|attr| {
        if !attr.path().is_ident("repr") {
            return false;
        }
        let mut found = false;
        let _ = attr.parse_nested_meta(|meta| {
            if meta.path.is_ident("u8") {
                found = true;
            }
            Ok(())
        });
        found
    })
}

fn variant_metadata(variant: &syn::Variant) -> Result<(String, bool)> {
    let (mut label, mut is_default) = (None, false);
    for attr in &variant.attrs {
        if !attr.path().is_ident("vesc_choice") {
            continue;
        }
        attr.parse_nested_meta(|meta| {
            if meta.path.is_ident("label") {
                let parsed = meta.value()?.parse::<syn::LitStr>()?;
                if label.replace(parsed.value()).is_some() {
                    return Err(meta.error("duplicate choice label"));
                }
            } else if meta.path.is_ident("default") {
                if is_default {
                    return Err(meta.error("duplicate default marker"));
                }
                is_default = true;
            } else {
                return Err(meta.error("expected label = \"...\" or default"));
            }
            Ok(())
        })?;
    }
    let label = label.ok_or_else(|| {
        Error::new_spanned(
            &variant.ident,
            "each VescChoice variant requires #[vesc_choice(label = \"...\")]",
        )
    })?;
    if label.is_empty() {
        return Err(Error::new_spanned(
            &variant.ident,
            "VescChoice labels cannot be empty",
        ));
    }
    Ok((label, is_default))
}

fn variant_value(variant: &syn::Variant, expected: usize) -> Result<u8> {
    let Some((_, expression)) = &variant.discriminant else {
        return Err(Error::new_spanned(
            &variant.ident,
            "VescChoice variants require explicit zero-based #[repr(u8)] discriminants",
        ));
    };
    let Expr::Lit(ExprLit {
        lit: Lit::Int(value),
        ..
    }) = expression
    else {
        return Err(Error::new_spanned(
            expression,
            "VescChoice discriminants must be integer literals",
        ));
    };
    let value = value
        .base10_parse::<u8>()
        .map_err(|_| Error::new_spanned(value, "VescChoice discriminants must fit in u8"))?;
    if usize::from(value) != expected {
        return Err(Error::new_spanned(
            expression,
            "VescChoice discriminants must be contiguous and start at zero",
        ));
    }
    Ok(value)
}

/// Expand `#[derive(VescChoice)]` into checked typed-choice metadata.
pub fn expand(input: &DeriveInput) -> Result<TokenStream> {
    let name = &input.ident;
    if !input.generics.params.is_empty() {
        return Err(Error::new_spanned(
            name,
            "VescChoice enums cannot have generics",
        ));
    }
    if !has_u8_repr(input) {
        return Err(Error::new_spanned(name, "VescChoice requires #[repr(u8)]"));
    }
    let Data::Enum(data) = &input.data else {
        return Err(Error::new_spanned(name, "VescChoice requires an enum"));
    };
    if data.variants.is_empty() {
        return Err(Error::new_spanned(name, "VescChoice enums cannot be empty"));
    }
    if input.attrs.iter().any(|attr| {
        attr.path().is_ident("derive")
            && attr.meta.to_token_stream().to_string().contains("Default")
    }) {
        return Err(Error::new_spanned(
            name,
            "VescChoice generates Default; remove Default from the derive list",
        ));
    }

    let mut variants = Vec::with_capacity(data.variants.len());
    let mut default_count = 0_u8;
    for (index, variant) in data.variants.iter().enumerate() {
        if !matches!(variant.fields, Fields::Unit) {
            return Err(Error::new_spanned(
                variant,
                "VescChoice variants must be fieldless",
            ));
        }
        let value = variant_value(variant, index)?;
        let (label, is_default) = variant_metadata(variant)?;
        if is_default {
            default_count = default_count.saturating_add(1);
        }
        variants.push(ChoiceVariant {
            ident: variant.ident.clone(),
            value,
            label,
            is_default,
        });
    }
    if default_count != 1 {
        return Err(Error::new(
            name.span(),
            "exactly one VescChoice variant must be marked #[vesc_choice(default)]",
        ));
    }

    let choices = variants.iter().map(|variant| {
        let value = i64::from(variant.value);
        let label = &variant.label;
        quote!(::vescpkg_rs::ConfigChoice { value: #value, label: #label })
    });
    let to_u8 = variants.iter().map(|variant| {
        let ident = &variant.ident;
        let value = variant.value;
        quote!(Self::#ident => #value)
    });
    let from_u8 = variants.iter().map(|variant| {
        let ident = &variant.ident;
        let value = variant.value;
        quote!(#value => Some(Self::#ident))
    });
    let Some(default) = variants
        .iter()
        .find(|variant| variant.is_default)
        .map(|variant| &variant.ident)
    else {
        return Err(Error::new(
            name.span(),
            "exactly one VescChoice variant must be marked #[vesc_choice(default)]",
        ));
    };

    Ok(quote! {
        impl ::vescpkg_rs::VescChoice for #name {
            const CHOICES: &'static [::vescpkg_rs::ConfigChoice] = &[#(#choices),*];
            const DEFAULT: Self = Self::#default;

            fn to_u8(self) -> u8 {
                match self { #(#to_u8),* }
            }

            fn from_u8(value: u8) -> ::core::option::Option<Self> {
                match value { #(#from_u8),*, _ => None }
            }
        }

        impl ::core::default::Default for #name {
            fn default() -> Self { Self::#default }
        }
    })
}

use quote::ToTokens;

#[cfg(test)]
mod tests {
    use super::expand;
    use syn::{DeriveInput, parse_quote};

    #[test]
    fn expands_typed_choice_mapping_and_default() {
        let input: DeriveInput = parse_quote! {
            #[repr(u8)]
            enum Mode {
                #[vesc_choice(label = "Coast", default)]
                Coast = 0,
                #[vesc_choice(label = "Brake")]
                Brake = 1,
            }
        };
        let generated = expand(&input).unwrap().to_string();
        assert!(generated.contains("impl :: vescpkg_rs :: VescChoice for Mode"));
        assert!(generated.contains("fn from_u8"));
        assert!(generated.contains("ConfigChoice"));
        assert!(generated.contains("impl :: core :: default :: Default for Mode"));
        assert!(generated.contains("Self :: Coast"));
    }

    #[test]
    fn rejects_repr_tag_and_default_mismatches() {
        let wrong_repr: DeriveInput = parse_quote! {
            enum Mode { #[vesc_choice(label = "Off", default)] Off = 0 }
        };
        assert!(expand(&wrong_repr).is_err());

        let gap: DeriveInput = parse_quote! {
            #[repr(u8)]
            enum Mode {
                #[vesc_choice(label = "Off", default)] Off = 0,
                #[vesc_choice(label = "On")] On = 2,
            }
        };
        assert!(expand(&gap).is_err());

        let no_default: DeriveInput = parse_quote! {
            #[repr(u8)]
            enum Mode {
                #[vesc_choice(label = "Off")] Off = 0,
            }
        };
        assert!(expand(&no_default).is_err());
    }
}
