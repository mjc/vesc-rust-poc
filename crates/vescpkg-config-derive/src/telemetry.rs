//! Derives telemetry and event schemas from Rust data types.

use proc_macro2::TokenStream;
use quote::quote;
use std::collections::HashSet;
use syn::{Data, DeriveInput, Error, Fields, LitInt, LitStr, Result};
use vescpkg_schema::contract::{
    ContractRecordKind, EventContract, EventVariantContract, TelemetryContract,
    TelemetryFieldContract,
};

/// Expand `VescTelemetry` for a named struct.
pub(crate) fn expand_telemetry(input: &DeriveInput) -> Result<TokenStream> {
    let name = &input.ident;
    let Data::Struct(data) = &input.data else {
        return Err(Error::new_spanned(name, "VescTelemetry requires a struct"));
    };
    let Fields::Named(fields) = &data.fields else {
        return Err(Error::new_spanned(
            name,
            "VescTelemetry requires named fields",
        ));
    };
    if fields.named.is_empty() || !input.generics.params.is_empty() {
        return Err(Error::new_spanned(
            name,
            "VescTelemetry requires a nonempty struct without generics",
        ));
    }

    let mut ids = HashSet::new();
    let mut names = HashSet::new();
    let mut metadata = Vec::new();
    let mut contract_fields = Vec::new();
    for field in &fields.named {
        let mut parsed = None;
        for attr in &field.attrs {
            if attr.path().is_ident("metric") {
                if parsed.is_some() {
                    return Err(Error::new_spanned(
                        attr,
                        "duplicate #[metric(...)] attribute",
                    ));
                }
                parsed = Some(parse_metric(attr)?);
            }
        }
        let (id, metric_name, unit) = parsed.ok_or_else(|| {
            Error::new_spanned(field, "each VescTelemetry field requires #[metric(...)]")
        })?;
        if !ids.insert(id) {
            return Err(Error::new_spanned(
                field,
                format!("duplicate telemetry metric id {id}"),
            ));
        }
        if !names.insert(metric_name.value()) {
            return Err(Error::new_spanned(field, "duplicate telemetry metric name"));
        }
        let field_name = &metric_name;
        let unit = unit.unwrap_or_else(|| LitStr::new(infer_unit(&field.ty), field.ty.span()));
        contract_fields.push(TelemetryFieldContract {
            id,
            name: metric_name.value(),
            unit: unit.value(),
        });
        metadata.push(quote! {
            ::vescpkg_rs::TelemetryFieldMeta { id: #id, name: #field_name, unit: #unit }
        });
    }
    let contract = crate::contract_record(
        ContractRecordKind::Telemetry,
        &TelemetryContract {
            type_name: name.to_string(),
            fields: contract_fields,
        },
    );
    Ok(quote! {
        #contract
        impl ::vescpkg_rs::TelemetrySchema for #name {
            const FIELDS: &'static [::vescpkg_rs::TelemetryFieldMeta] = &[#(#metadata),*];
        }
    })
}

fn parse_metric(attr: &syn::Attribute) -> Result<(u16, LitStr, Option<LitStr>)> {
    let mut id = None;
    let mut name = None;
    let mut unit = None;
    attr.parse_nested_meta(|meta| {
        if meta.path.is_ident("id") {
            if id.is_some() {
                return Err(meta.error("duplicate metric id"));
            }
            let value: LitInt = meta.value()?.parse()?;
            id = Some(value.base10_parse::<u16>()?);
        } else if meta.path.is_ident("name") {
            if name.is_some() {
                return Err(meta.error("duplicate metric name"));
            }
            name = Some(meta.value()?.parse::<LitStr>()?);
        } else if meta.path.is_ident("unit") {
            if unit.is_some() {
                return Err(meta.error("duplicate metric unit"));
            }
            unit = Some(meta.value()?.parse::<LitStr>()?);
        } else {
            return Err(meta.error("expected id, name or unit"));
        }
        Ok(())
    })?;
    let id = id.ok_or_else(|| Error::new_spanned(attr, "metric requires id = <u16>"))?;
    let name = name.ok_or_else(|| Error::new_spanned(attr, "metric requires name = \"...\""))?;
    if name.value().is_empty() {
        return Err(Error::new_spanned(&name, "metric name must not be empty"));
    }
    Ok((id, name, unit))
}

fn infer_unit(ty: &syn::Type) -> &'static str {
    let ty = inner_type(ty);
    let Some(segment) = last_segment(ty) else {
        return "";
    };
    vescpkg_schema::units::telemetry_unit_suffix(&segment.ident.to_string())
}

fn inner_type(ty: &syn::Type) -> &syn::Type {
    if let syn::Type::Path(path) = ty
        && let Some(segment) = path.path.segments.last()
        && matches!(segment.ident.to_string().as_str(), "Option" | "MetricSlot")
        && let syn::PathArguments::AngleBracketed(args) = &segment.arguments
        && let Some(syn::GenericArgument::Type(inner)) = args.args.first()
    {
        return inner_type(inner);
    }
    ty
}

fn last_segment(ty: &syn::Type) -> Option<&syn::PathSegment> {
    let syn::Type::Path(path) = ty else {
        return None;
    };
    path.path.segments.last()
}

/// Expand `VescEvent` for an enum.
pub(crate) fn expand_event(input: &DeriveInput) -> Result<TokenStream> {
    let name = &input.ident;
    let Data::Enum(data) = &input.data else {
        return Err(Error::new_spanned(name, "VescEvent requires an enum"));
    };
    if data.variants.is_empty() || !input.generics.params.is_empty() {
        return Err(Error::new_spanned(
            name,
            "VescEvent requires a nonempty enum without generics",
        ));
    }
    let mut ids = HashSet::new();
    let mut names = HashSet::new();
    let mut metadata = Vec::new();
    let mut arms = Vec::new();
    let mut name_arms = Vec::new();
    let mut value_arms = Vec::new();
    let mut contract_variants = Vec::new();
    for variant in &data.variants {
        let ident = &variant.ident;
        let mut parsed = None;
        for attr in &variant.attrs {
            if attr.path().is_ident("event") {
                if parsed.is_some() {
                    return Err(Error::new_spanned(
                        attr,
                        "duplicate #[event(...)] attribute",
                    ));
                }
                parsed = Some(parse_event(attr, &ident.to_string())?);
            }
        }
        let (id, event_name) = parsed.ok_or_else(|| {
            Error::new_spanned(
                variant,
                "each VescEvent variant requires #[event(id = <u16>)]",
            )
        })?;
        if !ids.insert(id) {
            return Err(Error::new_spanned(
                variant,
                format!("duplicate event id {id}"),
            ));
        }
        if !names.insert(event_name.value()) {
            return Err(Error::new_spanned(variant, "duplicate event name"));
        }
        metadata.push(quote! {
            ::vescpkg_rs::EventVariantMeta { id: #id, name: #event_name }
        });
        contract_variants.push(EventVariantContract {
            id,
            name: event_name.value(),
        });
        let pattern = match &variant.fields {
            Fields::Unit => quote!(Self::#ident),
            Fields::Unnamed(_) => quote!(Self::#ident(..)),
            Fields::Named(_) => quote!(Self::#ident { .. }),
        };
        arms.push(quote!(#pattern => #id));
        name_arms.push(quote!(#pattern => #event_name));
        match &variant.fields {
            Fields::Unnamed(fields) if fields.unnamed.len() == 1 => {
                value_arms.push(quote! {
                    Self::#ident(value) => ::vescpkg_rs::MetricValue::as_telemetry_f32(value)
                });
            }
            Fields::Unit => value_arms.push(quote!(Self::#ident => 0.0_f32)),
            Fields::Unnamed(_) => value_arms.push(quote!(Self::#ident(..) => 0.0_f32)),
            Fields::Named(_) => value_arms.push(quote!(Self::#ident { .. } => 0.0_f32)),
        }
    }
    let contract = crate::contract_record(
        ContractRecordKind::Event,
        &EventContract {
            type_name: name.to_string(),
            variants: contract_variants,
        },
    );
    Ok(quote! {
        #contract
        impl ::vescpkg_rs::EventSchema for #name {
            const VARIANTS: &'static [::vescpkg_rs::EventVariantMeta] = &[#(#metadata),*];
            fn event_id(self) -> u16 {
                match self { #(#arms),* }
            }
        }

        impl ::vescpkg_rs::EventRecord for #name {
            fn event_name(self) -> &'static str {
                match self { #(#name_arms),* }
            }

            fn event_value(self) -> f32 {
                match self { #(#value_arms),* }
            }
        }
    })
}

fn parse_event(attr: &syn::Attribute, default_name: &str) -> Result<(u16, LitStr)> {
    let mut id = None;
    let mut name = None;
    attr.parse_nested_meta(|meta| {
        if meta.path.is_ident("id") {
            if id.is_some() {
                return Err(meta.error("duplicate event id"));
            }
            let value: LitInt = meta.value()?.parse()?;
            id = Some(value.base10_parse::<u16>()?);
        } else if meta.path.is_ident("name") {
            if name.is_some() {
                return Err(meta.error("duplicate event name"));
            }
            name = Some(meta.value()?.parse::<LitStr>()?);
        } else {
            return Err(meta.error("expected id or name"));
        }
        Ok(())
    })?;
    let id = id.ok_or_else(|| Error::new_spanned(attr, "event requires id = <u16>"))?;
    let name = name.unwrap_or_else(|| LitStr::new(default_name, attr.path().span()));
    if name.value().is_empty() {
        return Err(Error::new_spanned(&name, "event name must not be empty"));
    }
    Ok((id, name))
}

use syn::spanned::Spanned;

#[cfg(test)]
mod tests {
    use super::{expand_event, expand_telemetry};
    use quote::quote;
    use syn::DeriveInput;

    fn parse(input: proc_macro2::TokenStream) -> DeriveInput {
        syn::parse2(input).unwrap()
    }

    #[test]
    fn telemetry_expansion_infers_inner_units_and_allows_override() {
        let input = parse(quote! {
            struct Metrics {
                #[metric(id = 1, name = "bus")]
                bus: Option<::vescpkg_rs::Voltage>,
                #[metric(id = 2, name = "speed", unit = "km/h")]
                speed: MetricSlot<Speed>,
            }
        });
        let expanded = expand_telemetry(&input).unwrap().to_string();
        assert!(expanded.contains("TelemetrySchema"));
        assert!(expanded.contains("name : \"bus\" , unit : \"V\""));
        assert!(expanded.contains("name : \"speed\" , unit : \"km/h\""));
    }

    #[test]
    fn telemetry_rejects_duplicate_ids_and_empty_names() {
        let duplicate = parse(quote! {
            struct Metrics {
                #[metric(id = 1, name = "a")] a: Voltage,
                #[metric(id = 1, name = "b")] b: Current,
            }
        });
        assert!(
            expand_telemetry(&duplicate)
                .unwrap_err()
                .to_string()
                .contains("duplicate telemetry metric id")
        );
        let empty = parse(quote! {
            struct Metrics { #[metric(id = 1, name = "")] value: Voltage }
        });
        assert!(
            expand_telemetry(&empty)
                .unwrap_err()
                .to_string()
                .contains("must not be empty")
        );
    }

    #[test]
    fn event_expansion_matches_every_variant_shape() {
        let input = parse(quote! {
            enum Events {
                #[event(id = 1)] Started,
                #[event(id = 2)] Value(u32),
                #[event(id = 3, name = "changed")] Changed { value: bool },
            }
        });
        let expanded = expand_event(&input).unwrap().to_string();
        assert!(expanded.contains("Self :: Started => 1u16"));
        assert!(expanded.contains("Self :: Value (..) => 2u16"));
        assert!(expanded.contains("Self :: Changed { .. } => 3u16"));
        assert!(expanded.contains("name : \"Started\""));
        assert!(expanded.contains("impl :: vescpkg_rs :: EventRecord for Events"));
        assert!(expanded.contains("fn event_name"));
        assert!(expanded.contains("fn event_value"));
        assert!(expanded.contains("MetricValue :: as_telemetry_f32"));
    }

    #[test]
    fn event_rejects_duplicate_ids() {
        let input = parse(quote! {
            enum Events {
                #[event(id = 1)] First,
                #[event(id = 1)] Second,
            }
        });
        assert!(
            expand_event(&input)
                .unwrap_err()
                .to_string()
                .contains("duplicate event id")
        );
    }
}
