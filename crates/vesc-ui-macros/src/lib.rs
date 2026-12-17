//! Derive macros for VESC UI protocol schemas.
#![deny(clippy::pedantic)]
#![warn(missing_docs)]
#![cfg_attr(
    not(test),
    deny(
        clippy::expect_used,
        clippy::panic,
        clippy::todo,
        clippy::unimplemented,
        clippy::unreachable,
        clippy::unwrap_used
    )
)]

use proc_macro::TokenStream;
use quote::quote;
use syn::{
    Data, DeriveInput, Expr, ExprLit, Fields, Lit, LitBool, LitInt, LitStr, Type,
    parse_macro_input, spanned::Spanned,
};

/// Derive a configuration protocol from a named-field struct.
#[proc_macro_derive(ConfigUi, attributes(vesc_ui))]
pub fn derive_config_ui(input: TokenStream) -> TokenStream {
    expand(parse_macro_input!(input as DeriveInput), Kind::Config)
        .unwrap_or_else(syn::Error::into_compile_error)
        .into()
}

/// Derive a realtime telemetry protocol from a named-field struct.
#[proc_macro_derive(RealtimeUi, attributes(vesc_ui))]
pub fn derive_realtime_ui(input: TokenStream) -> TokenStream {
    expand(parse_macro_input!(input as DeriveInput), Kind::Realtime)
        .unwrap_or_else(syn::Error::into_compile_error)
        .into()
}

#[derive(Clone, Copy)]
enum Kind {
    Config,
    Realtime,
}

#[derive(Default)]
struct FieldOptions {
    label: Option<String>,
    unit: Option<String>,
    min: Option<f64>,
    max: Option<f64>,
    step: Option<f64>,
    help: Option<String>,
    scale: Option<f64>,
    enum_variants: Option<String>,
    default: Option<DefaultValue>,
    decimals: Option<u8>,
}

enum DefaultValue {
    Bool(bool),
    Int(i64),
    Float(f64),
}

struct StructOptions {
    id: u8,
    write_id: u8,
    poll_ms: u16,
    endian: proc_macro2::TokenStream,
}

fn parse_struct_options(
    attrs: &[syn::Attribute],
    name: &syn::Ident,
    kind: Kind,
) -> syn::Result<StructOptions> {
    let mut id = None;
    let mut write_id = None;
    let mut poll_ms = None;
    let mut endian = None;
    for attr in attrs.iter().filter(|a| a.path().is_ident("vesc_ui")) {
        attr.parse_nested_meta(|meta| {
            let is_config = match kind {
                Kind::Config => true,
                Kind::Realtime => false,
            };
            if (!is_config && meta.path.is_ident("id"))
                || (is_config && meta.path.is_ident("read_id"))
            {
                id = Some(meta.value()?.parse::<LitInt>()?.base10_parse::<u8>()?);
            } else if is_config && meta.path.is_ident("write_id") {
                write_id = Some(meta.value()?.parse::<LitInt>()?.base10_parse::<u8>()?);
            } else if !is_config && meta.path.is_ident("poll_ms") {
                poll_ms = Some(meta.value()?.parse::<LitInt>()?.base10_parse::<u16>()?);
            } else if meta.path.is_ident("endian") {
                endian = Some(meta.value()?.parse::<LitStr>()?.value());
            } else {
                return Err(meta.error("unknown vesc_ui struct option"));
            }
            Ok(())
        })?;
    }
    let id =
        id.ok_or_else(|| syn::Error::new_spanned(name, "missing required vesc_ui id/read_id"))?;
    let write_id = match kind {
        Kind::Config => write_id
            .ok_or_else(|| syn::Error::new_spanned(name, "missing required vesc_ui write_id"))?,
        Kind::Realtime => 0,
    };
    Ok(StructOptions {
        id,
        write_id,
        poll_ms: poll_ms.unwrap_or(100),
        endian: endianness(endian.as_deref(), name)?,
    })
}

fn parse_field_options(attrs: &[syn::Attribute], ident: &syn::Ident) -> syn::Result<FieldOptions> {
    let mut options = FieldOptions::default();
    for attr in attrs.iter().filter(|a| a.path().is_ident("vesc_ui")) {
        attr.parse_nested_meta(|meta| {
            let key = meta
                .path
                .get_ident()
                .map(ToString::to_string)
                .ok_or_else(|| meta.error("expected option name"))?;
            let value = meta.value()?;
            match key.as_str() {
                "label" => options.label = Some(value.parse::<LitStr>()?.value()),
                "unit" => options.unit = Some(value.parse::<LitStr>()?.value()),
                "help" => options.help = Some(value.parse::<LitStr>()?.value()),
                "enum_variants" => {
                    options.enum_variants = Some(value.parse::<LitStr>()?.value());
                }
                "min" => options.min = Some(parse_number(value.parse()?)?),
                "max" => options.max = Some(parse_number(value.parse()?)?),
                "step" => options.step = Some(parse_number(value.parse()?)?),
                "scale" => options.scale = Some(parse_number(value.parse()?)?),
                "decimals" => {
                    options.decimals = Some(value.parse::<LitInt>()?.base10_parse::<u8>()?);
                }
                "default" => options.default = Some(parse_default(value.parse()?)?),
                _ => return Err(meta.error("unknown vesc_ui field option")),
            }
            Ok(())
        })?;
    }
    if options.min.is_some() != options.max.is_some() {
        return Err(syn::Error::new_spanned(
            ident,
            "min and max must be specified together",
        ));
    }
    Ok(options)
}

fn expand(input: DeriveInput, kind: Kind) -> syn::Result<proc_macro2::TokenStream> {
    let name = input.ident;
    let fields = match input.data {
        Data::Struct(data) => match data.fields {
            Fields::Named(fields) => fields.named,
            _ => {
                return Err(syn::Error::new_spanned(
                    name,
                    "UI derives require named fields",
                ));
            }
        },
        _ => return Err(syn::Error::new_spanned(name, "UI derives require a struct")),
    };
    let StructOptions {
        id,
        write_id,
        poll_ms,
        endian,
    } = parse_struct_options(&input.attrs, &name, kind)?;
    let is_config = match kind {
        Kind::Config => true,
        Kind::Realtime => false,
    };
    let mut offset = 0usize;
    let mut emitted = Vec::new();
    for field in fields {
        let ident = field
            .ident
            .ok_or_else(|| syn::Error::new_spanned(&name, "expected named field"))?;
        let options = parse_field_options(&field.attrs, &ident)?;
        let (wire, width) = wire_type(&field.ty, &options, &ident)?;
        let field_offset = offset;
        offset += width;
        let id_text = ident.to_string();
        let label_text = options.label.unwrap_or_else(|| title_case(&id_text));
        let id_lit = LitStr::new(&id_text, ident.span());
        let label_lit = LitStr::new(&label_text, ident.span());
        let unit = option_string(options.unit);
        let help = option_string(options.help);
        let range = if let (Some(min), Some(max)) = (options.min, options.max) {
            let step = options
                .step
                .map_or_else(|| quote!(None), |v| quote!(Some(#v)));
            quote!(Some(::vesc_ui_schema::NumericRange { min: #min, max: #max, step: #step }))
        } else {
            if options.step.is_some() {
                return Err(syn::Error::new_spanned(&ident, "step requires min and max"));
            }
            quote!(None)
        };
        let declaration = match options.default {
            Some(DefaultValue::Bool(v)) if options.enum_variants.is_none() => {
                quote!(Some(::vesc_ui_schema::FieldDefault::Bool(#v)))
            }
            Some(DefaultValue::Int(v)) if options.enum_variants.is_some() => {
                let v = u8::try_from(v)
                    .map_err(|_| syn::Error::new_spanned(&ident, "enum default must fit u8"))?;
                quote!(Some(::vesc_ui_schema::FieldDefault::Enum(#v)))
            }
            Some(DefaultValue::Int(v)) => quote!(Some(::vesc_ui_schema::FieldDefault::Int(#v))),
            Some(DefaultValue::Float(v)) => quote!(Some(::vesc_ui_schema::FieldDefault::Float(#v))),
            Some(DefaultValue::Bool(_)) => {
                return Err(syn::Error::new_spanned(
                    &ident,
                    "boolean default requires bool field",
                ));
            }
            None => quote!(None),
        };
        if is_config {
            emitted.push(quote!(::vesc_ui_schema::ConfigField { id: #id_lit.to_owned(), label: #label_lit.to_owned(), wire_type: #wire, offset: #field_offset, unit: #unit, range: #range, default_value: #declaration, help: #help }));
        } else {
            let decimals = options
                .decimals
                .map_or_else(|| quote!(None), |v| quote!(Some(#v)));
            emitted.push(quote!(::vesc_ui_schema::RealtimeField { id: #id_lit.to_owned(), label: #label_lit.to_owned(), wire_type: #wire, offset: #field_offset, unit: #unit, range: #range, decimals: #decimals }));
        }
    }
    if is_config {
        Ok(
            quote! { impl ::vesc_ui_schema::ConfigUiSchema for #name { fn config_protocol() -> ::vesc_ui_schema::ConfigProtocol { ::vesc_ui_schema::ConfigProtocol { read_command_id: #id, write_command_id: #write_id, endianness: #endian, payload_len: #offset, fields: vec![#(#emitted),*] } } } },
        )
    } else {
        Ok(
            quote! { impl ::vesc_ui_schema::RealtimeUiSchema for #name { fn realtime_protocol() -> ::vesc_ui_schema::RealtimeProtocol { ::vesc_ui_schema::RealtimeProtocol { command_id: #id, poll_interval_ms: #poll_ms, endianness: #endian, payload_len: #offset, fields: vec![#(#emitted),*] } } } },
        )
    }
}

fn endianness(
    value: Option<&str>,
    span: &impl quote::ToTokens,
) -> syn::Result<proc_macro2::TokenStream> {
    match value.unwrap_or("be") {
        "be" => Ok(quote!(::vesc_ui_schema::Endianness::Big)),
        "le" => Ok(quote!(::vesc_ui_schema::Endianness::Little)),
        _ => Err(syn::Error::new_spanned(span, "endian must be `be` or `le`")),
    }
}

fn parse_number(expr: Expr) -> syn::Result<f64> {
    match expr {
        Expr::Lit(ExprLit {
            lit: Lit::Int(v), ..
        }) => v.base10_parse::<f64>(),
        Expr::Lit(ExprLit {
            lit: Lit::Float(v), ..
        }) => v.base10_parse::<f64>(),
        Expr::Unary(syn::ExprUnary {
            op: syn::UnOp::Neg(_),
            expr,
            ..
        }) => Ok(-parse_number(*expr)?),
        _ => Err(syn::Error::new_spanned(expr, "expected numeric literal")),
    }
}

fn parse_default(expr: Expr) -> syn::Result<DefaultValue> {
    match expr {
        Expr::Lit(ExprLit {
            lit: Lit::Bool(LitBool { value, .. }),
            ..
        }) => Ok(DefaultValue::Bool(value)),
        Expr::Lit(ExprLit {
            lit: Lit::Int(v), ..
        }) => Ok(DefaultValue::Int(v.base10_parse::<i64>()?)),
        Expr::Lit(ExprLit {
            lit: Lit::Float(v), ..
        }) => Ok(DefaultValue::Float(v.base10_parse::<f64>()?)),
        Expr::Unary(syn::ExprUnary {
            op: syn::UnOp::Neg(op),
            expr,
            ..
        }) => match parse_default(*expr)? {
            DefaultValue::Int(value) => Ok(DefaultValue::Int(-value)),
            DefaultValue::Float(value) => Ok(DefaultValue::Float(-value)),
            DefaultValue::Bool(_) => Err(syn::Error::new_spanned(op, "invalid negative default")),
        },
        _ => Err(syn::Error::new_spanned(
            expr,
            "default must be a bool, integer, or float literal",
        )),
    }
}

fn wire_type(
    ty: &Type,
    options: &FieldOptions,
    span: &impl quote::ToTokens,
) -> syn::Result<(proc_macro2::TokenStream, usize)> {
    if let Some(labels) = &options.enum_variants {
        if options.scale.is_some() {
            return Err(syn::Error::new_spanned(
                span,
                "scale cannot be combined with enum_variants",
            ));
        }
        let Type::Path(type_path) = ty else {
            return Err(syn::Error::new_spanned(
                ty,
                "enum_variants requires u8 or a single-byte enum type",
            ));
        };
        let type_name = type_path
            .path
            .get_ident()
            .map(ToString::to_string)
            .unwrap_or_default();
        if type_name == "bool"
            || type_name == "i8"
            || type_name == "u16"
            || type_name == "i16"
            || type_name == "u32"
            || type_name == "i32"
            || type_name == "f32"
        {
            return Err(syn::Error::new_spanned(
                ty,
                "enum_variants requires u8 or a single-byte enum type",
            ));
        }
        let variants: syn::Result<Vec<_>> = labels.split(',').enumerate().map(|(i, label)| {
            let value = u8::try_from(i).map_err(|_| syn::Error::new_spanned(span, "enum has more than 256 variants"))?;
            let label = label.trim();
            let ident = LitStr::new(&snake(label), span.span());
            let text = LitStr::new(label, span.span());
            Ok(quote!(::vesc_ui_schema::EnumVariant { value: #value, id: #ident.to_owned(), label: #text.to_owned() }))
        }).collect();
        let variants = variants?;
        return Ok((
            quote!(::vesc_ui_schema::WireType::Enum {
                variants: vec![#(#variants),*]
            }),
            1,
        ));
    }
    let Type::Path(path) = ty else {
        return Err(syn::Error::new_spanned(ty, "unsupported UI field type"));
    };
    let ident = path
        .path
        .get_ident()
        .ok_or_else(|| syn::Error::new_spanned(ty, "unsupported UI field type"))?
        .to_string();
    let result = match (ident.as_str(), options.scale) {
        ("bool", None) => quote!(::vesc_ui_schema::WireType::Bool),
        ("u8", None) => quote!(::vesc_ui_schema::WireType::U8),
        ("i8", None) => quote!(::vesc_ui_schema::WireType::I8),
        ("u16", None) => quote!(::vesc_ui_schema::WireType::U16),
        ("i16", None) => quote!(::vesc_ui_schema::WireType::I16),
        ("i16", Some(scale)) => quote!(::vesc_ui_schema::WireType::ScaledI16 { scale: #scale }),
        ("u32", None) => quote!(::vesc_ui_schema::WireType::U32),
        ("i32", None) => quote!(::vesc_ui_schema::WireType::I32),
        ("i32", Some(scale)) => quote!(::vesc_ui_schema::WireType::ScaledI32 { scale: #scale }),
        ("f32", None) => quote!(::vesc_ui_schema::WireType::F32),
        _ => {
            return Err(syn::Error::new_spanned(
                ty,
                "unsupported field type or invalid scale",
            ));
        }
    };
    let width = match ident.as_str() {
        "bool" | "u8" | "i8" => 1,
        "u16" | "i16" => 2,
        _ => 4,
    };
    Ok((result, width))
}

fn option_string(value: Option<String>) -> proc_macro2::TokenStream {
    value.map_or_else(|| quote!(None), |v| quote!(Some(#v.to_owned())))
}
fn title_case(value: &str) -> String {
    value
        .split('_')
        .filter(|part| !part.is_empty())
        .map(|part| {
            let mut chars = part.chars();
            chars.next().map_or_else(String::new, |first| {
                first.to_uppercase().collect::<String>() + chars.as_str()
            })
        })
        .collect::<Vec<_>>()
        .join(" ")
}
fn snake(value: &str) -> String {
    value
        .trim()
        .chars()
        .enumerate()
        .fold(String::new(), |mut out, (i, c)| {
            if c.is_ascii_uppercase() && i > 0 && !out.ends_with('_') {
                out.push('_');
            }
            if c.is_ascii_alphanumeric() {
                out.push(c.to_ascii_lowercase());
            } else if !out.ends_with('_') {
                out.push('_');
            }
            out
        })
        .trim_matches('_')
        .to_owned()
}
