//! Fixed-layout VESC app-data message derive.

use proc_macro2::TokenStream;
use quote::quote;
use syn::{Data, DeriveInput, Error, Fields, Ident, Result, Type};
use vescpkg_schema::contract::{ContractRecordKind, MessageContract, MessageFieldContract};

#[derive(Clone)]
struct Scalar {
    ident: Ident,
    ty: Type,
    wire: String,
    width: usize,
    min: Option<TokenStream>,
    max: Option<TokenStream>,
    choice: bool,
    unit: Option<(String, String, String, String)>,
    bytes: bool,
}

fn message_bounds(field: &syn::Field) -> Result<(bool, Option<TokenStream>, Option<TokenStream>)> {
    let (mut choice, mut min, mut max) = (false, None, None);
    for attr in &field.attrs {
        if attr.path().is_ident("vesc_message") {
            attr.parse_nested_meta(|meta| {
                if meta.path.is_ident("choice") {
                    choice = true;
                    return Ok(());
                }
                let destination = if meta.path.is_ident("min") {
                    &mut min
                } else if meta.path.is_ident("max") {
                    &mut max
                } else {
                    return Err(meta.error("expected choice, min or max"));
                };
                if destination
                    .replace(meta.value()?.parse::<syn::Expr>()?.into_token_stream())
                    .is_some()
                {
                    return Err(meta.error("duplicate message bound"));
                }
                Ok(())
            })?;
        }
    }
    Ok((choice, min, max))
}

fn unit_mapping(type_name: &str) -> Option<(String, String, String, String)> {
    let spec = vescpkg_schema::units::unit_spec(type_name)?;
    Some((
        spec.type_name.into(),
        spec.getter.into(),
        spec.constructor.into(),
        spec.message_unit.into(),
    ))
}

fn scalar_wire(
    field: &syn::Field,
    type_name: &str,
    choice: bool,
    unit: Option<&(String, String, String, String)>,
) -> Result<(String, usize)> {
    if choice {
        return Ok(("choice".to_owned(), 1));
    }
    if unit.is_some() {
        return Ok(("f32".to_owned(), 4));
    }
    match type_name {
        "bool" | "u8" | "i8" => Ok((type_name.to_owned(), 1)),
        "u16" | "i16" => Ok((type_name.to_owned(), 2)),
        "u32" | "i32" | "f32" => Ok((type_name.to_owned(), 4)),
        _ => Err(Error::new_spanned(
            &field.ty,
            "VescMessage supports bool, u8/i8, u16/i16, and u32/i32/f32 fields",
        )),
    }
}

fn scalar(field: &syn::Field) -> Result<Scalar> {
    let ident = field
        .ident
        .clone()
        .ok_or_else(|| Error::new_spanned(field, "message fields must be named"))?;
    if let Type::Array(array) = &field.ty {
        let Type::Path(element) = array.elem.as_ref() else {
            return Err(Error::new_spanned(
                &array.elem,
                "VescMessage byte arrays must use u8 elements",
            ));
        };
        let is_u8 = element
            .path
            .segments
            .last()
            .is_some_and(|segment| segment.ident == "u8");
        if !is_u8 {
            return Err(Error::new_spanned(
                &array.elem,
                "VescMessage byte arrays must use u8 elements",
            ));
        }
        let syn::Expr::Lit(syn::ExprLit {
            lit: syn::Lit::Int(length),
            ..
        }) = &array.len
        else {
            return Err(Error::new_spanned(
                &array.len,
                "VescMessage byte array length must be an integer literal from 1 to 64",
            ));
        };
        let width = length.base10_parse::<usize>()?;
        if !(1..=64).contains(&width) {
            return Err(Error::new_spanned(
                length,
                "VescMessage byte array length must be between 1 and 64",
            ));
        }
        let (choice, min, max) = message_bounds(field)?;
        if choice || min.is_some() || max.is_some() {
            return Err(Error::new_spanned(
                field,
                "min, max and choice attributes are not supported on byte arrays",
            ));
        }
        return Ok(Scalar {
            ident,
            ty: field.ty.clone(),
            wire: "bytes".to_owned(),
            width,
            min: None,
            max: None,
            choice: false,
            unit: None,
            bytes: true,
        });
    }
    let Type::Path(path) = &field.ty else {
        return Err(Error::new_spanned(
            &field.ty,
            "message fields must use supported scalar types",
        ));
    };
    let Some(segment) = path.path.segments.last() else {
        return Err(Error::new_spanned(
            &field.ty,
            "unsupported message field type",
        ));
    };
    let (choice, min, max) = message_bounds(field)?;
    if choice && (min.is_some() || max.is_some()) {
        return Err(Error::new_spanned(
            field,
            "#[vesc_message(choice)] does not support min or max",
        ));
    }
    let type_name = segment.ident.to_string();
    let unit = unit_mapping(&type_name);
    let (wire, width) = scalar_wire(field, &type_name, choice, unit.as_ref())?;
    Ok(Scalar {
        ident,
        ty: field.ty.clone(),
        wire,
        width,
        min,
        max,
        choice,
        unit,
        bytes: false,
    })
}

use quote::ToTokens;

fn id(input: &DeriveInput) -> Result<u16> {
    let mut id = None;
    for attr in &input.attrs {
        if !attr.path().is_ident("vesc_message") {
            continue;
        }
        attr.parse_nested_meta(|meta| {
            if !meta.path.is_ident("id") {
                return Err(meta.error("expected id = <u16>"));
            }
            let value = meta
                .value()?
                .parse::<syn::LitInt>()?
                .base10_parse::<u16>()?;
            if id.replace(value).is_some() {
                return Err(meta.error("duplicate message id"));
            }
            Ok(())
        })?;
    }
    id.ok_or_else(|| {
        Error::new_spanned(
            &input.ident,
            "VescMessage requires #[vesc_message(id = ...)]",
        )
    })
}

fn layout(fields: &[Scalar], start: usize) -> Vec<(Scalar, usize)> {
    let mut offset = start;
    fields
        .iter()
        .cloned()
        .map(|field| {
            let at = offset;
            offset += field.width;
            (field, at)
        })
        .collect()
}

fn validation(field: &Scalar, value: &TokenStream) -> TokenStream {
    let ident = &field.ident;
    let mut checks = TokenStream::new();
    let scalar_value = field.unit.as_ref().map_or_else(
        || value.clone(),
        |(_, getter, _, _)| {
            let getter = Ident::new(getter, ident.span());
            quote!(#value.#getter())
        },
    );
    if let Some(min) = &field.min {
        checks.extend(quote!(if #scalar_value < #min { return Err(::vescpkg_rs::MessageError::InvalidValue(stringify!(#ident))); }));
    }
    if let Some(max) = &field.max {
        checks.extend(quote!(if #scalar_value > #max { return Err(::vescpkg_rs::MessageError::InvalidValue(stringify!(#ident))); }));
    }
    if field.wire == "f32" {
        checks.extend(quote!(if !(#scalar_value).is_finite() { return Err(::vescpkg_rs::MessageError::InvalidValue(stringify!(#ident))); }));
    }
    checks
}

fn encode_field(field: &Scalar, offset: usize, value: &TokenStream) -> TokenStream {
    let end = offset + field.width;
    if field.bytes {
        quote! { output.get_mut(#offset..#end).ok_or(::vescpkg_rs::MessageError::LengthMismatch)?.copy_from_slice(&#value); }
    } else if field.choice {
        quote! { output[#offset] = ::vescpkg_rs::VescChoice::to_u8(#value); }
    } else if let Some((_, getter, _, _)) = &field.unit {
        let getter = Ident::new(getter, field.ident.span());
        quote! { output.get_mut(#offset..#end).ok_or(::vescpkg_rs::MessageError::LengthMismatch)?.copy_from_slice(&(#value.#getter()).to_be_bytes()); }
    } else if field.wire == "bool" {
        quote! { *output.get_mut(#offset).ok_or(::vescpkg_rs::MessageError::LengthMismatch)? = u8::from(#value); }
    } else {
        quote! {
            output.get_mut(#offset..#end)
                .ok_or(::vescpkg_rs::MessageError::LengthMismatch)?
                .copy_from_slice(&(#value).to_be_bytes());
        }
    }
}

fn decode_field(field: &Scalar, offset: usize) -> TokenStream {
    let ident = &field.ident;
    let value = decode_value(field, offset);
    quote!(#ident: #value,)
}

fn decode_value(field: &Scalar, offset: usize) -> TokenStream {
    let end = offset + field.width;
    let ident = &field.ident;
    let ty = &field.ty;
    if field.bytes {
        quote! { input.get(#offset..#end).ok_or(::vescpkg_rs::MessageError::LengthMismatch)?.try_into().map_err(|_| ::vescpkg_rs::MessageError::LengthMismatch)? }
    } else if field.choice {
        let ty = &field.ty;
        quote! { <#ty as ::vescpkg_rs::VescChoice>::from_u8(*input.get(#offset).ok_or(::vescpkg_rs::MessageError::LengthMismatch)?).ok_or(::vescpkg_rs::MessageError::InvalidValue(stringify!(#ident)))? }
    } else if let Some((_, _, constructor, _)) = &field.unit {
        let constructor = Ident::new(constructor, field.ident.span());
        quote! { #ty::#constructor(<f32>::from_be_bytes(input.get(#offset..#end).ok_or(::vescpkg_rs::MessageError::LengthMismatch)?.try_into().map_err(|_| ::vescpkg_rs::MessageError::LengthMismatch)?)) }
    } else if field.wire == "bool" {
        let ident = &field.ident;
        quote! { match *input.get(#offset).ok_or(::vescpkg_rs::MessageError::LengthMismatch)? { 0 => false, 1 => true, _ => return Err(::vescpkg_rs::MessageError::InvalidValue(stringify!(#ident))) } }
    } else if field.width == 1 {
        let ty = &field.ty;
        quote! { <#ty>::from_be_bytes([*input.get(#offset).ok_or(::vescpkg_rs::MessageError::LengthMismatch)?]) }
    } else {
        let ty = &field.ty;
        quote! { <#ty>::from_be_bytes(input.get(#offset..#end).ok_or(::vescpkg_rs::MessageError::LengthMismatch)?.try_into().map_err(|_| ::vescpkg_rs::MessageError::LengthMismatch)?) }
    }
}

#[allow(
    clippy::too_many_lines,
    reason = "keeps generated struct codec layout together"
)]
fn struct_expand(input: &DeriveInput, id: u16, fields: &[Scalar]) -> TokenStream {
    let name = &input.ident;
    let fields = layout(fields, 2);
    let len = fields
        .last()
        .map_or(2, |(field, offset)| offset + field.width);
    let validations = fields.iter().map(|(field, _)| {
        let ident = &field.ident;
        validation(field, &quote!(self.#ident))
    });
    let decode_validations = fields.iter().map(|(field, _)| {
        let ident = &field.ident;
        validation(field, &quote!(value.#ident))
    });
    let encoders = fields.iter().map(|(field, offset)| {
        let ident = &field.ident;
        encode_field(field, *offset, &quote!(self.#ident))
    });
    let decoders = fields
        .iter()
        .map(|(field, offset)| decode_field(field, *offset));
    let field_docs = fields
        .iter()
        .map(|(field, offset)| {
            let name = field.ident.to_string();
            let wire = field
                .unit
                .as_ref()
                .map_or(field.wire.as_str(), |unit| unit.3.as_str());
            let width = field.width;
            format!(
                "{{\"name\":\"{name}\",\"type\":\"{wire}\",\"offset\":{offset},\"length\":{width}}}"
            )
        })
        .collect::<Vec<_>>()
        .join(",");
    let metadata = fields.iter().map(|(field, offset)| {
        let field_name = field.ident.to_string();
        let wire_type = field.unit.as_ref().map_or(field.wire.as_str(), |unit| unit.3.as_str());
        let width = field.width;
        quote!(::vescpkg_rs::MessageField { name: #field_name, wire_type: #wire_type, offset: #offset, length: #width })
    });
    let schema = format!("{{\"id\":{id},\"length\":{len},\"fields\":[{field_docs}]}}");
    let decoder = fields
        .iter()
        .map(|(field, offset)| {
            let property = field.ident.to_string();
            let getter = match field.wire.as_str() {
                "bool" | "u8" | "choice" => "getUint8",
                "i8" => "getInt8",
                "u16" => "getUint16",
                "i16" => "getInt16",
                "u32" => "getUint32",
                "i32" => "getInt32",
                "f32" => "getFloat32",
                "bytes" => "",
                _ => unreachable!(),
            };
            if field.bytes {
                format!("{property}: bytes.slice({offset}, {})", offset + field.width)
            } else if field.wire == "bool" {
                format!("{property}: (() => {{ const value = view.getUint8({offset}); if (value > 1) throw new TypeError('invalid {property}'); return value === 1; }})()")
            } else {
                let endian = if field.width == 1 { String::new() } else { ", false".to_owned() };
                format!("{property}: view.{getter}({offset}{endian})")
            }
        })
        .collect::<Vec<_>>()
        .join(", ");
    let js_checks = fields
        .iter()
        .filter_map(|(field, _)| {
            let property = field.ident.to_string();
            let min = field
                .min
                .as_ref()
                .map(ToTokens::to_token_stream)
                .map(|value| value.to_string());
            let max = field
                .max
                .as_ref()
                .map(ToTokens::to_token_stream)
                .map(|value| value.to_string());
            let bounds = match (min, max) {
                (Some(min), Some(max)) => Some(format!(
                    "value.{property} < ({min}) || value.{property} > ({max})"
                )),
                (Some(min), None) => Some(format!("value.{property} < ({min})")),
                (None, Some(max)) => Some(format!("value.{property} > ({max})")),
                (None, None) => None,
            };
            let finite =
                (field.wire == "f32").then(|| format!("!Number.isFinite(value.{property})"));
            let checks = [bounds, finite].into_iter().flatten().collect::<Vec<_>>();
            (!checks.is_empty()).then(|| {
                format!(
                    "if ({}) throw new RangeError('invalid {property}');",
                    checks.join(" || ")
                )
            })
        })
        .collect::<Vec<_>>()
        .join(" ");
    let setters = fields.iter().map(|(field, offset)| {
        let property = field.ident.to_string();
        if field.bytes {
            format!("if (value.{property} == null || typeof value.{property}.length !== 'number') throw new TypeError('invalid {property}'); if (value.{property}.length !== {}) throw new RangeError('invalid {property} length'); for (let index = 0; index < {}; index++) {{ const byte = value.{property}[index]; if (!Number.isInteger(byte) || byte < 0 || byte > 255) throw new RangeError('invalid {property} byte'); }} bytes.set(value.{property}, {offset});", field.width, field.width)
        } else if field.wire == "bool" {
            format!("if (typeof value.{property} !== 'boolean') throw new TypeError('invalid {property}'); view.setUint8({offset}, value.{property} ? 1 : 0);")
        } else {
            let setter = match field.wire.as_str() {
                "u8" | "choice" => "setUint8", "i8" => "setInt8", "u16" => "setUint16", "i16" => "setInt16",
                "u32" => "setUint32", "i32" => "setInt32", "f32" => "setFloat32", _ => unreachable!(),
            };
            let endian = if field.width == 1 { String::new() } else { ", false".to_owned() };
            format!("view.{setter}({offset}, value.{property}{endian});")
        }
    }).collect::<Vec<_>>().join(" ");
    let js = format!(
        "export const {name}Id = {id};\nexport function encode{name}(value) {{ const bytes = new Uint8Array({len}); const view = new DataView(bytes.buffer); view.setUint16(0, {id}, false); {js_checks} {setters} return bytes; }}\nexport function decode{name}(bytes) {{ if (bytes.byteLength !== {len}) throw new RangeError('invalid {name} length'); const view = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength); if (view.getUint16(0, false) !== {id}) throw new TypeError('invalid {name} id'); const value = {{{decoder}}}; {js_checks} return value; }}"
    );
    let contract = crate::contract_record(
        ContractRecordKind::Message,
        &MessageContract {
            type_name: name.to_string(),
            id,
            byte_len: len,
            qml_js: js.clone(),
            fields: fields
                .iter()
                .map(|(field, offset)| MessageFieldContract {
                    name: field.ident.to_string(),
                    wire_type: field
                        .unit
                        .as_ref()
                        .map_or(field.wire.clone(), |unit| unit.3.clone()),
                    offset: *offset,
                    length: field.width,
                })
                .collect(),
        },
    );
    quote! {
        #contract
        impl ::vescpkg_rs::VescMessage for #name {
            const ID: u16 = #id;
            const LEN: usize = #len;
            const SCHEMA: &'static str = #schema;
            const QML_JS: &'static str = #js;
            const FIELDS: &'static [::vescpkg_rs::MessageField] = &[#(#metadata),*];
            fn encode(&self, output: &mut [u8]) -> ::core::result::Result<(), ::vescpkg_rs::MessageError> {
                if output.len() != Self::LEN { return Err(::vescpkg_rs::MessageError::LengthMismatch); }
                #(#validations)*
                output.get_mut(0..2).ok_or(::vescpkg_rs::MessageError::LengthMismatch)?.copy_from_slice(&Self::ID.to_be_bytes());
                #(#encoders)*
                Ok(())
            }
            fn decode(input: &[u8]) -> ::core::result::Result<Self, ::vescpkg_rs::MessageError> {
                if input.len() != Self::LEN { return Err(::vescpkg_rs::MessageError::LengthMismatch); }
                if u16::from_be_bytes(input.get(0..2).ok_or(::vescpkg_rs::MessageError::LengthMismatch)?.try_into().map_err(|_| ::vescpkg_rs::MessageError::LengthMismatch)?) != Self::ID { return Err(::vescpkg_rs::MessageError::InvalidId); }
                let value = Self { #(#decoders)* };
                #(#decode_validations)*
                Ok(value)
            }
        }
    }
}

struct Variant {
    ident: Ident,
    tag: u8,
    fields: Vec<Scalar>,
}

fn variant_tag(variant: &syn::Variant) -> Result<u8> {
    let mut tag = None;
    for attr in &variant.attrs {
        if !attr.path().is_ident("vesc_message") {
            continue;
        }
        attr.parse_nested_meta(|meta| {
            if !meta.path.is_ident("tag") {
                return Err(meta.error("expected tag = <u8>"));
            }
            let parsed = meta.value()?.parse::<syn::LitInt>()?.base10_parse::<u8>()?;
            if tag.replace(parsed).is_some() {
                return Err(meta.error("duplicate enum variant tag"));
            }
            Ok(())
        })?;
    }
    tag.ok_or_else(|| {
        Error::new_spanned(
            &variant.ident,
            "each message enum variant requires #[vesc_message(tag = ...)]",
        )
    })
}

fn js_read(field: &Scalar, offset: usize) -> String {
    if field.bytes {
        return format!(
            "{}: bytes.slice({offset}, {})",
            field.ident,
            offset + field.width
        );
    }
    let getter = match field.wire.as_str() {
        "bool" | "u8" | "choice" => "getUint8",
        "i8" => "getInt8",
        "u16" => "getUint16",
        "i16" => "getInt16",
        "u32" => "getUint32",
        "i32" => "getInt32",
        "f32" => "getFloat32",
        _ => unreachable!(),
    };
    let property = field.ident.to_string();
    if field.wire == "bool" {
        format!(
            "{property}: (() => {{ const value = view.getUint8({offset}); if (value > 1) throw new TypeError('invalid {property}'); return value === 1; }})()"
        )
    } else {
        let endian = if field.width == 1 {
            String::new()
        } else {
            ", false".to_owned()
        };
        format!("{property}: view.{getter}({offset}{endian})")
    }
}

fn js_write(field: &Scalar, offset: usize, value: &str) -> String {
    if field.bytes {
        let property = field.ident.to_string();
        return format!(
            "if ({value}.{property} == null || typeof {value}.{property}.length !== 'number') throw new TypeError('invalid {property}'); if ({value}.{property}.length !== {}) throw new RangeError('invalid {property} length'); for (let index = 0; index < {}; index++) {{ const byte = {value}.{property}[index]; if (!Number.isInteger(byte) || byte < 0 || byte > 255) throw new RangeError('invalid {property} byte'); }} bytes.set({value}.{property}, {offset});",
            field.width, field.width
        );
    }
    let getter = match field.wire.as_str() {
        "u8" | "choice" => "setUint8",
        "i8" => "setInt8",
        "u16" => "setUint16",
        "i16" => "setInt16",
        "u32" => "setUint32",
        "i32" => "setInt32",
        "f32" => "setFloat32",
        _ => unreachable!(),
    };
    let property = field.ident.to_string();
    if field.wire == "bool" {
        format!(
            "if (typeof {value}.{property} !== 'boolean') throw new TypeError('invalid {property}'); view.setUint8({offset}, {value}.{property} ? 1 : 0);"
        )
    } else {
        let endian = if field.width == 1 {
            String::new()
        } else {
            ", false".to_owned()
        };
        format!("view.{getter}({offset}, {value}.{property}{endian});")
    }
}

#[allow(
    clippy::too_many_lines,
    reason = "keeps generated enum codec layout together"
)]
fn enum_expand(input: &DeriveInput, id: u16, data: &syn::DataEnum) -> Result<TokenStream> {
    let name = &input.ident;
    if !input.generics.params.is_empty() || data.variants.is_empty() {
        return Err(Error::new_spanned(
            name,
            "VescMessage enums must be nonempty and have no generics",
        ));
    }
    let mut variants = Vec::new();
    for variant in &data.variants {
        let fields = match &variant.fields {
            Fields::Unit => Vec::new(),
            Fields::Named(fields) => fields
                .named
                .iter()
                .map(scalar)
                .collect::<Result<Vec<_>>>()?,
            Fields::Unnamed(_) => {
                return Err(Error::new_spanned(
                    variant,
                    "message enum variants must be unit or have named fields",
                ));
            }
        };
        let tag = variant_tag(variant)?;
        if variants.iter().any(|known: &Variant| known.tag == tag) {
            return Err(Error::new_spanned(
                &variant.ident,
                "duplicate message enum tag",
            ));
        }
        variants.push(Variant {
            ident: variant.ident.clone(),
            tag,
            fields,
        });
    }
    let layouts = variants
        .iter()
        .map(|variant| layout(&variant.fields, 3))
        .collect::<Vec<_>>();
    let lengths = layouts
        .iter()
        .map(|fields| {
            fields
                .last()
                .map_or(3, |(field, offset)| offset + field.width)
        })
        .collect::<Vec<_>>();
    let Some(len) = lengths.first().copied() else {
        return Err(Error::new_spanned(name, "message enum must have a variant"));
    };
    if lengths.iter().any(|candidate| *candidate != len) {
        return Err(Error::new_spanned(
            name,
            "all VescMessage enum variants must have the same fixed wire length",
        ));
    }
    if len > 511 {
        return Err(Error::new_spanned(
            name,
            "VescMessage frame exceeds the 511-byte app-data payload limit",
        ));
    }

    let mut encode_arms = Vec::new();
    let mut decode_arms = Vec::new();
    let mut schema_variants = Vec::new();
    let mut js_decode_arms = Vec::new();
    let mut js_encode_arms = Vec::new();
    let mut metadata = Vec::new();
    for (variant, fields) in variants.iter().zip(&layouts) {
        let ident = &variant.ident;
        let tag = variant.tag;
        let variant_name = ident.to_string();
        let pattern = variant
            .fields
            .iter()
            .map(|field| &field.ident)
            .collect::<Vec<_>>();
        let names = variant
            .fields
            .iter()
            .map(|field| &field.ident)
            .collect::<Vec<_>>();
        let encode_checks = fields.iter().map(|(field, _)| {
            let field_ident = &field.ident;
            validation(field, &quote!(*#field_ident))
        });
        let encode_values = fields.iter().map(|(field, offset)| {
            let field_ident = &field.ident;
            encode_field(field, *offset, &quote!(*#field_ident))
        });
        let bindings = if variant.fields.is_empty() {
            quote!(Self::#ident)
        } else {
            quote!(Self::#ident { #(#pattern),* })
        };
        encode_arms.push(quote! {
            #bindings => {
                *output.get_mut(2).ok_or(::vescpkg_rs::MessageError::LengthMismatch)? = #tag;
                #(#encode_checks)*
                #(#encode_values)*
            }
        });
        let decoded_fields = fields.iter().map(|(field, offset)| {
            let field_ident = &field.ident;
            let decoded = decode_value(field, *offset);
            quote!(let #field_ident = #decoded;)
        });
        let decode_checks = fields.iter().map(|(field, _)| {
            let field_ident = &field.ident;
            validation(field, &quote!(#field_ident))
        });
        let construct = if variant.fields.is_empty() {
            quote!(Self::#ident)
        } else {
            quote!(Self::#ident { #(#names),* })
        };
        decode_arms.push(quote!(#tag => { #(#decoded_fields)* #(#decode_checks)* Ok(#construct) }));
        let field_schema = fields.iter().map(|(field, offset)| {
            let field_name = field.ident.to_string(); let wire = field.unit.as_ref().map_or(field.wire.as_str(), |unit| unit.3.as_str()); let width = field.width;
            let full_name = format!("{variant_name}.{field_name}");
            metadata.push(quote!(::vescpkg_rs::MessageField { name: #full_name, wire_type: #wire, offset: #offset, length: #width }));
            format!("{{\"name\":\"{field_name}\",\"type\":\"{wire}\",\"offset\":{offset},\"length\":{width}}}")
        }).collect::<Vec<_>>().join(",");
        schema_variants.push(format!(
            "{{\"name\":\"{variant_name}\",\"tag\":{tag},\"fields\":[{field_schema}]}}"
        ));
        let js_fields = fields
            .iter()
            .map(|(field, offset)| js_read(field, *offset))
            .collect::<Vec<_>>()
            .join(", ");
        let js_decode_checks = fields
            .iter()
            .filter_map(|(field, _)| {
                let field_name = field.ident.to_string();
                let min = field
                    .min
                    .as_ref()
                    .map(ToTokens::to_token_stream)
                    .map(|value| value.to_string());
                let max = field
                    .max
                    .as_ref()
                    .map(ToTokens::to_token_stream)
                    .map(|value| value.to_string());
                let mut checks = Vec::new();
                match (min, max) {
                    (Some(min), Some(max)) => checks.push(format!(
                        "value.{field_name} < ({min}) || value.{field_name} > ({max})"
                    )),
                    (Some(min), None) => checks.push(format!("value.{field_name} < ({min})")),
                    (None, Some(max)) => checks.push(format!("value.{field_name} > ({max})")),
                    (None, None) => {}
                }
                if field.wire == "f32" {
                    checks.push(format!("!Number.isFinite(value.{field_name})"));
                }
                (!checks.is_empty()).then(|| {
                    format!(
                        "if ({}) throw new RangeError('invalid {field_name}');",
                        checks.join(" || ")
                    )
                })
            })
            .collect::<Vec<_>>()
            .join(" ");
        js_decode_arms.push(format!(
            "case {tag}: {{ const value = {{ kind: '{variant_name}'{comma_fields} }}; {js_decode_checks} return value; }}",
            comma_fields = if js_fields.is_empty() {
                String::new()
            } else {
                format!(", {js_fields}")
            }
        ));
        let js_checks = fields
            .iter()
            .filter_map(|(field, _)| {
                let field_name = field.ident.to_string();
                let min = field
                    .min
                    .as_ref()
                    .map(ToTokens::to_token_stream)
                    .map(|value| value.to_string());
                let max = field
                    .max
                    .as_ref()
                    .map(ToTokens::to_token_stream)
                    .map(|value| value.to_string());
                let check = match (min, max) {
                    (Some(min), Some(max)) => {
                        format!("value.{field_name} < ({min}) || value.{field_name} > ({max})")
                    }
                    (Some(min), None) => format!("value.{field_name} < ({min})"),
                    (None, Some(max)) => format!("value.{field_name} > ({max})"),
                    (None, None) if field.wire == "f32" => {
                        format!("!Number.isFinite(value.{field_name})")
                    }
                    _ => return None,
                };
                Some(format!(
                    "if ({check}) throw new RangeError('invalid {field_name}');"
                ))
            })
            .collect::<Vec<_>>()
            .join(" ");
        let js_writes = fields
            .iter()
            .map(|(field, offset)| js_write(field, *offset, "value"))
            .collect::<Vec<_>>()
            .join(" ");
        js_encode_arms.push(format!(
            "case '{variant_name}': view.setUint8(2, {tag}); {js_checks} {js_writes} break;"
        ));
    }
    let schema = format!(
        "{{\"id\":{id},\"length\":{len},\"tag_offset\":2,\"variants\":[{}]}}",
        schema_variants.join(",")
    );
    let js_decode = js_decode_arms.join(" ");
    let js_encode = js_encode_arms.join(" ");
    let js = format!(
        "export const {name}Id = {id};\nexport function encode{name}(value) {{ const bytes = new Uint8Array({len}); const view = new DataView(bytes.buffer); view.setUint16(0, {id}, false); switch (value.kind) {{ {js_encode} default: throw new TypeError('unknown {name} variant'); }} return bytes; }}\nexport function decode{name}(bytes) {{ if (bytes.byteLength !== {len}) throw new RangeError('invalid {name} length'); const view = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength); if (view.getUint16(0, false) !== {id}) throw new TypeError('invalid {name} id'); switch (view.getUint8(2)) {{ {js_decode} default: throw new TypeError('invalid {name} tag'); }} }}"
    );
    let contract = crate::contract_record(
        ContractRecordKind::Message,
        &MessageContract {
            type_name: name.to_string(),
            id,
            byte_len: len,
            qml_js: js.clone(),
            fields: layouts
                .iter()
                .zip(&variants)
                .flat_map(|(fields, variant)| {
                    fields
                        .iter()
                        .map(move |(field, offset)| MessageFieldContract {
                            name: format!("{}.{}", variant.ident, field.ident),
                            wire_type: field
                                .unit
                                .as_ref()
                                .map_or(field.wire.clone(), |unit| unit.3.clone()),
                            offset: *offset,
                            length: field.width,
                        })
                })
                .collect(),
        },
    );
    Ok(quote! {
        #contract
        impl ::vescpkg_rs::VescMessage for #name {
            const ID: u16 = #id;
            const LEN: usize = #len;
            const SCHEMA: &'static str = #schema;
            const QML_JS: &'static str = #js;
            const FIELDS: &'static [::vescpkg_rs::MessageField] = &[#(#metadata),*];
            fn encode(&self, output: &mut [u8]) -> ::core::result::Result<(), ::vescpkg_rs::MessageError> {
                if output.len() != Self::LEN { return Err(::vescpkg_rs::MessageError::LengthMismatch); }
                output.get_mut(0..2).ok_or(::vescpkg_rs::MessageError::LengthMismatch)?.copy_from_slice(&Self::ID.to_be_bytes());
                match self { #(#encode_arms),* }
                Ok(())
            }
            fn decode(input: &[u8]) -> ::core::result::Result<Self, ::vescpkg_rs::MessageError> {
                if input.len() != Self::LEN { return Err(::vescpkg_rs::MessageError::LengthMismatch); }
                if u16::from_be_bytes(input.get(0..2).ok_or(::vescpkg_rs::MessageError::LengthMismatch)?.try_into().map_err(|_| ::vescpkg_rs::MessageError::LengthMismatch)?) != Self::ID { return Err(::vescpkg_rs::MessageError::InvalidId); }
                match *input.get(2).ok_or(::vescpkg_rs::MessageError::LengthMismatch)? { #(#decode_arms),*, _ => Err(::vescpkg_rs::MessageError::InvalidTag) }
            }
        }
    })
}

pub fn expand(input: &DeriveInput) -> Result<TokenStream> {
    let message_id = id(input)?;
    match &input.data {
        Data::Struct(data) => {
            if !input.generics.params.is_empty() {
                return Err(Error::new_spanned(
                    input,
                    "VescMessage structs cannot have generics",
                ));
            }
            let Fields::Named(fields) = &data.fields else {
                return Err(Error::new_spanned(
                    input,
                    "VescMessage structs require named fields",
                ));
            };
            let fields = fields
                .named
                .iter()
                .map(scalar)
                .collect::<Result<Vec<_>>>()?;
            let len = fields.iter().map(|field| field.width).sum::<usize>() + 2;
            if len > 511 {
                return Err(Error::new_spanned(
                    input,
                    "VescMessage frame exceeds the 511-byte app-data payload limit",
                ));
            }
            Ok(struct_expand(input, message_id, &fields))
        }
        Data::Enum(data) => enum_expand(input, message_id, data),
        Data::Union(_) => Err(Error::new_spanned(
            input,
            "VescMessage does not support unions",
        )),
    }
}
