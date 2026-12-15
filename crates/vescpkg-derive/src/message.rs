use proc_macro2::{Span, TokenStream};
use quote::quote;
use std::collections::HashSet;
use syn::spanned::Spanned;
use syn::{Attribute, Data, DeriveInput, Expr, Field, Fields, Ident, Path, Result, Token, Type};

use crate::common::{
    Endian, ParsedF32, WirePrim, default_crate_path, default_protocol_crate_path, literal_usize,
    offset_const_assert, parse_byte_array_expr, parse_byte_array_len, parse_f32_expr,
    parse_wire_prim_after_eq, scale_const_assert,
};

struct MessageContainerIr {
    prefix: Vec<Expr>,
    endian: Endian,
    allow_trailing: bool,
    crate_path: Path,
}

impl MessageContainerIr {
    fn parse(attrs: &[Attribute], default_crate: fn() -> Path) -> Result<Self> {
        let mut prefix: Option<Vec<Expr>> = None;
        let mut endian = Endian::Big;
        let mut allow_trailing = false;
        let mut crate_path: Option<Path> = None;
        let mut seen = HashSet::new();

        for attr in attrs {
            if !attr.path().is_ident("vesc_message") {
                continue;
            }
            attr.parse_nested_meta(|meta| {
                let key = meta.path.get_ident().map(ToString::to_string).unwrap_or_default();
                if !seen.insert(key.clone()) {
                    return Err(syn::Error::new(meta.path.span(), format!("duplicate `{key}` attribute")));
                }
                if meta.path.is_ident("prefix") {
                    if prefix.is_some() {
                        return Err(syn::Error::new(meta.path.span(), "`prefix` and `id` are mutually exclusive"));
                    }
                    let value = meta.value()?;
                    prefix = Some(parse_byte_array_expr(value)?);
                    Ok(())
                } else if meta.path.is_ident("id") {
                    if prefix.is_some() {
                        return Err(syn::Error::new(meta.path.span(), "`prefix` and `id` are mutually exclusive"));
                    }
                    let value = meta.value()?;
                    let expr: Expr = value.parse()?;
                    prefix = Some(vec![expr]);
                    Ok(())
                } else if meta.path.is_ident("endian") {
                    let value = meta.value()?;
                    let lit: syn::LitStr = value.parse()?;
                    endian = Endian::parse_lit(&lit)?;
                    Ok(())
                } else if meta.path.is_ident("allow_trailing") {
                    allow_trailing = true;
                    Ok(())
                } else if meta.path.is_ident("crate") {
                    let value = meta.value()?;
                    crate_path = Some(value.parse()?);
                    Ok(())
                } else {
                    Err(meta.error(
                        "unsupported `#[vesc_message(...)]` attribute; expected `prefix`, `id`, `endian`, `allow_trailing`, or `crate`",
                    ))
                }
            })?;
        }

        Ok(Self {
            prefix: prefix.unwrap_or_default(),
            endian,
            allow_trailing,
            crate_path: crate_path.unwrap_or_else(default_crate),
        })
    }
}

struct FieldAttrs {
    wire: Option<WirePrim>,
    scale: Option<ParsedF32>,
    offset: Option<ParsedF32>,
    float32_auto: bool,
    nested: bool,
    encode: Option<Expr>,
    decode: Option<Expr>,
    try_decode: Option<Expr>,
}

impl FieldAttrs {
    fn has_any_codec(&self) -> bool {
        self.wire.is_some()
            || self.scale.is_some()
            || self.offset.is_some()
            || self.float32_auto
            || self.nested
            || self.encode.is_some()
            || self.decode.is_some()
            || self.try_decode.is_some()
    }

    fn apply_meta(
        &mut self,
        meta: &syn::meta::ParseNestedMeta<'_>,
        seen: &mut HashSet<String>,
        offset_span: &mut Option<Span>,
    ) -> Result<()> {
        let key = meta
            .path
            .get_ident()
            .map(ToString::to_string)
            .unwrap_or_default();
        if !seen.insert(key.clone()) {
            return Err(syn::Error::new(
                meta.path.span(),
                format!("duplicate `{key}` attribute"),
            ));
        }
        if (self.float32_auto && !meta.path.is_ident("float32_auto"))
            || (self.nested && !meta.path.is_ident("nested"))
        {
            return Err(syn::Error::new(
                meta.path.span(),
                "`float32_auto` and `nested` cannot be combined with other field codecs",
            ));
        }
        if meta.path.is_ident("wire") {
            self.wire = Some(parse_wire_prim_after_eq(meta.input)?);
        } else if meta.path.is_ident("scale") {
            self.scale = Some(parse_f32_expr(meta.value()?, true)?);
        } else if meta.path.is_ident("offset") {
            self.offset = Some(parse_f32_expr(meta.value()?, false)?);
            *offset_span = Some(meta.path.span());
        } else if meta.path.is_ident("float32_auto") {
            if self.has_any_codec() {
                return Err(syn::Error::new(
                    meta.path.span(),
                    "`float32_auto` cannot be combined with other field codecs",
                ));
            }
            self.float32_auto = true;
        } else if meta.path.is_ident("nested") {
            if self.has_any_codec() {
                return Err(syn::Error::new(
                    meta.path.span(),
                    "`nested` cannot be combined with other field codecs",
                ));
            }
            self.nested = true;
        } else if meta.path.is_ident("encode") {
            self.encode = Some(meta.value()?.parse()?);
        } else if meta.path.is_ident("decode") {
            if self.try_decode.is_some() {
                return Err(meta.error("cannot specify both `decode` and `try_decode`"));
            }
            self.decode = Some(meta.value()?.parse()?);
        } else if meta.path.is_ident("try_decode") {
            if self.decode.is_some() {
                return Err(meta.error("cannot specify both `decode` and `try_decode`"));
            }
            self.try_decode = Some(meta.value()?.parse()?);
        } else {
            return Err(meta.error(
                "unsupported field `#[vesc_message(...)]` attribute; expected `wire`, `scale`, `offset`, `encode`, `decode`, or `try_decode`",
            ));
        }
        Ok(())
    }

    fn parse(attrs: &[Attribute]) -> Result<Self> {
        let mut parsed = Self {
            wire: None,
            scale: None,
            offset: None,
            float32_auto: false,
            nested: false,
            encode: None,
            decode: None,
            try_decode: None,
        };
        let mut seen = HashSet::new();
        let mut offset_span = None;

        for attr in attrs {
            if !attr.path().is_ident("vesc_message") {
                continue;
            }
            attr.parse_nested_meta(|meta| parsed.apply_meta(&meta, &mut seen, &mut offset_span))?;
        }

        if parsed.offset.is_some() && parsed.scale.is_none() {
            return Err(syn::Error::new(
                offset_span.unwrap_or_else(Span::call_site),
                "`offset` on `#[vesc_message(...)]` requires `scale`",
            ));
        }
        Ok(parsed)
    }
}

enum MessageFieldIr<'a> {
    DirectPrim(WirePrim),
    ByteArray(&'a Expr),
    Nested,
    WireConvert {
        wire: WirePrim,
        encode: Option<Expr>,
        decode: Option<Expr>,
        try_decode: Option<Expr>,
    },
    ScaledFloat {
        wire: WirePrim,
        scale: ParsedF32,
        offset: Option<ParsedF32>,
        is_plain_f32: bool,
        encode: Option<Expr>,
        decode: Option<Expr>,
        try_decode: Option<Expr>,
    },
    Float32Auto,
}

struct CompiledField<'a> {
    ident: &'a Ident,
    ty: &'a Type,
    plan: MessageFieldIr<'a>,
}

#[allow(
    clippy::too_many_lines,
    reason = "enum variant planning shares the field codec pipeline"
)]
fn expand_enum(
    input: &DeriveInput,
    data: &syn::DataEnum,
    container: &MessageContainerIr,
) -> Result<TokenStream> {
    if data.variants.is_empty() {
        return Err(syn::Error::new(
            input.span(),
            "`VescMessage` enums require at least one variant",
        ));
    }
    let enum_name = &input.ident;
    let crate_path = &container.crate_path;
    let mut helpers = Vec::new();
    let mut wire_arms = Vec::new();
    let mut encode_arms = Vec::new();
    let mut decode_arms = Vec::new();
    let mut lengths = Vec::new();
    let container_prefix = container.prefix.clone();
    let prefix_len = container_prefix.len();
    let prefix_write = if container_prefix.is_empty() {
        quote!()
    } else {
        quote! {
            let (__vesc_prefix, __vesc_rest) = __vesc_rest.split_first_chunk_mut::<#prefix_len>()?;
            *__vesc_prefix = [#(#container_prefix),*];
        }
    };
    let prefix_check = if container_prefix.is_empty() {
        quote!(let __vesc_rest = __vesc_bytes;)
    } else {
        quote! {
            let (__vesc_head, __vesc_rest) = __vesc_bytes.split_first_chunk::<#prefix_len>()?;
            if *__vesc_head != [#(#container_prefix),*] { return ::core::option::Option::None; }
        }
    };
    for (index, variant) in data.variants.iter().enumerate() {
        let mut tag: Option<Vec<Expr>> = None;
        let mut seen = HashSet::new();
        for attr in &variant.attrs {
            if !attr.path().is_ident("vesc_message") {
                continue;
            }
            attr.parse_nested_meta(|meta| {
                let key = meta
                    .path
                    .get_ident()
                    .map(ToString::to_string)
                    .unwrap_or_default();
                if !seen.insert(key.clone()) {
                    return Err(syn::Error::new(
                        meta.path.span(),
                        format!("duplicate `{key}` attribute"),
                    ));
                }
                if meta.path.is_ident("prefix") {
                    if tag.is_some() {
                        return Err(syn::Error::new(
                            meta.path.span(),
                            "variant `id` and `prefix` are mutually exclusive",
                        ));
                    }
                    tag = Some(parse_byte_array_expr(meta.value()?)?);
                    if tag.as_ref().is_some_and(Vec::is_empty) {
                        return Err(meta.error("variant `prefix` must contain at least one byte"));
                    }
                    Ok(())
                } else if meta.path.is_ident("id") {
                    if tag.is_some() {
                        return Err(syn::Error::new(
                            meta.path.span(),
                            "variant `id` and `prefix` are mutually exclusive",
                        ));
                    }
                    tag = Some(vec![meta.value()?.parse()?]);
                    Ok(())
                } else {
                    Err(meta.error("variant expects `id` or `prefix`"))
                }
            })?;
        }
        let tag = tag.ok_or_else(|| {
            syn::Error::new(
                variant.span(),
                "each enum variant requires `#[vesc_message(id = ...)]` or `prefix = [...]`",
            )
        })?;
        let variant_name = &variant.ident;
        let helper_name = Ident::new(
            &format!("__VescMessage{enum_name}{variant_name}{index}"),
            Span::mixed_site(),
        );
        let (helper_data, encode_pattern, decode_construct, field_len) = match &variant.fields {
            Fields::Unit => (
                quote!(struct #helper_name;),
                quote!(Self::#variant_name),
                quote!(Self::#variant_name),
                quote!(0_usize),
            ),
            Fields::Named(fields) => {
                let fields_quote = &variant.fields;
                let endian_lit = match container.endian {
                    Endian::Big => "be",
                    Endian::Little => "le",
                };
                helpers.push(quote!(#[derive(#crate_path::VescMessage)] #[vesc_message(crate = #crate_path, endian = #endian_lit)] struct #helper_name #fields_quote));
                let names: Vec<_> = fields
                    .named
                    .iter()
                    .filter_map(|field| field.ident.as_ref())
                    .collect();
                let binds: Vec<_> = names
                    .iter()
                    .map(|name| Ident::new(&format!("__vesc_{name}"), Span::mixed_site()))
                    .collect();
                let decode_fields = names.iter().map(|name| quote!(#name: __vesc_payload.#name));
                (
                    quote!(),
                    quote!(Self::#variant_name { #(#names: #binds),* }),
                    quote!(Self::#variant_name { #(#decode_fields),* }),
                    quote!(#helper_name::WIRE_LEN),
                )
            }
            Fields::Unnamed(fields) if fields.unnamed.len() == 1 => {
                let field = fields
                    .unnamed
                    .first()
                    .ok_or_else(|| syn::Error::new(variant.span(), "expected one tuple field"))?;
                let ty = &field.ty;
                if WirePrim::from_type(ty).is_none()
                    && matches!(ty, Type::Path(path) if path.qself.is_none())
                    && FieldAttrs::parse(&field.attrs).is_ok_and(|attrs| {
                        attrs.nested
                            || (attrs.wire.is_none()
                                && attrs.scale.is_none()
                                && !attrs.float32_auto
                                && attrs.encode.is_none()
                                && attrs.decode.is_none()
                                && attrs.try_decode.is_none())
                    })
                {
                    (
                        quote!(),
                        quote!(Self::#variant_name(__vesc_value)),
                        quote!(Self::#variant_name(<#ty>::decode(__vesc_payload)?)),
                        quote!(<#ty>::WIRE_LEN),
                    )
                } else {
                    let endian_lit = match container.endian {
                        Endian::Big => "be",
                        Endian::Little => "le",
                    };
                    let field_attrs = &field.attrs;
                    helpers.push(quote!(#[derive(#crate_path::VescMessage)] #[vesc_message(crate = #crate_path, endian = #endian_lit)] struct #helper_name { #[doc = "Payload value."] #(#field_attrs)* value: #ty }));
                    (
                        quote!(),
                        quote!(Self::#variant_name(__vesc_value)),
                        quote!(Self::#variant_name(__vesc_payload.value)),
                        quote!(#helper_name::WIRE_LEN),
                    )
                }
            }
            Fields::Unnamed(_) => {
                return Err(syn::Error::new(
                    variant.span(),
                    "`VescMessage` does not support tuple variants with multiple fields",
                ));
            }
        };
        let tag_size = tag.len();
        let variant_len = quote!(usize::saturating_add(usize::saturating_add(#prefix_len, #tag_size), #field_len));
        lengths.push(variant_len.clone());
        let (bindings, construct) = match &variant.fields {
            Fields::Named(fields) => {
                let names: Vec<_> = fields
                    .named
                    .iter()
                    .filter_map(|field| field.ident.as_ref())
                    .collect();
                let binds: Vec<_> = names
                    .iter()
                    .map(|name| Ident::new(&format!("__vesc_{name}"), Span::mixed_site()))
                    .collect();
                (
                    quote!(#(#names: #binds),*),
                    quote!(#(#names: __vesc_payload.#names),*),
                )
            }
            Fields::Unnamed(_) => (quote!(__vesc_value), quote!(__vesc_payload.value)),
            Fields::Unit => (quote!(), quote!()),
        };
        let pattern = match &variant.fields {
            Fields::Unit => quote!(Self::#variant_name),
            Fields::Named(_) => quote!(Self::#variant_name { #bindings }),
            Fields::Unnamed(_) => quote!(Self::#variant_name(__vesc_value)),
        };
        let tag_bytes = tag;
        let helper_encode = match &variant.fields {
            Fields::Unit => quote!(),
            Fields::Named(fields) => {
                let names: Vec<_> = fields
                    .named
                    .iter()
                    .filter_map(|field| field.ident.as_ref())
                    .collect();
                let binds: Vec<_> = names
                    .iter()
                    .map(|name| Ident::new(&format!("__vesc_{name}"), Span::mixed_site()))
                    .collect();
                let construct_fields = names
                    .iter()
                    .zip(binds.iter())
                    .map(|(name, bind)| quote!(#name: *#bind));
                quote! { let __vesc_payload = #helper_name { #(#construct_fields),* }; let _ = __vesc_payload.encode(__vesc_rest)?; }
            }
            Fields::Unnamed(fields)
                if fields.unnamed.len() == 1
                    && fields.unnamed.first().is_some_and(|field| {
                        WirePrim::from_type(&field.ty).is_none()
                            && matches!(&field.ty, Type::Path(path) if path.qself.is_none())
                    }) =>
            {
                quote! { let _ = __vesc_value.encode(__vesc_rest)?; }
            }
            Fields::Unnamed(_) => {
                quote! { let __vesc_payload = #helper_name { value: *__vesc_value }; let _ = __vesc_payload.encode(__vesc_rest)?; }
            }
        };
        wire_arms.push(quote!(#pattern => #variant_len));
        encode_arms.push(quote! { #pattern => { let mut __vesc_rest = __vesc_out.get_mut(..__vesc_len)?; #prefix_write let (__vesc_tag, __vesc_rest) = __vesc_rest.split_first_chunk_mut::<#tag_size>()?; *__vesc_tag = [#(#tag_bytes),*]; #helper_encode ::core::option::Option::Some(__vesc_len) } });
        let nested_decode = match &variant.fields {
            Fields::Named(_) => {
                quote! {{ let __vesc_payload = #helper_name::decode(__vesc_payload_bytes)?; ::core::option::Option::Some(Self::#variant_name { #construct }) }}
            }
            Fields::Unit => quote!(::core::option::Option::Some(Self::#variant_name)),
            Fields::Unnamed(fields)
                if fields.unnamed.len() == 1
                    && fields.unnamed.first().is_some_and(|field| {
                        WirePrim::from_type(&field.ty).is_none()
                            && matches!(&field.ty, Type::Path(path) if path.qself.is_none())
                    }) =>
            {
                let field = fields
                    .unnamed
                    .first()
                    .ok_or_else(|| syn::Error::new(variant.span(), "expected one tuple field"))?;
                let ty = &field.ty;
                quote!(::core::option::Option::Some(Self::#variant_name(<#ty>::decode(__vesc_payload_bytes)?)))
            }
            Fields::Unnamed(_) => {
                quote! {{ let __vesc_payload = #helper_name::decode(__vesc_payload_bytes)?; ::core::option::Option::Some(Self::#variant_name(__vesc_payload.value)) }}
            }
        };
        let allow_trailing = container.allow_trailing;
        decode_arms.push(quote! { if __vesc_rest.get(..#tag_size) == Some(&[#(#tag_bytes),*][..]) { let __vesc_variant_rest = __vesc_rest.get(#tag_size..)?; let __vesc_len = #field_len; if __vesc_variant_rest.len() >= __vesc_len && (#allow_trailing || __vesc_variant_rest.len() == __vesc_len) { let __vesc_payload_bytes = __vesc_variant_rest.get(..__vesc_len)?; return #nested_decode; } } });
        let _ = (helper_data, encode_pattern, decode_construct);
    }
    let max_len = lengths
        .into_iter()
        .reduce(|left, right| quote!(if #left > #right { #left } else { #right }))
        .unwrap_or_else(|| quote!(0_usize));
    let (validate_const, _) = (quote!(), quote!());
    let _ = validate_const;
    Ok(quote! { #(#helpers)* impl #enum_name {
        /// Maximum encoded wire length across all variants.
        pub const MAX_WIRE_LEN: usize = #max_len;
        /// Exact encoded length for the active variant.
        pub const fn wire_len(&self) -> usize { match self { #(#wire_arms),* } }
        /// Encode this variant into the output buffer.
        #[must_use] pub fn encode(&self, __vesc_out: &mut [u8]) -> ::core::option::Option<usize> { let __vesc_len = self.wire_len(); if __vesc_out.len() < __vesc_len { return ::core::option::Option::None; } match self { #(#encode_arms),* } }
        /// Decode a tagged variant from bytes.
        #[must_use] pub fn decode(__vesc_bytes: &[u8]) -> ::core::option::Option<Self> { #prefix_check let __vesc_rest = __vesc_rest; #(#decode_arms)* ::core::option::Option::None }
    } })
}

fn plan_field(field: &Field) -> Result<MessageFieldIr<'_>> {
    let attrs = FieldAttrs::parse(&field.attrs)?;
    let ty = &field.ty;

    if attrs.float32_auto {
        if WirePrim::from_type(ty) != Some(WirePrim::F32) {
            return Err(syn::Error::new(
                field.span(),
                "`float32_auto` requires an `f32` field",
            ));
        }
        return Ok(MessageFieldIr::Float32Auto);
    }

    if attrs.nested {
        return Ok(MessageFieldIr::Nested);
    }

    if let Some(scale) = attrs.scale {
        let wire = attrs.wire.unwrap_or(WirePrim::I16);
        if !wire.is_scaled_int() {
            return Err(syn::Error::new(
                field.span(),
                "`scale` requires an integer `wire` type (`u8`, `i8`, `u16`, `i16`, `u32`, or `i32`)",
            ));
        }
        let is_plain_f32 = WirePrim::from_type(ty) == Some(WirePrim::F32);
        return Ok(MessageFieldIr::ScaledFloat {
            wire,
            scale,
            offset: attrs.offset,
            is_plain_f32,
            encode: attrs.encode,
            decode: attrs.decode,
            try_decode: attrs.try_decode,
        });
    }

    if let Some(wire) = attrs.wire {
        return Ok(MessageFieldIr::WireConvert {
            wire,
            encode: attrs.encode,
            decode: attrs.decode,
            try_decode: attrs.try_decode,
        });
    }

    if attrs.encode.is_some() || attrs.decode.is_some() || attrs.try_decode.is_some() {
        return Err(syn::Error::new(
            field.span(),
            "`encode`, `decode`, and `try_decode` require `wire = <prim>` or `scale = <f32>`",
        ));
    }

    if let Some(prim) = WirePrim::from_type(ty) {
        return Ok(MessageFieldIr::DirectPrim(prim));
    }

    if let Some(len_expr) = parse_byte_array_len(ty) {
        return Ok(MessageFieldIr::ByteArray(len_expr));
    }

    Err(syn::Error::new(
        ty.span(),
        "unsupported `VescMessage` field type; use a primitive (`bool`, `u8`, `i8`, `u16`, `i16`, `u32`, `i32`, `f32`, `[u8; N]`) or specify `#[vesc_message(wire = ...)]` / `#[vesc_message(scale = ...)]` / `#[vesc_message(nested)]`",
    ))
}

pub(crate) fn expand(input: &DeriveInput) -> Result<TokenStream> {
    expand_with_default_crate(input, default_crate_path)
}

pub(crate) fn expand_protocol(input: &DeriveInput) -> Result<TokenStream> {
    expand_with_default_crate(input, default_protocol_crate_path)
}

#[allow(clippy::too_many_lines)]
fn expand_with_default_crate(
    input: &DeriveInput,
    default_crate: fn() -> Path,
) -> Result<TokenStream> {
    if !input.generics.params.is_empty() {
        return Err(syn::Error::new(
            input.generics.span(),
            "`VescMessage` does not support generic types",
        ));
    }

    let container = MessageContainerIr::parse(&input.attrs, default_crate)?;
    if let Data::Enum(data) = &input.data {
        return expand_enum(input, data, &container);
    }
    let struct_name = &input.ident;
    let (_, _, where_clause) = input.generics.split_for_impl();

    let (compiled_fields, is_unit) = match &input.data {
        Data::Struct(data) => match &data.fields {
            Fields::Named(named) => {
                let mut fields = Vec::with_capacity(named.named.len());
                for field in &named.named {
                    let Some(ident) = field.ident.as_ref() else {
                        unreachable!("named fields always have an ident");
                    };
                    let plan = plan_field(field)?;
                    fields.push(CompiledField {
                        ident,
                        ty: &field.ty,
                        plan,
                    });
                }
                (fields, false)
            }
            Fields::Unit => (Vec::new(), true),
            Fields::Unnamed(_) => {
                return Err(syn::Error::new(
                    input.span(),
                    "`VescMessage` supports named structs and unit structs, not tuple structs",
                ));
            }
        },
        _ => {
            return Err(syn::Error::new(
                input.span(),
                "`VescMessage` can only be derived for structs",
            ));
        }
    };

    let mut literal_len: usize = container.prefix.len();
    let mut dynamic_lens: Vec<TokenStream> = Vec::new();
    for field in &compiled_fields {
        match &field.plan {
            MessageFieldIr::DirectPrim(prim)
            | MessageFieldIr::WireConvert { wire: prim, .. }
            | MessageFieldIr::ScaledFloat { wire: prim, .. } => {
                literal_len = literal_len.checked_add(prim.byte_len()).ok_or_else(|| {
                    syn::Error::new(input.span(), "message WIRE_LEN overflowed usize")
                })?;
            }
            MessageFieldIr::Float32Auto => {
                literal_len = literal_len.checked_add(4).ok_or_else(|| {
                    syn::Error::new(input.span(), "message WIRE_LEN overflowed usize")
                })?;
            }
            MessageFieldIr::ByteArray(len_expr) => {
                if let Some(n) = literal_usize(len_expr) {
                    literal_len = literal_len.checked_add(n).ok_or_else(|| {
                        syn::Error::new(len_expr.span(), "message WIRE_LEN overflowed usize")
                    })?;
                } else {
                    dynamic_lens.push(quote!(#len_expr));
                }
            }
            MessageFieldIr::Nested => {
                let field_ty = field.ty;
                dynamic_lens.push(quote!(<#field_ty>::WIRE_LEN));
            }
        }
    }

    let wire_len_expr = if dynamic_lens.is_empty() {
        quote!(#literal_len)
    } else {
        let mut expr = quote!(#literal_len);
        for dyn_len in dynamic_lens {
            expr = quote!(usize::saturating_add(#expr, #dyn_len));
        }
        expr
    };

    let rest_ident = Ident::new("__vesc_rest", Span::mixed_site());
    let slot_ident = Ident::new("__vesc_slot", Span::mixed_site());
    let head_ident = Ident::new("__vesc_head", Span::mixed_site());
    let crate_path = &container.crate_path;
    let endian = container.endian;

    let mut encode_stmts = Vec::new();
    let mut decode_stmts = Vec::new();
    let mut field_inits = Vec::new();
    let mut const_asserts = Vec::new();

    if !container.prefix.is_empty() {
        let prefix_len = container.prefix.len();
        let prefix_elems = &container.prefix;
        encode_stmts.push(quote! {
            let (#slot_ident, #rest_ident) = #rest_ident.split_first_chunk_mut::<#prefix_len>()?;
            *#slot_ident = [#(#prefix_elems),*];
        });
        decode_stmts.push(quote! {
            let (#head_ident, #rest_ident) = #rest_ident.split_first_chunk::<#prefix_len>()?;
            if *#head_ident != [#(#prefix_elems),*] {
                return ::core::option::Option::None;
            }
        });
    }

    for (idx, field) in compiled_fields.iter().enumerate() {
        let field_ident = field.ident;
        let field_ty = field.ty;
        let local_ident = Ident::new(&format!("__vesc_field_{idx}"), Span::mixed_site());

        match &field.plan {
            MessageFieldIr::DirectPrim(prim) => {
                let width = prim.byte_len();
                let to_bytes = prim.to_bytes_expr(&quote!(self.#field_ident), endian);
                let from_bytes = prim.decode_bytes_expr(&head_ident, endian);
                encode_stmts.push(quote! {
                    let (#slot_ident, #rest_ident) = #rest_ident.split_first_chunk_mut::<#width>()?;
                    *#slot_ident = #to_bytes;
                });
                decode_stmts.push(quote! {
                    let (#head_ident, #rest_ident) = #rest_ident.split_first_chunk::<#width>()?;
                    let #local_ident: #field_ty = #from_bytes;
                });
            }
            MessageFieldIr::Float32Auto => {
                let byte_method = endian.to_bytes_method();
                let decode_bytes = match endian {
                    Endian::Big => quote!(*#head_ident),
                    Endian::Little => quote!(u32::from_le_bytes(*#head_ident).to_be_bytes()),
                };
                encode_stmts.push(quote! {
                    let (#slot_ident, #rest_ident) = #rest_ident.split_first_chunk_mut::<4>()?;
                    *#slot_ident = #crate_path::__wire_support::float32_auto_bits(self.#field_ident).#byte_method();
                });
                decode_stmts.push(quote! {
                    let (#head_ident, #rest_ident) = #rest_ident.split_first_chunk::<4>()?;
                    let #local_ident: #field_ty = #crate_path::__wire_support::decode_float32_auto(#decode_bytes);
                });
            }
            MessageFieldIr::ByteArray(len_expr) => {
                encode_stmts.push(quote! {
                    let (#slot_ident, #rest_ident) = #rest_ident.split_first_chunk_mut::<{ #len_expr }>()?;
                    *#slot_ident = self.#field_ident;
                });
                decode_stmts.push(quote! {
                    let (#head_ident, #rest_ident) = #rest_ident.split_first_chunk::<{ #len_expr }>()?;
                    let #local_ident: #field_ty = *#head_ident;
                });
            }
            MessageFieldIr::Nested => {
                encode_stmts.push(quote! {
                    let (#slot_ident, #rest_ident) = #rest_ident.split_at_mut_checked(<#field_ty>::WIRE_LEN)?;
                    let __vesc_nested_len = self.#field_ident.encode(#slot_ident)?;
                    if __vesc_nested_len != <#field_ty>::WIRE_LEN {
                        return ::core::option::Option::None;
                    }
                });
                decode_stmts.push(quote! {
                    let (#head_ident, #rest_ident) = #rest_ident.split_at_checked(<#field_ty>::WIRE_LEN)?;
                    let #local_ident: #field_ty = <#field_ty>::decode(#head_ident)?;
                });
            }
            MessageFieldIr::WireConvert {
                wire,
                encode,
                decode,
                try_decode,
            } => {
                let width = wire.byte_len();
                let wire_ty = wire.rust_type();
                let encoded_val = if let Some(enc_fn) = encode {
                    quote!((#enc_fn)(self.#field_ident))
                } else {
                    quote!(<#wire_ty as ::core::convert::From<_>>::from(self.#field_ident))
                };
                let to_bytes = wire.to_bytes_expr(&encoded_val, endian);
                let raw_val = wire.decode_bytes_expr(&head_ident, endian);
                let decoded_val = if let Some(dec_fn) = decode {
                    quote!((#dec_fn)(__vesc_raw))
                } else if let Some(try_dec_fn) = try_decode {
                    quote!(#crate_path::__wire_support::into_option((#try_dec_fn)(__vesc_raw))?)
                } else {
                    quote!(<#field_ty as ::core::convert::TryFrom<#wire_ty>>::try_from(__vesc_raw).ok()?)
                };

                encode_stmts.push(quote! {
                    let (#slot_ident, #rest_ident) = #rest_ident.split_first_chunk_mut::<#width>()?;
                    *#slot_ident = #to_bytes;
                });
                decode_stmts.push(quote! {
                    let (#head_ident, #rest_ident) = #rest_ident.split_first_chunk::<#width>()?;
                    let __vesc_raw: #wire_ty = #raw_val;
                    let #local_ident: #field_ty = #decoded_val;
                });
            }
            MessageFieldIr::ScaledFloat {
                wire,
                scale,
                offset,
                is_plain_f32,
                encode,
                decode,
                try_decode,
            } => {
                if let Some(assert_ts) = scale_const_assert(scale) {
                    const_asserts.push(assert_ts);
                }
                if let Some(assert_ts) = offset.as_ref().and_then(offset_const_assert) {
                    const_asserts.push(assert_ts);
                }
                let scale_tokens = &scale.tokens;
                let width = wire.byte_len();
                let wire_ty = wire.rust_type();
                let float_in = if let Some(enc_fn) = encode {
                    quote!((#enc_fn)(self.#field_ident))
                } else if *is_plain_f32 {
                    quote!(self.#field_ident)
                } else {
                    quote!(<#field_ty as #crate_path::CustomConfigScaledValue>::encode_scaled(self.#field_ident))
                };
                let scaled_f32 = if let Some(off) = offset {
                    let off_tokens = &off.tokens;
                    quote!((#float_in) * (#scale_tokens) + (#off_tokens))
                } else {
                    quote!((#float_in) * (#scale_tokens))
                };
                let wire_int = wire.f32_to_scaled_int(crate_path, &scaled_f32);
                let to_bytes = wire.to_bytes_expr(&wire_int, endian);

                let raw_int = wire.decode_bytes_expr(&head_ident, endian);
                let raw_f32 = wire.scaled_int_to_f32(crate_path, &quote!(__vesc_raw));
                let unscaled_f32 = if let Some(off) = offset {
                    let off_tokens = &off.tokens;
                    quote!(((#raw_f32) - (#off_tokens)) / (#scale_tokens))
                } else {
                    quote!((#raw_f32) / (#scale_tokens))
                };
                let decoded_val = if let Some(dec_fn) = decode {
                    quote!((#dec_fn)(__vesc_f32))
                } else if let Some(try_dec_fn) = try_decode {
                    quote!(#crate_path::__wire_support::into_option((#try_dec_fn)(__vesc_f32))?)
                } else if *is_plain_f32 {
                    quote!(__vesc_f32)
                } else {
                    quote!(<#field_ty as #crate_path::CustomConfigScaledValue>::decode_scaled(__vesc_f32)?)
                };

                encode_stmts.push(quote! {
                    let (#slot_ident, #rest_ident) = #rest_ident.split_first_chunk_mut::<#width>()?;
                    *#slot_ident = #to_bytes;
                });
                decode_stmts.push(quote! {
                    let (#head_ident, #rest_ident) = #rest_ident.split_first_chunk::<#width>()?;
                    let __vesc_raw: #wire_ty = #raw_int;
                    let __vesc_f32: f32 = #unscaled_f32;
                    let #local_ident: #field_ty = #decoded_val;
                });
            }
        }

        field_inits.push(quote!(#field_ident: #local_ident));
    }

    let construct_self = if is_unit {
        quote!(Self)
    } else {
        quote!(Self { #(#field_inits),* })
    };

    let decode_len_check = if container.allow_trailing {
        quote! {
            let #rest_ident = __vesc_bytes.get(..Self::WIRE_LEN)?;
        }
    } else {
        quote! {
            if __vesc_bytes.len() != Self::WIRE_LEN {
                return ::core::option::Option::None;
            }
            let #rest_ident = __vesc_bytes;
        }
    };

    let allow_dead_code_attr = {
        let span = Span::mixed_site();
        let attr_ident = Ident::new("allow", span);
        let dead_ident = Ident::new("dead_code", span);
        let reason_ident = Ident::new("reason", span);
        let _eq = Token![=](span);
        quote!(#[#attr_ident(#dead_ident, #reason_ident = "derived wire codec methods may only be partially used")])
    };

    let (validate_const, validate_eval) = if const_asserts.is_empty() {
        (quote!(), quote!())
    } else {
        let validate_ident = Ident::new("__VESCPKG_VALIDATE", Span::mixed_site());
        (
            quote! {
                const #validate_ident: () = {
                    #(#const_asserts)*
                };
            },
            quote! {
                const _: () = #struct_name::#validate_ident;
            },
        )
    };

    Ok(quote! {
        #validate_eval

        impl #struct_name #where_clause {
            #validate_const

            /// Fixed encoded wire length in bytes.
            #allow_dead_code_attr
            pub const WIRE_LEN: usize = #wire_len_expr;

            /// Encode this message into `out`, returning the number of bytes written.
            ///
            /// Returns `None` if `out.len() < Self::WIRE_LEN`.
            #allow_dead_code_attr
            #[must_use]
            pub fn encode(&self, out: &mut [u8]) -> ::core::option::Option<usize> {
                let #rest_ident = out.get_mut(..Self::WIRE_LEN)?;
                #(#encode_stmts)*
                let _ = #rest_ident;
                ::core::option::Option::Some(Self::WIRE_LEN)
            }

            /// Encode this message into a fixed-size wire byte array.
            #allow_dead_code_attr
            #[must_use]
            pub fn to_wire_bytes(&self) -> [u8; Self::WIRE_LEN] {
                let mut __vesc_out = [0_u8; Self::WIRE_LEN];
                let _ = self.encode(&mut __vesc_out);
                __vesc_out
            }

            /// Decode this message from wire bytes.
            #allow_dead_code_attr
            #[must_use]
            pub fn decode(__vesc_bytes: &[u8]) -> ::core::option::Option<Self> {
                #decode_len_check
                #(#decode_stmts)*
                let _ = #rest_ident;
                ::core::option::Option::Some(#construct_self)
            }
        }
    })
}

#[cfg(test)]
mod tests {
    use syn::DeriveInput;

    use super::{expand, expand_protocol};

    #[test]
    fn rejects_generic_structs() {
        for src in [
            "struct GenericType<T> { x: u8, _p: T }",
            "struct GenericLifetime<'a> { x: &'a u8 }",
            "struct GenericConst<const N: usize> { buf: [u8; N] }",
        ] {
            let input: DeriveInput = syn::parse_str(src).expect("parse input");
            let err = expand(&input).expect_err("generic struct must fail");
            assert!(err.to_string().contains("generic"));
        }
    }

    #[test]
    fn emits_const_assert_for_non_literal_scale_expr() {
        let input: DeriveInput = syn::parse_str(
            "struct ConstScale { #[vesc_message(scale = ZERO, wire = i16)] val: f32 }",
        )
        .expect("parse input");
        let expanded = expand(&input).expect("expand").to_string();
        assert!(expanded.contains("is_finite"));
        assert!(expanded.contains("scale must be finite and positive"));
    }

    #[test]
    fn rejects_duplicate_container_and_field_attributes() {
        for src in [
            "#[vesc_message(prefix = [1], prefix = [2])] struct DuplicateContainer { value: u8 }",
            "struct DuplicateField { #[vesc_message(scale = 1.0, scale = 2.0)] value: f32 }",
            "#[vesc_message(id = 1, prefix = [2])] struct ConflictingPrefix { value: u8 }",
        ] {
            let input: DeriveInput = syn::parse_str(src).expect("parse input");
            let err = expand(&input).expect_err("duplicate or conflicting attributes must fail");
            assert!(
                err.to_string().contains("duplicate")
                    || err.to_string().contains("mutually exclusive"),
                "{err}"
            );
        }
    }

    #[test]
    fn valid_message_attributes_parse_into_codegen_ir() {
        let input: DeriveInput = syn::parse_str(
            "#[vesc_message(prefix = [1, 2], endian = \"le\")] struct Example { #[vesc_message(scale = 10.0, offset = 2.0, wire = i16)] value: f32 }",
        )
        .expect("parse input");
        let expanded = expand(&input)
            .expect("valid message attributes must expand")
            .to_string();
        assert!(expanded.contains("WIRE_LEN"));
        assert!(expanded.contains("split_first_chunk_mut"));
        assert!(expanded.contains("value"));
    }

    #[test]
    fn protocol_entrypoint_defaults_to_vesc_protocol_and_respects_crate_override() {
        let input: DeriveInput =
            syn::parse_str("struct AutoFloat { #[vesc_message(float32_auto)] value: f32 }")
                .expect("parse input");
        let default_protocol = expand_protocol(&input)
            .expect("expand protocol")
            .to_string();
        assert!(default_protocol.contains(":: vesc_protocol :: __wire_support"));
        assert!(!default_protocol.contains("vescpkg_rs"));

        let default_vescpkg = expand(&input).expect("expand vescpkg").to_string();
        assert!(default_vescpkg.contains(":: vescpkg_rs :: __wire_support"));

        let override_on_protocol: DeriveInput = syn::parse_str(
            "#[vesc_message(crate = custom_proto)] struct AutoFloat { #[vesc_message(float32_auto)] value: f32 }",
        )
        .expect("parse input");
        let expanded_override = expand_protocol(&override_on_protocol)
            .expect("expand override")
            .to_string();
        assert!(expanded_override.contains("custom_proto :: __wire_support"));
        assert!(!expanded_override.contains(":: vesc_protocol"));
    }

    #[test]
    fn nested_field_codegen_uses_child_wire_len_and_codec() {
        let input: DeriveInput =
            syn::parse_str("struct Outer { #[vesc_message(nested)] inner: Inner, tail: u8 }")
                .expect("parse input");
        let expanded = expand_protocol(&input).expect("expand nested").to_string();
        assert!(expanded.contains("< Inner > :: WIRE_LEN"));
        assert!(expanded.contains("split_at_mut_checked"));
        assert!(expanded.contains("split_at_checked"));
    }
}
