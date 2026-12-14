use proc_macro2::{Span, TokenStream};
use quote::{format_ident, quote};
use std::collections::HashSet;
use syn::spanned::Spanned;
use syn::{Attribute, Data, DeriveInput, Expr, Field, Fields, Ident, Path, Result, Token, Type};

use crate::common::{
    ParsedF32, WirePrim, default_crate_path, is_wire_byte_type, literal_usize,
    parse_byte_array_expr, parse_byte_array_len, parse_f32_expr, parse_wire_prim_after_eq,
    scale_const_assert, upper_field_const_ident,
};

struct ConfigContainerIr {
    len: Option<Expr>,
    signature: Option<[Expr; 4]>,
    view: Option<Ident>,
    editor: Option<Ident>,
    image: Option<Ident>,
    crate_path: Path,
}

impl ConfigContainerIr {
    fn parse(attrs: &[Attribute]) -> Result<Self> {
        let mut len = None;
        let mut signature = None;
        let mut view = None;
        let mut editor = None;
        let mut image = None;
        let mut crate_path = None;
        let mut seen = HashSet::new();

        for attr in attrs {
            if !attr.path().is_ident("vesc_config") {
                continue;
            }
            attr.parse_nested_meta(|meta| {
                let key = meta.path.get_ident().map(ToString::to_string).unwrap_or_default();
                if !seen.insert(key.clone()) {
                    return Err(syn::Error::new(meta.path.span(), format!("duplicate `{key}` attribute")));
                }
                if meta.path.is_ident("len") {
                    let value = meta.value()?;
                    len = Some(value.parse()?);
                    Ok(())
                } else if meta.path.is_ident("signature") {
                    let value = meta.value()?;
                    let elems = parse_byte_array_expr(value)?;
                    let arr: [Expr; 4] = elems.try_into().map_err(|v: Vec<Expr>| {
                        meta.error(format!(
                            "`signature` must contain exactly 4 bytes, found {}",
                            v.len()
                        ))
                    })?;
                    signature = Some(arr);
                    Ok(())
                } else if meta.path.is_ident("view") {
                    let value = meta.value()?;
                    view = Some(value.parse()?);
                    Ok(())
                } else if meta.path.is_ident("editor") {
                    let value = meta.value()?;
                    editor = Some(value.parse()?);
                    Ok(())
                } else if meta.path.is_ident("image") {
                    let value = meta.value()?;
                    image = Some(value.parse()?);
                    Ok(())
                } else if meta.path.is_ident("crate") {
                    let value = meta.value()?;
                    crate_path = Some(value.parse()?);
                    Ok(())
                } else {
                    Err(meta.error(
                        "unsupported `#[vesc_config(...)]` attribute; expected `len`, `signature`, `view`, `editor`, `image`, or `crate`",
                    ))
                }
            })?;
        }

        Ok(Self {
            len,
            signature,
            view,
            editor,
            image,
            crate_path: crate_path.unwrap_or_else(default_crate_path),
        })
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum SpecialKind {
    Duration,
    Voltage,
    Erpm,
    SampleRate,
    EnumByte,
    WireByte,
}

fn set_special_kind(
    special: &mut Option<SpecialKind>,
    kind: SpecialKind,
    span: Span,
) -> Result<()> {
    if special.is_some() {
        return Err(syn::Error::new(
            span,
            "conflicting custom-config field kind attributes",
        ));
    }
    *special = Some(kind);
    Ok(())
}

#[derive(Default)]
struct ConfigFieldAttrs {
    section: bool,
    offset: Option<Expr>,
    const_name: Option<Ident>,
    scale: Option<ParsedF32>,
    raw_ty: Option<Type>,
    wire: Option<WirePrim>,
    special: Option<SpecialKind>,
    read: Option<Expr>,
    try_read: Option<Expr>,
    write: Option<Expr>,
}

impl ConfigFieldAttrs {
    fn has_non_section_attrs(&self) -> bool {
        self.offset.is_some()
            || self.const_name.is_some()
            || self.scale.is_some()
            || self.raw_ty.is_some()
            || self.wire.is_some()
            || self.special.is_some()
            || self.read.is_some()
            || self.try_read.is_some()
            || self.write.is_some()
    }

    fn parse_special_kind(path: &syn::Path) -> Option<SpecialKind> {
        if path.is_ident("duration") {
            Some(SpecialKind::Duration)
        } else if path.is_ident("voltage") {
            Some(SpecialKind::Voltage)
        } else if path.is_ident("erpm") {
            Some(SpecialKind::Erpm)
        } else if path.is_ident("sample_rate") {
            Some(SpecialKind::SampleRate)
        } else if path.is_ident("enum_byte") {
            Some(SpecialKind::EnumByte)
        } else if path.is_ident("wire_byte") {
            Some(SpecialKind::WireByte)
        } else {
            None
        }
    }

    fn apply_meta(
        &mut self,
        meta: &syn::meta::ParseNestedMeta<'_>,
        seen: &mut HashSet<String>,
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
        let is_section = meta.path.is_ident("section");
        if (is_section && self.has_non_section_attrs()) || (!is_section && self.section) {
            return Err(syn::Error::new(
                meta.path.span(),
                "`section` cannot be combined with other field attributes",
            ));
        }
        if is_section {
            self.section = true;
            return Ok(());
        }
        if let Some(kind) = Self::parse_special_kind(&meta.path) {
            if self.scale.is_some() || self.wire.is_some() {
                return Err(syn::Error::new(
                    meta.path.span(),
                    "specialized descriptor attributes cannot be combined with `scale` or `wire`",
                ));
            }
            return set_special_kind(&mut self.special, kind, meta.path.span());
        }
        if meta.path.is_ident("offset") {
            self.offset = Some(meta.value()?.parse()?);
        } else if meta.path.is_ident("const_name") {
            self.const_name = Some(meta.value()?.parse()?);
        } else if meta.path.is_ident("scale") {
            if self.special.is_some() {
                return Err(syn::Error::new(
                    meta.path.span(),
                    "specialized descriptor attributes cannot be combined with `scale`",
                ));
            }
            self.scale = Some(parse_f32_expr(meta.value()?, true)?);
        } else if meta.path.is_ident("raw") {
            self.raw_ty = Some(meta.value()?.parse()?);
        } else if meta.path.is_ident("wire") {
            if self.special.is_some() {
                return Err(syn::Error::new(
                    meta.path.span(),
                    "specialized descriptor attributes cannot be combined with `wire`",
                ));
            }
            self.wire = Some(parse_wire_prim_after_eq(meta.input)?);
        } else if meta.path.is_ident("map") || meta.path.is_ident("read") {
            if self.read.is_some() || self.try_read.is_some() {
                return Err(
                    meta.error("cannot specify multiple `map`/`read`/`try_read` attributes")
                );
            }
            self.read = Some(meta.value()?.parse()?);
        } else if meta.path.is_ident("try_read") {
            if self.read.is_some() || self.try_read.is_some() {
                return Err(
                    meta.error("cannot specify multiple `map`/`read`/`try_read` attributes")
                );
            }
            self.try_read = Some(meta.value()?.parse()?);
        } else if meta.path.is_ident("write") {
            self.write = Some(meta.value()?.parse()?);
        } else {
            return Err(meta.error(
                "unsupported field `#[vesc_config(...)]` attribute; expected `offset`, `const_name`, `scale`, `raw`, `wire`, `duration`, `voltage`, `erpm`, `sample_rate`, `enum_byte`, `wire_byte`, `map`, `read`, `try_read`, or `write`",
            ));
        }
        Ok(())
    }

    fn parse(attrs: &[Attribute]) -> Result<Self> {
        let mut parsed = Self::default();
        let mut seen = HashSet::new();
        for attr in attrs {
            if !attr.path().is_ident("vesc_config") {
                continue;
            }
            attr.parse_nested_meta(|meta| parsed.apply_meta(&meta, &mut seen))?;
        }
        Ok(parsed)
    }
}

enum FieldWidth<'a> {
    Const(usize),
    Expr(&'a Expr),
}

impl FieldWidth<'_> {
    fn tokens(&self) -> TokenStream {
        match self {
            Self::Const(n) => quote!(#n),
            Self::Expr(expr) => quote!(#expr),
        }
    }

    fn as_usize(&self) -> Option<usize> {
        match self {
            Self::Const(n) => Some(*n),
            Self::Expr(expr) => literal_usize(expr),
        }
    }
}

fn check_reserved_field_name(ident: &Ident, has_image: bool) -> Result<()> {
    let raw = ident.to_string();
    let name = raw.strip_prefix("r#").unwrap_or(&raw);
    let always_reserved = matches!(
        name,
        "new"
            | "image"
            | "as_bytes"
            | "as_bytes_mut"
            | "editor"
            | "view"
            | "edit"
            | "edit_bytes"
            | "decode_from_image"
            | "encode_to_image"
            | "from_serialized"
            | "from_raw_bytes"
            | "to_image"
            | "encode"
            | "copy_from_raw_bytes"
            | "write_payload_bytes"
    );
    let image_reserved = has_image && matches!(name, "from_image" | "inner" | "inner_mut");
    if always_reserved || image_reserved {
        return Err(syn::Error::new(
            ident.span(),
            format!(
                "vesc_config field name `{name}` collides with a reserved generated method name"
            ),
        ));
    }
    Ok(())
}

fn schema_trait_for_type(ty: &Type) -> Option<Path> {
    let Type::Path(type_path) = ty else {
        return None;
    };
    let mut path = type_path.path.clone();
    let last = path.segments.last_mut()?;
    last.ident = format_ident!("{}VescpkgSchema", last.ident);
    Some(path)
}

enum ConfigFieldIr<'a> {
    Codec,
    Section,
    Flag,
    WireByte {
        is_u8: bool,
        read: Option<Expr>,
        try_read: Option<Expr>,
        write: Option<Expr>,
    },
    WireU16 {
        read: Option<Expr>,
        try_read: Option<Expr>,
        write: Option<Expr>,
    },
    EnumByte {
        raw_ty: Type,
        read: Option<Expr>,
        try_read: Option<Expr>,
        write: Option<Expr>,
    },
    UnsignedU16Descriptor {
        kind: SpecialKind,
        read: Option<Expr>,
        try_read: Option<Expr>,
        write: Option<Expr>,
    },
    ScaledDescriptor {
        raw_ty: Type,
        scale: ParsedF32,
        read: Option<Expr>,
        try_read: Option<Expr>,
        write: Option<Expr>,
    },
    ScaledRaw {
        wire: WirePrim,
        scale: ParsedF32,
        is_plain_f32: bool,
        read: Option<Expr>,
        try_read: Option<Expr>,
        write: Option<Expr>,
    },
    DirectPrim(WirePrim),
    ByteArray(&'a Expr),
    WireConvert {
        wire: WirePrim,
        read: Option<Expr>,
        try_read: Option<Expr>,
        write: Option<Expr>,
    },
}

impl<'a> ConfigFieldIr<'a> {
    fn width(&self) -> FieldWidth<'a> {
        match self {
            Self::Section | Self::Codec => FieldWidth::Const(0),
            Self::Flag | Self::WireByte { .. } | Self::EnumByte { .. } => FieldWidth::Const(1),
            Self::WireU16 { .. }
            | Self::UnsignedU16Descriptor { .. }
            | Self::ScaledDescriptor { .. } => FieldWidth::Const(2),
            Self::DirectPrim(prim)
            | Self::ScaledRaw { wire: prim, .. }
            | Self::WireConvert { wire: prim, .. } => FieldWidth::Const(prim.byte_len()),
            Self::ByteArray(expr) => FieldWidth::Expr(expr),
        }
    }

    const fn is_codec(&self) -> bool {
        match self {
            Self::Codec => true,
            Self::Section
            | Self::Flag
            | Self::WireByte { .. }
            | Self::WireU16 { .. }
            | Self::EnumByte { .. }
            | Self::UnsignedU16Descriptor { .. }
            | Self::ScaledDescriptor { .. }
            | Self::ScaledRaw { .. }
            | Self::DirectPrim(_)
            | Self::ByteArray(_)
            | Self::WireConvert { .. } => false,
        }
    }

    const fn is_section(&self) -> bool {
        match self {
            Self::Section => true,
            Self::Codec
            | Self::Flag
            | Self::WireByte { .. }
            | Self::WireU16 { .. }
            | Self::EnumByte { .. }
            | Self::UnsignedU16Descriptor { .. }
            | Self::ScaledDescriptor { .. }
            | Self::ScaledRaw { .. }
            | Self::DirectPrim(_)
            | Self::ByteArray(_)
            | Self::WireConvert { .. } => false,
        }
    }

    fn is_writable(&self) -> bool {
        match self {
            Self::Flag | Self::DirectPrim(_) | Self::ByteArray(_) | Self::Codec | Self::Section => {
                true
            }
            Self::WireByte {
                read,
                try_read,
                write,
                ..
            }
            | Self::WireU16 {
                read,
                try_read,
                write,
            }
            | Self::EnumByte {
                read,
                try_read,
                write,
                ..
            }
            | Self::UnsignedU16Descriptor {
                read,
                try_read,
                write,
                ..
            }
            | Self::ScaledDescriptor {
                read,
                try_read,
                write,
                ..
            }
            | Self::ScaledRaw {
                read,
                try_read,
                write,
                ..
            }
            | Self::WireConvert {
                read,
                try_read,
                write,
                ..
            } => write.is_some() || (read.is_none() && try_read.is_none()),
        }
    }
}

struct CompiledConfigField<'a> {
    ident: &'a Ident,
    ty: &'a Type,
    const_name: Ident,
    off_const: Ident,
    width_const: Ident,
    end_const: Ident,
    cursor_const: Ident,
    off_init: TokenStream,
    cursor_init: TokenStream,
    plan: ConfigFieldIr<'a>,
}

fn plan_scaled_field(
    field: &Field,
    attrs: &ConfigFieldAttrs,
    scale: ParsedF32,
) -> Result<ConfigFieldIr<'static>> {
    let wire = attrs.wire.unwrap_or(WirePrim::I16);
    if !wire.is_scaled_int() {
        return Err(syn::Error::new(
            field.span(),
            "`scale` requires an integer `wire` type (`u8`, `i8`, `u16`, `i16`, `u32`, or `i32`)",
        ));
    }
    let ty = &field.ty;
    let is_plain_f32 = WirePrim::from_type(ty) == Some(WirePrim::F32);
    let has_custom_codec =
        attrs.read.is_some() || attrs.try_read.is_some() || attrs.write.is_some();
    let use_scaled_descriptor =
        attrs.wire.is_none() && !is_plain_f32 && (attrs.raw_ty.is_some() || !has_custom_codec);
    if use_scaled_descriptor {
        Ok(ConfigFieldIr::ScaledDescriptor {
            raw_ty: attrs.raw_ty.clone().unwrap_or_else(|| ty.clone()),
            scale,
            read: attrs.read.clone(),
            try_read: attrs.try_read.clone(),
            write: attrs.write.clone(),
        })
    } else {
        Ok(ConfigFieldIr::ScaledRaw {
            wire,
            scale,
            is_plain_f32,
            read: attrs.read.clone(),
            try_read: attrs.try_read.clone(),
            write: attrs.write.clone(),
        })
    }
}

fn plan_config_field(field: &Field) -> Result<(ConfigFieldAttrs, ConfigFieldIr<'_>)> {
    let attrs = ConfigFieldAttrs::parse(&field.attrs)?;
    let ty = &field.ty;

    if attrs.section {
        if schema_trait_for_type(ty).is_none() {
            return Err(syn::Error::new(
                field.span(),
                "`section` requires a named config struct type",
            ));
        }
        return Ok((attrs, ConfigFieldIr::Section));
    }

    let plan = if let Some(kind) = attrs.special {
        match kind {
            SpecialKind::Duration
            | SpecialKind::Voltage
            | SpecialKind::Erpm
            | SpecialKind::SampleRate => ConfigFieldIr::UnsignedU16Descriptor {
                kind,
                read: attrs.read.clone(),
                try_read: attrs.try_read.clone(),
                write: attrs.write.clone(),
            },
            SpecialKind::EnumByte => ConfigFieldIr::EnumByte {
                raw_ty: attrs.raw_ty.clone().unwrap_or_else(|| ty.clone()),
                read: attrs.read.clone(),
                try_read: attrs.try_read.clone(),
                write: attrs.write.clone(),
            },
            SpecialKind::WireByte => ConfigFieldIr::WireByte {
                is_u8: false,
                read: attrs.read.clone(),
                try_read: attrs.try_read.clone(),
                write: attrs.write.clone(),
            },
        }
    } else if let Some(scale) = attrs.scale.clone() {
        plan_scaled_field(field, &attrs, scale)?
    } else if let Some(wire) = attrs.wire {
        ConfigFieldIr::WireConvert {
            wire,
            read: attrs.read.clone(),
            try_read: attrs.try_read.clone(),
            write: attrs.write.clone(),
        }
    } else if attrs.read.is_some() || attrs.try_read.is_some() || attrs.write.is_some() {
        return Err(syn::Error::new(
            field.span(),
            "`map`, `read`, `try_read`, and `write` require `scale`, `wire`, or a descriptor kind (`wire_byte`, `enum_byte`, `duration`, `voltage`, `erpm`, `sample_rate`)",
        ));
    } else if let Some(prim) = WirePrim::from_type(ty) {
        match prim {
            WirePrim::Bool => ConfigFieldIr::Flag,
            WirePrim::U8 => ConfigFieldIr::WireByte {
                is_u8: true,
                read: None,
                try_read: None,
                write: None,
            },
            WirePrim::U16 => ConfigFieldIr::WireU16 {
                read: None,
                try_read: None,
                write: None,
            },
            other => ConfigFieldIr::DirectPrim(other),
        }
    } else if is_wire_byte_type(ty) {
        ConfigFieldIr::WireByte {
            is_u8: false,
            read: None,
            try_read: None,
            write: None,
        }
    } else if let Some(len_expr) = parse_byte_array_len(ty) {
        ConfigFieldIr::ByteArray(len_expr)
    } else {
        ConfigFieldIr::Codec
    };

    Ok((attrs, plan))
}

fn descriptor_type_and_init(
    field: &CompiledConfigField<'_>,
    crate_path: &Path,
) -> Option<(TokenStream, TokenStream)> {
    let ty = field.ty;
    let off_const = &field.off_const;
    let off = quote!(Self::#off_const);
    match &field.plan {
        ConfigFieldIr::Codec => Some((
            quote!(#crate_path::CustomConfigCodecField<#ty>),
            quote!(#crate_path::CustomConfigCodecField::<#ty>::new(#off)),
        )),
        ConfigFieldIr::Flag
        | ConfigFieldIr::WireConvert {
            wire: WirePrim::Bool,
            ..
        } => Some((
            quote!(#crate_path::CustomConfigFlagField),
            quote!(#crate_path::CustomConfigFlagField::__from_generated::<{ Self::CONFIG_LEN }>(#off)),
        )),
        ConfigFieldIr::WireByte { .. }
        | ConfigFieldIr::WireConvert {
            wire: WirePrim::U8, ..
        } => Some((
            quote!(#crate_path::CustomConfigWireByteField),
            quote!(#crate_path::CustomConfigWireByteField::__from_generated::<{ Self::CONFIG_LEN }>(#off)),
        )),
        ConfigFieldIr::WireU16 { .. }
        | ConfigFieldIr::WireConvert {
            wire: WirePrim::U16,
            ..
        } => Some((
            quote!(#crate_path::CustomConfigWireU16Field),
            quote!(#crate_path::CustomConfigWireU16Field::__from_generated::<{ Self::CONFIG_LEN }>(#off)),
        )),
        ConfigFieldIr::EnumByte { raw_ty, .. } => Some((
            quote!(#crate_path::CustomConfigEnumField<#raw_ty>),
            quote!(#crate_path::CustomConfigEnumField::<#raw_ty>::__from_generated::<{ Self::CONFIG_LEN }>(#off)),
        )),
        ConfigFieldIr::UnsignedU16Descriptor { kind, .. } => {
            let desc = match kind {
                SpecialKind::Duration => quote!(#crate_path::CustomConfigDurationField),
                SpecialKind::Voltage => quote!(#crate_path::CustomConfigVoltageField),
                SpecialKind::Erpm => quote!(#crate_path::CustomConfigElectricalSpeedField),
                SpecialKind::SampleRate => quote!(#crate_path::CustomConfigSampleRateField),
                SpecialKind::EnumByte | SpecialKind::WireByte => unreachable!(),
            };
            Some((
                desc.clone(),
                quote!(#desc::__from_generated::<{ Self::CONFIG_LEN }>(#off)),
            ))
        }
        ConfigFieldIr::ScaledDescriptor { raw_ty, scale, .. } => {
            let scale_tokens = &scale.tokens;
            Some((
                quote!(#crate_path::CustomConfigScaledField<#raw_ty>),
                quote!(#crate_path::CustomConfigScaledField::<#raw_ty>::__from_generated::<{ Self::CONFIG_LEN }>(#off, #scale_tokens)),
            ))
        }
        _ => None,
    }
}

fn read_prim_be_from_image(
    prim: WirePrim,
    crate_path: &Path,
    image_expr: &TokenStream,
    offset_ts: &TokenStream,
) -> TokenStream {
    let width = prim.byte_len();
    match prim {
        WirePrim::Bool => quote! {
            #crate_path::__wire_support::read_config_bytes::<_, 1>(#image_expr, #offset_ts)
                .map(|[__vesc_b]| __vesc_b != 0)
        },
        WirePrim::U8 => quote! {
            #crate_path::__wire_support::read_config_bytes::<_, 1>(#image_expr, #offset_ts)
                .map(|[__vesc_b]| __vesc_b)
        },
        WirePrim::I8 => quote! {
            #crate_path::__wire_support::read_config_bytes::<_, 1>(#image_expr, #offset_ts)
                .map(i8::from_be_bytes)
        },
        WirePrim::U16 => quote! {
            #crate_path::__wire_support::read_config_bytes::<_, #width>(#image_expr, #offset_ts)
                .map(u16::from_be_bytes)
        },
        WirePrim::I16 => quote! {
            #crate_path::__wire_support::read_config_bytes::<_, #width>(#image_expr, #offset_ts)
                .map(i16::from_be_bytes)
        },
        WirePrim::U32 => quote! {
            #crate_path::__wire_support::read_config_bytes::<_, #width>(#image_expr, #offset_ts)
                .map(u32::from_be_bytes)
        },
        WirePrim::I32 => quote! {
            #crate_path::__wire_support::read_config_bytes::<_, #width>(#image_expr, #offset_ts)
                .map(i32::from_be_bytes)
        },
        WirePrim::F32 => quote! {
            #crate_path::__wire_support::read_config_bytes::<_, #width>(#image_expr, #offset_ts)
                .map(f32::from_be_bytes)
        },
    }
}

fn write_prim_be_to_editor(
    prim: WirePrim,
    crate_path: &Path,
    editor_expr: &TokenStream,
    len_ts: &TokenStream,
    offset_ts: &TokenStream,
    val_expr: &TokenStream,
) -> TokenStream {
    match prim {
        WirePrim::Bool => quote! {
            (#editor_expr).set(
                #crate_path::CustomConfigFlagField::__from_generated::<{ #len_ts }>(#offset_ts),
                #val_expr,
            )
        },
        WirePrim::U8 => quote! {
            (#editor_expr).set(
                #crate_path::CustomConfigWireByteField::__from_generated::<{ #len_ts }>(#offset_ts),
                #crate_path::WireByte::new(#val_expr),
            )
        },
        WirePrim::I8 => quote! {{
            let [__vesc_b] = i8::to_be_bytes(#val_expr);
            (#editor_expr).set(
                #crate_path::CustomConfigWireByteField::__from_generated::<{ #len_ts }>(#offset_ts),
                #crate_path::WireByte::new(__vesc_b),
            )
        }},
        WirePrim::U16 => quote! {
            (#editor_expr).set(
                #crate_path::CustomConfigWireU16Field::__from_generated::<{ #len_ts }>(#offset_ts),
                #val_expr,
            )
        },
        WirePrim::I16 => quote! {
            (#editor_expr).set_raw_i16(
                #crate_path::CustomConfigWireU16Field::__from_generated::<{ #len_ts }>(#offset_ts).raw_field(),
                #val_expr,
            )
        },
        WirePrim::U32 => quote! {
            #crate_path::__wire_support::write_config_be_u32(#editor_expr, #offset_ts, #val_expr)
        },
        WirePrim::I32 => quote! {
            #crate_path::__wire_support::write_config_be_u32(#editor_expr, #offset_ts, i32::cast_unsigned(#val_expr))
        },
        WirePrim::F32 => quote! {
            #crate_path::__wire_support::write_config_be_u32(#editor_expr, #offset_ts, f32::to_bits(#val_expr))
        },
    }
}

fn gen_descriptor_view_getter(
    field: &CompiledConfigField<'_>,
    crate_path: &Path,
    allow_dead_code: &TokenStream,
    doc: &str,
    read: Option<&Expr>,
    try_read: Option<&Expr>,
    as_u8: bool,
) -> TokenStream {
    let ident = field.ident;
    let ty = field.ty;
    let const_name = &field.const_name;
    let (ret_ty, body) = if let Some(read_fn) = read {
        (
            quote!(#ty),
            quote! {
                let __vesc_raw = Self::#const_name.__read_or_default(self.0);
                (#read_fn)(__vesc_raw)
            },
        )
    } else if let Some(try_fn) = try_read {
        (
            quote!(::core::option::Option<#ty>),
            quote! {
                let __vesc_raw = Self::#const_name.read(self.0)?;
                #crate_path::__wire_support::into_option((#try_fn)(__vesc_raw))
            },
        )
    } else if as_u8 {
        (
            quote!(#ty),
            quote!(Self::#const_name.__read_or_default(self.0).as_u8()),
        )
    } else {
        (
            quote!(#ty),
            quote!(Self::#const_name.__read_or_default(self.0)),
        )
    };
    quote! {
        #[doc = #doc]
        #allow_dead_code
        #[must_use]
        pub fn #ident(self) -> #ret_ty {
            #body
        }
    }
}

fn gen_scaled_raw_view_getter(
    field: &CompiledConfigField<'_>,
    struct_name: &Ident,
    crate_path: &Path,
    allow_dead_code: &TokenStream,
    doc: &str,
) -> TokenStream {
    let ConfigFieldIr::ScaledRaw {
        wire,
        scale,
        is_plain_f32,
        read,
        try_read,
        ..
    } = &field.plan
    else {
        unreachable!("called only for ScaledRaw fields");
    };
    let ident = field.ident;
    let ty = field.ty;
    let off_const = &field.off_const;
    let off = quote!(#struct_name::#off_const);
    let scale_tokens = &scale.tokens;
    let raw_opt = read_prim_be_from_image(*wire, crate_path, &quote!(self.0), &off);
    let raw_f32 = wire.scaled_int_to_f32(crate_path, &quote!(__vesc_raw));
    let (ret_ty, body) = if let Some(read_fn) = read {
        (
            quote!(#ty),
            quote! {
                let __vesc_raw = (#raw_opt).unwrap_or_default();
                (#read_fn)((#raw_f32) / (#scale_tokens))
            },
        )
    } else if let Some(try_fn) = try_read {
        (
            quote!(::core::option::Option<#ty>),
            quote! {
                let __vesc_raw = (#raw_opt)?;
                #crate_path::__wire_support::into_option((#try_fn)((#raw_f32) / (#scale_tokens)))
            },
        )
    } else if *is_plain_f32 {
        (
            quote!(#ty),
            quote! {
                let __vesc_raw = (#raw_opt).unwrap_or_default();
                (#raw_f32) / (#scale_tokens)
            },
        )
    } else {
        (
            quote!(::core::option::Option<#ty>),
            quote! {
                let __vesc_raw = (#raw_opt)?;
                <#ty as #crate_path::CustomConfigScaledValue>::decode_scaled((#raw_f32) / (#scale_tokens))
            },
        )
    };
    quote! {
        #[doc = #doc]
        #allow_dead_code
        #[must_use]
        pub fn #ident(self) -> #ret_ty {
            #body
        }
    }
}

fn gen_wire_convert_view_getter(
    field: &CompiledConfigField<'_>,
    struct_name: &Ident,
    crate_path: &Path,
    allow_dead_code: &TokenStream,
    doc: &str,
) -> TokenStream {
    let ConfigFieldIr::WireConvert {
        wire,
        read,
        try_read,
        ..
    } = &field.plan
    else {
        unreachable!("called only for WireConvert fields");
    };
    let ident = field.ident;
    let ty = field.ty;
    let off_const = &field.off_const;
    let off = quote!(#struct_name::#off_const);
    let raw_opt = read_prim_be_from_image(*wire, crate_path, &quote!(self.0), &off);
    let wire_ty = wire.rust_type();
    let (ret_ty, body) = if let Some(read_fn) = read {
        (
            quote!(#ty),
            quote! {
                let __vesc_raw: #wire_ty = (#raw_opt).unwrap_or_default();
                (#read_fn)(__vesc_raw)
            },
        )
    } else if let Some(try_fn) = try_read {
        (
            quote!(::core::option::Option<#ty>),
            quote! {
                let __vesc_raw: #wire_ty = (#raw_opt)?;
                #crate_path::__wire_support::into_option((#try_fn)(__vesc_raw))
            },
        )
    } else {
        (
            quote!(::core::option::Option<#ty>),
            quote! {
                let __vesc_raw: #wire_ty = (#raw_opt)?;
                <#ty as ::core::convert::TryFrom<#wire_ty>>::try_from(__vesc_raw).ok()
            },
        )
    };
    quote! {
        #[doc = #doc]
        #allow_dead_code
        #[must_use]
        pub fn #ident(self) -> #ret_ty {
            #body
        }
    }
}

fn view_getter_return_type(field: &CompiledConfigField<'_>) -> TokenStream {
    let ty = field.ty;
    let is_option = match &field.plan {
        ConfigFieldIr::Flag
        | ConfigFieldIr::DirectPrim(_)
        | ConfigFieldIr::ByteArray(_)
        | ConfigFieldIr::Codec
        | ConfigFieldIr::Section => false,
        ConfigFieldIr::WireByte { try_read, .. }
        | ConfigFieldIr::WireU16 { try_read, .. }
        | ConfigFieldIr::EnumByte { try_read, .. }
        | ConfigFieldIr::UnsignedU16Descriptor { try_read, .. }
        | ConfigFieldIr::ScaledDescriptor { try_read, .. } => try_read.is_some(),
        ConfigFieldIr::ScaledRaw {
            is_plain_f32,
            read,
            try_read,
            ..
        } => try_read.is_some() || (read.is_none() && !*is_plain_f32),
        ConfigFieldIr::WireConvert { read, .. } => read.is_none(),
    };
    if is_option {
        quote!(::core::option::Option<#ty>)
    } else {
        quote!(#ty)
    }
}

fn gen_image_getter(
    field: &CompiledConfigField<'_>,
    allow_dead_code: &TokenStream,
    allow_trivially_copy: &TokenStream,
) -> TokenStream {
    let ident = field.ident;
    let ret_ty = view_getter_return_type(field);
    let doc = format!("Read the `{ident}` config field directly from the image.");
    quote! {
        #[doc = #doc]
        #allow_dead_code
        #allow_trivially_copy
        #[inline]
        #[must_use]
        pub fn #ident(&self) -> #ret_ty {
            self.view().#ident()
        }
    }
}

fn gen_view_getter(
    field: &CompiledConfigField<'_>,
    struct_name: &Ident,
    crate_path: &Path,
    allow_dead_code: &TokenStream,
) -> TokenStream {
    let ident = field.ident;
    let ty = field.ty;
    let const_name = &field.const_name;
    let off_const = &field.off_const;
    let off = quote!(#struct_name::#off_const);
    let doc = format!("Read the `{ident}` config field directly from the image.");
    let schema_trait = schema_trait_for_type(ty)
        .unwrap_or_else(|| Path::from(Ident::new("__InvalidSectionType", ty.span())));

    match &field.plan {
        ConfigFieldIr::Section => quote! {
            #[doc = #doc]
            #allow_dead_code
            #[must_use]
            pub const fn #ident(self) -> <#ty as #schema_trait>::__VescpkgView<'a> {
                <#ty>::view(self.0)
            }
        },
        ConfigFieldIr::Codec => quote! {
            #[doc = #doc]
            #allow_dead_code
            #[must_use]
            pub fn #ident(self) -> #ty {
                Self::#const_name.read_or_default(self.0)
            }
        },
        ConfigFieldIr::Flag => {
            gen_descriptor_view_getter(field, crate_path, allow_dead_code, &doc, None, None, false)
        }
        ConfigFieldIr::WireByte {
            is_u8,
            read,
            try_read,
            ..
        } => gen_descriptor_view_getter(
            field,
            crate_path,
            allow_dead_code,
            &doc,
            read.as_ref(),
            try_read.as_ref(),
            *is_u8,
        ),
        ConfigFieldIr::WireU16 { read, try_read, .. }
        | ConfigFieldIr::EnumByte { read, try_read, .. }
        | ConfigFieldIr::UnsignedU16Descriptor { read, try_read, .. }
        | ConfigFieldIr::ScaledDescriptor { read, try_read, .. } => gen_descriptor_view_getter(
            field,
            crate_path,
            allow_dead_code,
            &doc,
            read.as_ref(),
            try_read.as_ref(),
            false,
        ),
        ConfigFieldIr::ScaledRaw { .. } => {
            gen_scaled_raw_view_getter(field, struct_name, crate_path, allow_dead_code, &doc)
        }
        ConfigFieldIr::DirectPrim(prim) => {
            let raw_opt = read_prim_be_from_image(*prim, crate_path, &quote!(self.0), &off);
            quote! {
                #[doc = #doc]
                #allow_dead_code
                #[must_use]
                pub fn #ident(self) -> #ty {
                    (#raw_opt).unwrap_or_default()
                }
            }
        }
        ConfigFieldIr::ByteArray(len_expr) => quote! {
            #[doc = #doc]
            #allow_dead_code
            #[must_use]
            pub fn #ident(self) -> #ty {
                #crate_path::__wire_support::read_config_bytes::<_, { #len_expr }>(self.0, #off)
                    .unwrap_or([0_u8; { #len_expr }])
            }
        },
        ConfigFieldIr::WireConvert { .. } => {
            gen_wire_convert_view_getter(field, struct_name, crate_path, allow_dead_code, &doc)
        }
    }
}

fn gen_descriptor_decode_stmt(
    field: &CompiledConfigField<'_>,
    local_ident: &Ident,
    crate_path: &Path,
    read: Option<&Expr>,
    try_read: Option<&Expr>,
    as_u8: bool,
) -> TokenStream {
    let ty = field.ty;
    let const_name = &field.const_name;
    if let Some(read_fn) = read {
        quote! {
            let __vesc_raw = Self::#const_name.read(__vesc_image)?;
            let #local_ident: #ty = (#read_fn)(__vesc_raw);
        }
    } else if let Some(try_fn) = try_read {
        quote! {
            let __vesc_raw = Self::#const_name.read(__vesc_image)?;
            let #local_ident: #ty = #crate_path::__wire_support::into_option((#try_fn)(__vesc_raw))?;
        }
    } else if as_u8 {
        quote! {
            let #local_ident: #ty = Self::#const_name.read(__vesc_image)?.as_u8();
        }
    } else {
        quote! {
            let #local_ident: #ty = Self::#const_name.read(__vesc_image)?;
        }
    }
}

fn gen_decode_field_stmt(
    field: &CompiledConfigField<'_>,
    local_ident: &Ident,
    crate_path: &Path,
) -> TokenStream {
    let ty = field.ty;
    let const_name = &field.const_name;
    let off_const = &field.off_const;
    let off = quote!(Self::#off_const);

    match &field.plan {
        ConfigFieldIr::Codec => quote! {
            let #local_ident: #ty = Self::#const_name.read(__vesc_image)?;
        },
        ConfigFieldIr::Section => quote! {
            let #local_ident: #ty = #ty::decode_from_image(__vesc_image)?;
        },
        ConfigFieldIr::Flag => {
            gen_descriptor_decode_stmt(field, local_ident, crate_path, None, None, false)
        }
        ConfigFieldIr::WireByte {
            is_u8,
            read,
            try_read,
            ..
        } => gen_descriptor_decode_stmt(
            field,
            local_ident,
            crate_path,
            read.as_ref(),
            try_read.as_ref(),
            *is_u8,
        ),
        ConfigFieldIr::WireU16 { read, try_read, .. }
        | ConfigFieldIr::EnumByte { read, try_read, .. }
        | ConfigFieldIr::UnsignedU16Descriptor { read, try_read, .. }
        | ConfigFieldIr::ScaledDescriptor { read, try_read, .. } => gen_descriptor_decode_stmt(
            field,
            local_ident,
            crate_path,
            read.as_ref(),
            try_read.as_ref(),
            false,
        ),
        ConfigFieldIr::ScaledRaw {
            wire,
            scale,
            is_plain_f32,
            read,
            try_read,
            ..
        } => {
            let scale_tokens = &scale.tokens;
            let raw_opt = read_prim_be_from_image(*wire, crate_path, &quote!(__vesc_image), &off);
            let raw_f32 = wire.scaled_int_to_f32(crate_path, &quote!(__vesc_raw));
            let val_expr = if let Some(read_fn) = read {
                quote!((#read_fn)((#raw_f32) / (#scale_tokens)))
            } else if let Some(try_fn) = try_read {
                quote!(#crate_path::__wire_support::into_option((#try_fn)((#raw_f32) / (#scale_tokens)))?)
            } else if *is_plain_f32 {
                quote!((#raw_f32) / (#scale_tokens))
            } else {
                quote!(<#ty as #crate_path::CustomConfigScaledValue>::decode_scaled((#raw_f32) / (#scale_tokens))?)
            };
            quote! {
                let __vesc_raw = (#raw_opt)?;
                let #local_ident: #ty = #val_expr;
            }
        }
        ConfigFieldIr::DirectPrim(prim) => {
            let raw_opt = read_prim_be_from_image(*prim, crate_path, &quote!(__vesc_image), &off);
            quote! {
                let #local_ident: #ty = (#raw_opt)?;
            }
        }
        ConfigFieldIr::ByteArray(len_expr) => quote! {
            let #local_ident: #ty = #crate_path::__wire_support::read_config_bytes::<_, { #len_expr }>(__vesc_image, #off)?;
        },
        ConfigFieldIr::WireConvert {
            wire,
            read,
            try_read,
            ..
        } => {
            let raw_opt = read_prim_be_from_image(*wire, crate_path, &quote!(__vesc_image), &off);
            let wire_ty = wire.rust_type();
            let val_expr = if let Some(read_fn) = read {
                quote!((#read_fn)(__vesc_raw))
            } else if let Some(try_fn) = try_read {
                quote!(#crate_path::__wire_support::into_option((#try_fn)(__vesc_raw))?)
            } else {
                quote!(<#ty as ::core::convert::TryFrom<#wire_ty>>::try_from(__vesc_raw).ok()?)
            };
            quote! {
                let __vesc_raw: #wire_ty = (#raw_opt)?;
                let #local_ident: #ty = #val_expr;
            }
        }
    }
}

fn gen_editor_setter(
    field: &CompiledConfigField<'_>,
    struct_name: &Ident,
    crate_path: &Path,
    allow_dead_code: &TokenStream,
) -> Option<TokenStream> {
    if !field.plan.is_writable() {
        return None;
    }

    let ident = field.ident;
    let setter_ident = format_ident!("set_{ident}");
    let ty = field.ty;
    let const_name = &field.const_name;
    let off_const = &field.off_const;
    let off = quote!(#struct_name::#off_const);
    let len_ts = quote!(#struct_name::CONFIG_LEN);
    let editor = quote!(&mut self.0);
    let doc = format!("Write the `{ident}` config field into the image.");

    let body = match &field.plan {
        ConfigFieldIr::Codec => quote!(
            #crate_path::CustomConfigEditableField::write_field(
                #struct_name::#const_name,
                &mut self.0,
                value,
            )
        ),
        ConfigFieldIr::Section => return None,
        ConfigFieldIr::Flag => quote!(self.0.set(#struct_name::#const_name, value)),
        ConfigFieldIr::WireByte { is_u8, write, .. } => {
            if let Some(write_fn) = write {
                quote!(self.0.set(#struct_name::#const_name, (#write_fn)(value)))
            } else if *is_u8 {
                quote!(self.0.set(#struct_name::#const_name, #crate_path::WireByte::new(value)))
            } else {
                quote!(self.0.set(#struct_name::#const_name, value))
            }
        }
        ConfigFieldIr::WireU16 { write, .. }
        | ConfigFieldIr::UnsignedU16Descriptor { write, .. }
        | ConfigFieldIr::ScaledDescriptor { write, .. } => {
            let val = write
                .as_ref()
                .map_or_else(|| quote!(value), |f| quote!((#f)(value)));
            quote!(self.0.set(#struct_name::#const_name, #val))
        }
        ConfigFieldIr::EnumByte { write, .. } => {
            let val = write
                .as_ref()
                .map_or_else(|| quote!(value), |f| quote!((#f)(value)));
            quote!(#struct_name::#const_name.write(&mut self.0, #val).is_some())
        }
        ConfigFieldIr::ScaledRaw {
            wire,
            scale,
            is_plain_f32,
            write,
            ..
        } => {
            let scale_tokens = &scale.tokens;
            let float_val = if let Some(write_fn) = write {
                quote!((#write_fn)(value))
            } else if *is_plain_f32 {
                quote!(value)
            } else {
                quote!(<#ty as #crate_path::CustomConfigScaledValue>::encode_scaled(value))
            };
            let scaled_int =
                wire.f32_to_scaled_int(crate_path, &quote!((#float_val) * (#scale_tokens)));
            write_prim_be_to_editor(*wire, crate_path, &editor, &len_ts, &off, &scaled_int)
        }
        ConfigFieldIr::DirectPrim(prim) => {
            write_prim_be_to_editor(*prim, crate_path, &editor, &len_ts, &off, &quote!(value))
        }
        ConfigFieldIr::ByteArray(_) => quote! {
            #crate_path::__wire_support::write_config_bytes(&mut self.0, #off, &value)
        },
        ConfigFieldIr::WireConvert { wire, write, .. } => {
            let wire_ty = wire.rust_type();
            let raw_val = write.as_ref().map_or_else(
                || quote!(<#wire_ty as ::core::convert::From<_>>::from(value)),
                |write_fn| quote!((#write_fn)(value)),
            );
            write_prim_be_to_editor(*wire, crate_path, &editor, &len_ts, &off, &raw_val)
        }
    };

    Some(quote! {
        #[doc = #doc]
        #allow_dead_code
        pub fn #setter_ident(&mut self, value: #ty) -> bool {
            #body
        }
    })
}

#[allow(clippy::too_many_lines)]
pub(crate) fn expand(input: &DeriveInput) -> Result<TokenStream> {
    if !input.generics.params.is_empty() {
        return Err(syn::Error::new(
            input.generics.span(),
            "`VescConfig` does not support generic structs",
        ));
    }

    let container = ConfigContainerIr::parse(&input.attrs)?;
    let struct_name = &input.ident;
    let vis = &input.vis;
    let crate_path = &container.crate_path;
    let view_name = container
        .view
        .unwrap_or_else(|| format_ident!("{struct_name}View"));
    let editor_name = container
        .editor
        .unwrap_or_else(|| format_ident!("{struct_name}Editor"));

    let named_fields = match &input.data {
        Data::Struct(data) => match &data.fields {
            Fields::Named(named) => &named.named,
            _ => {
                return Err(syn::Error::new(
                    input.span(),
                    "`VescConfig` requires a struct with named fields",
                ));
            }
        },
        _ => {
            return Err(syn::Error::new(
                input.span(),
                "`VescConfig` can only be derived for structs",
            ));
        }
    };

    let start_offset: usize = if container.signature.is_some() { 4 } else { 0 };
    let mut host_cursor: Option<usize> = Some(start_offset);
    let mut literal_ranges: Vec<(&Ident, usize, usize)> = Vec::new();
    let mut compiled_fields: Vec<CompiledConfigField<'_>> = Vec::with_capacity(named_fields.len());

    for (idx, field) in named_fields.iter().enumerate() {
        let Some(ident) = field.ident.as_ref() else {
            unreachable!("named fields always have an ident");
        };
        check_reserved_field_name(ident, container.image.is_some())?;
        let (attrs, plan) = plan_config_field(field)?;
        let width = plan.width();

        let off_const = Ident::new(&format!("__VESCPKG_OFF_{idx}"), Span::mixed_site());
        let width_const = Ident::new(&format!("__VESCPKG_WIDTH_{idx}"), Span::mixed_site());
        let end_const = Ident::new(&format!("__VESCPKG_END_{idx}"), Span::mixed_site());
        let cursor_const = Ident::new(&format!("__VESCPKG_CURSOR_{idx}"), Span::mixed_site());

        let prev_cursor_ts = if let Some(prev) = compiled_fields.last() {
            let prev_cursor = &prev.cursor_const;
            quote!(Self::#prev_cursor)
        } else {
            quote!(#start_offset)
        };

        let (off_init, literal_offset) = if let Some(explicit) = attrs.offset {
            if let Some(n) = literal_usize(&explicit) {
                (quote!(#n), Some(n))
            } else {
                (quote!(#explicit), None)
            }
        } else {
            (prev_cursor_ts.clone(), host_cursor)
        };

        let literal_width = if plan.is_codec() {
            None
        } else {
            width.as_usize()
        };
        let literal_end = match (literal_offset, literal_width) {
            (Some(start), Some(w)) => {
                let end = start.checked_add(w).ok_or_else(|| {
                    syn::Error::new(
                        ident.span(),
                        format!("vesc_config field `{ident}` offset + width overflows usize"),
                    )
                })?;
                if w > 0 {
                    for &(prev_ident, prev_start, prev_end) in &literal_ranges {
                        if start < prev_end && prev_start < end {
                            return Err(syn::Error::new(
                                ident.span(),
                                format!(
                                    "vesc_config field `{ident}` (bytes {start}..{end}) overlaps field `{prev_ident}` (bytes {prev_start}..{prev_end})"
                                ),
                            ));
                        }
                    }
                    literal_ranges.push((ident, start, end));
                }
                Some(end)
            }
            _ => None,
        };

        let cursor_init = if let (Some(prev_c), Some(end)) = (host_cursor, literal_end) {
            let next_c = prev_c.max(end);
            host_cursor = Some(next_c);
            quote!(#next_c)
        } else {
            host_cursor = None;
            quote! {
                if #prev_cursor_ts > Self::#end_const {
                    #prev_cursor_ts
                } else {
                    Self::#end_const
                }
            }
        };

        let const_name = attrs
            .const_name
            .unwrap_or_else(|| upper_field_const_ident(ident));
        compiled_fields.push(CompiledConfigField {
            ident,
            ty: &field.ty,
            const_name,
            off_const,
            width_const,
            end_const,
            cursor_const,
            off_init,
            cursor_init,
            plan,
        });
    }

    let config_len_expr = if let Some(explicit_len) = &container.len {
        quote!(#explicit_len)
    } else if let Some(last) = compiled_fields.last() {
        let last_cursor = &last.cursor_const;
        quote!(Self::#last_cursor)
    } else {
        quote!(#start_offset)
    };

    let allow_dead_code = {
        let span = Span::mixed_site();
        let allow_ident = Ident::new("allow", span);
        let dead_ident = Ident::new("dead_code", span);
        let reason_ident = Ident::new("reason", span);
        let _eq = Token![=](span);
        quote!(#[#allow_ident(#dead_ident, #reason_ident = "derived config items may only be partially used")])
    };
    let allow_trivially_copy = {
        let span = Span::mixed_site();
        let allow_ident = Ident::new("allow", span);
        let clippy_ident = Ident::new("clippy", span);
        let lint_ident = Ident::new("trivially_copy_pass_by_ref", span);
        let reason_ident = Ident::new("reason", span);
        let _eq = Token![=](span);
        quote!(#[#allow_ident(#clippy_ident::#lint_ident, #reason_ident = "config images are borrowed by reference to avoid copying the byte buffer")])
    };

    let mut layout_consts = Vec::new();
    let mut struct_consts = Vec::new();
    let mut view_consts = Vec::new();
    let mut bounds_asserts = Vec::new();
    let mut view_getters = Vec::new();
    let mut image_getters = Vec::new();
    let mut editor_setters = Vec::new();
    let mut decode_stmts = Vec::new();
    let mut field_inits = Vec::new();
    let mut encode_calls = Vec::new();
    let mut encode_section_calls = Vec::new();
    let mut section_image_getters = Vec::new();
    let section_fields = compiled_fields
        .iter()
        .filter(|field| field.plan.is_section())
        .collect::<Vec<_>>();

    let all_writable = compiled_fields.iter().all(|field| field.plan.is_writable());
    let max_runtime_offset = usize::from(u16::MAX);

    for (idx, field) in compiled_fields.iter().enumerate() {
        let field_ident = field.ident;
        let const_name = &field.const_name;
        let off_const = &field.off_const;
        let width_const = &field.width_const;
        let end_const = &field.end_const;
        let cursor_const = &field.cursor_const;
        let off_init = &field.off_init;
        let cursor_init = &field.cursor_init;
        let width_ts = if field.plan.is_codec() {
            let ty = field.ty;
            quote!(<#ty as #crate_path::CustomConfigCodec>::WIDTH)
        } else {
            field.plan.width().tokens()
        };
        let local_ident = Ident::new(&format!("__vesc_cfg_field_{idx}"), Span::mixed_site());

        layout_consts.push(quote! {
            #allow_dead_code
            const #off_const: usize = #off_init;
            #allow_dead_code
            const #width_const: usize = #width_ts;
            #allow_dead_code
            const #end_const: usize = Self::#off_const.saturating_add(Self::#width_const);
            #allow_dead_code
            const #cursor_const: usize = #cursor_init;
        });

        if field.plan.is_section() {
            if container.image.is_some() {
                let ty = field.ty;
                let schema_trait = schema_trait_for_type(ty)
                    .unwrap_or_else(|| Path::from(Ident::new("__InvalidSectionType", ty.span())));
                section_image_getters.push(quote! {
                    #[doc = "Borrow this nested config section from the image."]
                    #allow_dead_code
                    #[must_use]
                    pub const fn #field_ident(&self) -> <#ty as #schema_trait>::__VescpkgView<'_> {
                        <#ty>::view(self.inner())
                    }
                });
            }
            view_getters.push(gen_view_getter(
                field,
                struct_name,
                crate_path,
                &allow_dead_code,
            ));
            let local_ident = Ident::new(&format!("__vesc_cfg_field_{idx}"), Span::mixed_site());
            decode_stmts.push(gen_decode_field_stmt(field, &local_ident, crate_path));
            field_inits.push(quote!(#field_ident: #local_ident));
            encode_section_calls.push(quote! {
                __vesc_ok &= self.#field_ident.encode_to_image(image);
            });
            continue;
        }

        bounds_asserts.push(quote! {
            assert!(
                Self::#width_const <= Self::CONFIG_LEN
                    && Self::#off_const <= Self::CONFIG_LEN.saturating_sub(Self::#width_const),
                "vesc_config field offset + width exceeds CONFIG_LEN"
            );
            assert!(
                Self::#off_const < #max_runtime_offset
                    && Self::#width_const <= #max_runtime_offset
                    && Self::#off_const <= #max_runtime_offset.saturating_sub(Self::#width_const),
                "vesc_config field offset/width exceeds runtime u16::MAX offset range"
            );
        });

        if container.signature.is_some() {
            bounds_asserts.push(quote! {
                assert!(
                    Self::#width_const == 0 || Self::#off_const >= 4,
                    "vesc_config field overlaps reserved 4-byte signature at bytes 0..4"
                );
            });
        }

        match &field.plan {
            ConfigFieldIr::ScaledDescriptor { scale, .. }
            | ConfigFieldIr::ScaledRaw { scale, .. } => {
                if let Some(assert_ts) = scale_const_assert(scale) {
                    bounds_asserts.push(assert_ts);
                }
            }
            _ => {}
        }

        if let Some((desc_ty, desc_init)) = descriptor_type_and_init(field, crate_path) {
            let doc = format!("Field descriptor for `{field_ident}`.");
            struct_consts.push(quote! {
                #[doc = #doc]
                #allow_dead_code
                pub const #const_name: #desc_ty = #desc_init;
            });
            view_consts.push(quote! {
                #[doc = #doc]
                #allow_dead_code
                pub const #const_name: #desc_ty = #struct_name::#const_name;
            });
        } else {
            let offset_const = format_ident!("{}_OFFSET", const_name);
            let doc = format!("Byte offset of `{field_ident}` inside the config image.");
            struct_consts.push(quote! {
                #[doc = #doc]
                #allow_dead_code
                pub const #offset_const: usize = Self::#off_const;
            });
            view_consts.push(quote! {
                #[doc = #doc]
                #allow_dead_code
                pub const #offset_const: usize = #struct_name::#offset_const;
            });
        }

        view_getters.push(gen_view_getter(
            field,
            struct_name,
            crate_path,
            &allow_dead_code,
        ));
        if container.image.is_some() {
            image_getters.push(gen_image_getter(
                field,
                &allow_dead_code,
                &allow_trivially_copy,
            ));
        }
        decode_stmts.push(gen_decode_field_stmt(field, &local_ident, crate_path));
        field_inits.push(quote!(#field_ident: #local_ident));

        if let Some(setter) = gen_editor_setter(field, struct_name, crate_path, &allow_dead_code) {
            editor_setters.push(setter);
            let setter_ident = format_ident!("set_{field_ident}");
            encode_calls.push(quote! {
                __vesc_ok &= __vesc_editor.#setter_ident(self.#field_ident);
            });
        }
    }

    let signature_const = container.signature.as_ref().map(|[b0, b1, b2, b3]| {
        quote! {
            /// Four-byte VESC custom-config signature at bytes `0..4`.
            #allow_dead_code
            pub const SIGNATURE: [u8; 4] = [#b0, #b1, #b2, #b3];
        }
    });

    let signature_bounds_assert = container.signature.as_ref().map(|_| {
        quote! {
            assert!(
                Self::CONFIG_LEN >= 4,
                "vesc_config with `signature` requires CONFIG_LEN >= 4"
            );
        }
    });

    let from_serialized_body = if container.signature.is_some() {
        quote! {
            let __vesc_image = #crate_path::CustomConfigImage::<{ Self::CONFIG_LEN }>::from_serialized(
                __vesc_bytes,
                Self::SIGNATURE,
            )?;
            Self::decode_from_image(&__vesc_image)
        }
    } else {
        quote! {
            let __vesc_raw = <&[u8; Self::CONFIG_LEN]>::try_from(__vesc_bytes).ok()?;
            let __vesc_image = #crate_path::CustomConfigImage::<{ Self::CONFIG_LEN }>::from_raw_bytes(*__vesc_raw);
            Self::decode_from_image(&__vesc_image)
        }
    };

    let write_signature_into_bytes = container.signature.as_ref().map(|_| {
        quote! {
            if let ::core::option::Option::Some(__vesc_sig_dst) = __vesc_buf.get_mut(..4) {
                __vesc_sig_dst.copy_from_slice(&Self::SIGNATURE);
            }
        }
    });

    let encode_methods = if all_writable {
        quote! {
            /// Encode all fields of this config into `image` in place.
            ///
            /// Untouched bytes (such as the leading signature or sparse gaps) are preserved.
            #allow_dead_code
            #[must_use]
            pub fn encode_to_image(
                &self,
                image: &mut #crate_path::CustomConfigImage<{ Self::CONFIG_LEN }>,
            ) -> bool {
                let mut __vesc_ok = true;
                #(#encode_section_calls)*
                let mut __vesc_editor = Self::edit(image);
                #(#encode_calls)*
                __vesc_ok
            }

            /// Build a serialized [`CustomConfigImage`](vescpkg_rs::CustomConfigImage) for this config.
            ///
            /// Unset gap bytes are zero-initialized and any configured signature is written at `0..4`.
            #allow_dead_code
            #[must_use]
            pub fn to_image(
                &self,
            ) -> ::core::option::Option<#crate_path::CustomConfigImage<{ Self::CONFIG_LEN }>> {
                let mut __vesc_buf = [0_u8; Self::CONFIG_LEN];
                #write_signature_into_bytes
                let mut __vesc_image = #crate_path::CustomConfigImage::from_raw_bytes(__vesc_buf);
                if self.encode_to_image(&mut __vesc_image) {
                    ::core::option::Option::Some(__vesc_image)
                } else {
                    ::core::option::Option::None
                }
            }

            /// Encode this config directly into `out`, returning `Self::CONFIG_LEN` on success.
            ///
            /// Zero-fills the target slice before writing any signature and all fields.
            #allow_dead_code
            #[must_use]
            pub fn encode(&self, out: &mut [u8]) -> ::core::option::Option<usize> {
                let __vesc_slice = out.get_mut(..Self::CONFIG_LEN)?;
                let __vesc_buf = <&mut [u8; Self::CONFIG_LEN]>::try_from(__vesc_slice).ok()?;
                __vesc_buf.fill(0);
                #write_signature_into_bytes
                let mut __vesc_editor = Self::edit_bytes(__vesc_buf);
                let mut __vesc_ok = true;
                #(#encode_calls)*
                if __vesc_ok {
                    ::core::option::Option::Some(Self::CONFIG_LEN)
                } else {
                    ::core::option::Option::None
                }
            }
        }
    } else {
        quote!()
    };

    let view_doc = format!("Zero-copy borrowed custom-config view for `{struct_name}`.");
    let editor_doc = format!("Zero-copy in-place custom-config editor for `{struct_name}`.");
    let image_tokens = container.image.as_ref().map(|image_name| {
        let image_doc = format!("Zero-copy owned custom-config image wrapper for `{struct_name}`.");
        let image_signature_const = container.signature.as_ref().map(|_| {
            quote! {
                /// Four-byte VESC custom-config signature at bytes `0..4`.
                #allow_dead_code
                pub const SIGNATURE: [u8; 4] = #struct_name::SIGNATURE;
            }
        });
        quote! {
            #[doc = #image_doc]
            #allow_dead_code
            #[derive(Debug, Clone, Copy, PartialEq, Eq)]
            #[repr(transparent)]
            #vis struct #image_name(
                #crate_path::CustomConfigImage<{ #struct_name::CONFIG_LEN }>,
            );

            impl ::core::ops::Deref for #image_name {
                type Target = #crate_path::CustomConfigImage<{ #struct_name::CONFIG_LEN }>;

                fn deref(&self) -> &Self::Target {
                    &self.0
                }
            }

            impl #image_name {
                /// Serialized custom-config image length in bytes.
                #allow_dead_code
                pub const CONFIG_LEN: usize = #struct_name::CONFIG_LEN;

                #image_signature_const
                #(#view_consts)*

                /// Wrap raw serialized bytes in this typed config image.
                #allow_dead_code
                #[must_use]
                pub const fn from_raw_bytes(bytes: [u8; Self::CONFIG_LEN]) -> Self {
                    Self(#crate_path::CustomConfigImage::from_raw_bytes(bytes))
                }

                /// Wrap a [`CustomConfigImage`](vescpkg_rs::CustomConfigImage) in this typed config image.
                #allow_dead_code
                #[must_use]
                pub const fn from_image(
                    image: #crate_path::CustomConfigImage<{ Self::CONFIG_LEN }>,
                ) -> Self {
                    Self(image)
                }

                /// Borrow the underlying [`CustomConfigImage`](vescpkg_rs::CustomConfigImage).
                #allow_dead_code
                #[must_use]
                #allow_trivially_copy
                pub const fn inner(&self) -> &#crate_path::CustomConfigImage<{ Self::CONFIG_LEN }> {
                    &self.0
                }

                /// Mutably borrow the underlying [`CustomConfigImage`](vescpkg_rs::CustomConfigImage).
                #allow_dead_code
                pub fn inner_mut(
                    &mut self,
                ) -> &mut #crate_path::CustomConfigImage<{ Self::CONFIG_LEN }> {
                    &mut self.0
                }

                /// Borrow the underlying serialized config bytes.
                #allow_dead_code
                #[must_use]
                #allow_trivially_copy
                pub const fn as_bytes(&self) -> &[u8; Self::CONFIG_LEN] {
                    self.0.as_bytes()
                }

                /// Borrow a zero-copy typed view over this image.
                #allow_dead_code
                #[must_use]
                #allow_trivially_copy
                pub const fn view(&self) -> #view_name<'_> {
                    #view_name::new(&self.0)
                }

                #(#image_getters)*
                #(#section_image_getters)*
            }
        }
    });

    for left in 0..compiled_fields.len() {
        for right in left.saturating_add(1)..compiled_fields.len() {
            let left_width = &compiled_fields[left].width_const;
            let right_width = &compiled_fields[right].width_const;
            let left_off = &compiled_fields[left].off_const;
            let right_off = &compiled_fields[right].off_const;
            let left_end = &compiled_fields[left].end_const;
            let right_end = &compiled_fields[right].end_const;
            bounds_asserts.push(quote! {
                assert!(
                    Self::#left_width == 0
                        || Self::#right_width == 0
                        || !(Self::#left_off < Self::#right_end && Self::#right_off < Self::#left_end),
                    "vesc_config fields overlap"
                );
            });
        }
    }

    let validate_ident = Ident::new("__VESCPKG_VALIDATE", Span::mixed_site());
    let schema_trait = format_ident!("{struct_name}VescpkgSchema");

    let own_ranges = compiled_fields
        .iter()
        .filter(|field| !field.plan.is_section())
        .map(|field| {
            let off = &field.off_const;
            let end = &field.end_const;
            quote!((Self::#off, Self::#end))
        })
        .collect::<Vec<_>>();
    let section_validation = section_fields.iter().map(|field| {
        let ty = field.ty;
        let signature_guard = container.signature.as_ref().map(|_| quote! {
            let mut __vesc_sig_i = 0_usize;
            while __vesc_sig_i < <#ty>::__VESCPKG_BYTE_RANGES.len() {
                let (__vesc_sig_start, __vesc_sig_end) = <#ty>::__VESCPKG_BYTE_RANGES[__vesc_sig_i];
                assert!(__vesc_sig_start == __vesc_sig_end || __vesc_sig_start >= 4, "vesc_config section field overlaps reserved signature bytes");
                __vesc_sig_i = __vesc_sig_i.saturating_add(1);
            }
        });
        quote! {
            assert!(<#ty>::CONFIG_LEN == Self::CONFIG_LEN, "vesc_config section CONFIG_LEN must match parent CONFIG_LEN");
            #signature_guard
            let mut __vesc_i = 0_usize;
            while __vesc_i < Self::__VESCPKG_BYTE_RANGES.len() {
                let (__vesc_start, __vesc_end) = Self::__VESCPKG_BYTE_RANGES[__vesc_i];
                let mut __vesc_j = 0_usize;
                while __vesc_j < <#ty>::__VESCPKG_BYTE_RANGES.len() {
                    let (__vesc_child_start, __vesc_child_end) = <#ty>::__VESCPKG_BYTE_RANGES[__vesc_j];
                    assert!(__vesc_start == __vesc_end || __vesc_child_start == __vesc_child_end || !(__vesc_start < __vesc_child_end && __vesc_child_start < __vesc_end), "vesc_config fields overlap across sections");
                    __vesc_j = __vesc_j.saturating_add(1);
                }
                __vesc_i = __vesc_i.saturating_add(1);
            }
        }
    }).collect::<Vec<_>>();
    let section_pair_validation = section_fields.iter().enumerate().flat_map(|(left, left_field)| {
        section_fields.iter().skip(left.saturating_add(1)).map(move |right_field| {
            let left_ty = left_field.ty;
            let right_ty = right_field.ty;
            quote! {
                let mut __vesc_i = 0_usize;
                while __vesc_i < <#left_ty>::__VESCPKG_BYTE_RANGES.len() {
                    let (__vesc_start, __vesc_end) = <#left_ty>::__VESCPKG_BYTE_RANGES[__vesc_i];
                    let mut __vesc_j = 0_usize;
                    while __vesc_j < <#right_ty>::__VESCPKG_BYTE_RANGES.len() {
                        let (__vesc_child_start, __vesc_child_end) = <#right_ty>::__VESCPKG_BYTE_RANGES[__vesc_j];
                        assert!(__vesc_start == __vesc_end || __vesc_child_start == __vesc_child_end || !(__vesc_start < __vesc_child_end && __vesc_child_start < __vesc_end), "vesc_config sections overlap");
                        __vesc_j = __vesc_j.saturating_add(1);
                    }
                    __vesc_i = __vesc_i.saturating_add(1);
                }
            }
        })
    }).collect::<Vec<_>>();

    Ok(quote! {
        const _: () = #struct_name::#validate_ident;

        #image_tokens

        #[doc = #view_doc]
        #allow_dead_code
        #[derive(Debug, Clone, Copy, PartialEq, Eq)]
        #[repr(transparent)]
        #vis struct #view_name<'a>(
            &'a #crate_path::CustomConfigImage<{ #struct_name::CONFIG_LEN }>,
        );

        impl<'a> #view_name<'a> {
            /// Wrap a custom-config image in this zero-copy view.
            #allow_dead_code
            #[must_use]
            pub const fn new(
                image: &'a #crate_path::CustomConfigImage<{ #struct_name::CONFIG_LEN }>,
            ) -> Self {
                Self(image)
            }

            /// Borrow the underlying custom-config image.
            #allow_dead_code
            #[must_use]
            pub const fn image(
                self,
            ) -> &'a #crate_path::CustomConfigImage<{ #struct_name::CONFIG_LEN }> {
                self.0
            }

            /// Borrow the underlying serialized config bytes.
            #allow_dead_code
            #[must_use]
            pub const fn as_bytes(self) -> &'a [u8; #struct_name::CONFIG_LEN] {
                self.0.as_bytes()
            }

            #(#view_consts)*
            #(#view_getters)*
        }

        #[doc = #editor_doc]
        #allow_dead_code
        #[repr(transparent)]
        #vis struct #editor_name<'a>(
            #crate_path::CustomConfigEditor<'a, { #struct_name::CONFIG_LEN }>,
        );

        impl<'a> #editor_name<'a> {
            /// Wrap a [`CustomConfigEditor`](vescpkg_rs::CustomConfigEditor) in this typed editor.
            #allow_dead_code
            #[must_use]
            pub const fn new(
                editor: #crate_path::CustomConfigEditor<'a, { #struct_name::CONFIG_LEN }>,
            ) -> Self {
                Self(editor)
            }

            /// Edit a mutable config byte array in place.
            #allow_dead_code
            #[must_use]
            pub fn from_bytes(bytes: &'a mut [u8; #struct_name::CONFIG_LEN]) -> Self {
                Self(#crate_path::CustomConfigEditor::from_bytes(bytes))
            }

            /// Borrow the underlying [`CustomConfigEditor`](vescpkg_rs::CustomConfigEditor).
            #allow_dead_code
            pub fn inner(
                &mut self,
            ) -> &mut #crate_path::CustomConfigEditor<'a, { #struct_name::CONFIG_LEN }> {
                &mut self.0
            }

            #(#editor_setters)*
        }

        #[doc(hidden)]
        #vis trait #schema_trait {
            type __VescpkgView<'a>;
        }

        impl #schema_trait for #struct_name {
            type __VescpkgView<'a> = #view_name<'a>;
        }

        impl #struct_name {
            #(#layout_consts)*

            #[doc(hidden)]
            #vis const __VESCPKG_BYTE_RANGES: &'static [(usize, usize)] = &[#(#own_ranges),*];

            const #validate_ident: () = {
                #[allow(clippy::indexing_slicing, clippy::arithmetic_side_effects, reason = "generated constant range validation uses bounded array indexing and saturating loop increments")]
                {
                #signature_bounds_assert
                #(#bounds_asserts)*
                #(#section_validation)*
                #(#section_pair_validation)*
                }
            };

            /// Serialized custom-config image length in bytes.
            #allow_dead_code
            pub const CONFIG_LEN: usize = #config_len_expr;

            #signature_const
            #(#struct_consts)*

            /// Borrow a zero-copy typed view over `image`.
            #allow_dead_code
            #[must_use]
            pub const fn view(
                image: &#crate_path::CustomConfigImage<{ Self::CONFIG_LEN }>,
            ) -> #view_name<'_> {
                #view_name::new(image)
            }

            /// Edit `image` in place through typed field setters.
            #allow_dead_code
            #[must_use]
            pub fn edit(
                image: &mut #crate_path::CustomConfigImage<{ Self::CONFIG_LEN }>,
            ) -> #editor_name<'_> {
                #editor_name::new(image.editor())
            }

            /// Edit a raw mutable config byte array in place.
            #allow_dead_code
            #[must_use]
            pub fn edit_bytes(bytes: &mut [u8; Self::CONFIG_LEN]) -> #editor_name<'_> {
                #editor_name::from_bytes(bytes)
            }

            /// Decode all fields of this config from `image`.
            #allow_dead_code
            #[must_use]
            pub fn decode_from_image(
                __vesc_image: &#crate_path::CustomConfigImage<{ Self::CONFIG_LEN }>,
            ) -> ::core::option::Option<Self> {
                #(#decode_stmts)*
                ::core::option::Option::Some(Self { #(#field_inits),* })
            }

            /// Validate and decode this config from serialized bytes.
            #allow_dead_code
            #[must_use]
            pub fn from_serialized(__vesc_bytes: &[u8]) -> ::core::option::Option<Self> {
                #from_serialized_body
            }

            #encode_methods
        }
    })
}

#[cfg(test)]
mod tests {
    use syn::DeriveInput;

    use super::expand;

    #[test]
    fn rejects_overlapping_literal_fields() {
        let input: DeriveInput = syn::parse_str(
            "struct Overlap { #[vesc_config(offset = 8)] a: u16, #[vesc_config(offset = 9)] b: u8 }",
        )
        .expect("parse input");
        let err = expand(&input).expect_err("overlap must fail");
        assert!(err.to_string().contains("overlaps field `a`"));
    }

    #[test]
    fn allows_disjoint_out_of_order_explicit_and_advances_cursor() {
        let input: DeriveInput = syn::parse_str(
            "struct Disjoint { #[vesc_config(offset = 8)] a: u16, #[vesc_config(offset = 7)] b: u8, c: u8 }",
        )
        .expect("parse input");
        let expanded = expand(&input)
            .expect("disjoint layout must expand")
            .to_string();
        assert!(expanded.contains("__VESCPKG_OFF_2 : usize = Self :: __VESCPKG_CURSOR_1"));
        assert!(expanded.contains("__VESCPKG_CURSOR_1 : usize = 10usize"));
    }

    #[test]
    fn rejects_reserved_field_names() {
        for field in [
            "image",
            "as_bytes",
            "as_bytes_mut",
            "editor",
            "view",
            "edit",
            "edit_bytes",
            "decode_from_image",
            "encode_to_image",
            "from_serialized",
            "from_raw_bytes",
            "to_image",
            "encode",
            "copy_from_raw_bytes",
            "write_payload_bytes",
            "new",
        ] {
            let src = format!("struct Bad {{ {field}: u8 }}");
            let input: DeriveInput = syn::parse_str(&src).expect("parse input");
            let err = expand(&input).expect_err("reserved field name must fail");
            assert!(err.to_string().contains("reserved generated method name"));
        }

        let image_src = "
            #[vesc_config(image = BadImage)]
            struct BadWithImage { inner: u8 }
        ";
        let input: DeriveInput = syn::parse_str(image_src).expect("parse input");
        let err = expand(&input).expect_err("image-reserved field name must fail");
        assert!(err.to_string().contains("reserved generated method name"));
    }

    #[test]
    fn emits_signature_u16_max_and_const_scale_assertions_inside_impl() {
        let input: DeriveInput = syn::parse_str(
            "
            #[vesc_config(signature = [1, 2, 3, 4])]
            struct Checked {
                #[vesc_config(offset = Self::START, scale = ZERO)]
                val: f32,
            }
            ",
        )
        .expect("parse input");
        let expanded = expand(&input).expect("expand").to_string();
        assert!(expanded.contains("overlaps reserved 4-byte signature"));
        assert!(expanded.contains("exceeds runtime u16::MAX offset range"));
        assert!(expanded.contains("65535usize"));
        assert!(expanded.contains("scale must be finite and positive"));
        assert!(expanded.contains("__VESCPKG_OFF_0 : usize = Self :: START"));
    }

    #[test]
    fn rejects_duplicate_container_and_field_attributes() {
        for src in [
            "#[vesc_config(len = 8, len = 9)] struct DuplicateContainer { value: u8 }",
            "struct DuplicateField { #[vesc_config(offset = 1, offset = 2)] value: u8 }",
            "struct DuplicateScale { #[vesc_config(scale = 1.0, scale = 2.0)] value: f32 }",
        ] {
            let input: DeriveInput = syn::parse_str(src).expect("parse input");
            let err = expand(&input).expect_err("duplicate attributes must fail");
            assert!(err.to_string().contains("duplicate"), "{err}");
        }
    }

    #[test]
    fn valid_config_attributes_parse_into_codegen_ir() {
        let input: DeriveInput = syn::parse_str(
            "#[vesc_config(len = 8, signature = [1, 2, 3, 4], image = ExampleImage)] struct Example { #[vesc_config(offset = 4, scale = 10.0, wire = i16)] value: f32 }",
        )
        .expect("parse input");
        let expanded = expand(&input)
            .expect("valid config attributes must expand")
            .to_string();
        assert!(expanded.contains("CONFIG_LEN"));
        assert!(expanded.contains("SIGNATURE"));
        assert!(expanded.contains("ExampleImage"));
        assert!(expanded.contains("value"));
    }
}
