//! Compile settings metadata on the host so firmware only needs fixed-size data.
#![forbid(unsafe_code)]

mod choice;
mod image;
mod import;
mod inputs;
mod message;
mod package;
mod telemetry;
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
    group: String,
    subgroup: String,
    description: String,
    tooltip: String,
    scale: String,
    scaled_f32: bool,
    visible_if: Option<String>,
    choices: Vec<(i64, String)>,
    typed_choice: bool,
    step: Option<String>,
    decimals: Option<u8>,
}

mod parse;

use proc_macro2::TokenStream;
use quote::quote;
use syn::{Attribute, Data, DeriveInput, Error, Fields, Path, Result, parse_macro_input};

fn contract_record<T: serde::Serialize>(
    kind: vescpkg_schema::contract::ContractRecordKind,
    value: &T,
) -> TokenStream {
    let bytes = vescpkg_schema::contract::encode_contract_record(kind, value)
        .expect("contract records serialize");
    let asm = vescpkg_schema::contract::format_asm_bytes(&bytes);
    let asm = syn::LitStr::new(&asm, proc_macro2::Span::call_site());
    quote!(::vescpkg_rs::__vescpkg_contract_record!(#asm);)
}

fn settings_record(
    name: &str,
    signature: u32,
    byte_len: usize,
    preview: bool,
    fields: &[Field],
) -> TokenStream {
    use vescpkg_schema::contract::{SettingsContract, SettingsFieldContract};
    let fields = fields
        .iter()
        .map(|field| SettingsFieldContract {
            name: field.name.clone(),
            label: field.label.clone(),
            kind: match field.kind {
                Kind::Bool => "bool",
                Kind::U8 => "u8",
                Kind::U16 => "u16",
                Kind::I32 => "i32",
                Kind::F32 => "f32",
            }
            .into(),
            unit: field.unit.clone(),
            default: field.default.clone(),
            min: Some(field.min.clone()),
            max: Some(field.max.clone()),
            step: field.step.clone(),
            decimals: field.decimals,
            group: field.group.clone(),
            subgroup: field.subgroup.clone(),
            visible_if: field.visible_if.clone(),
            choices: field
                .choices
                .iter()
                .map(|(value, label)| (*value, label.clone()))
                .collect(),
        })
        .collect();
    contract_record(
        vescpkg_schema::contract::ContractRecordKind::Settings,
        &SettingsContract {
            type_name: name.into(),
            signature,
            byte_len,
            preview,
            fields,
        },
    )
}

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

/// Generate a bounded, fixed-layout VESC app-data message codec and schema.
#[proc_macro_derive(VescMessage, attributes(vesc_message))]
pub fn derive_message(input: proc_macro::TokenStream) -> proc_macro::TokenStream {
    message::expand(&parse_macro_input!(input as DeriveInput))
        .unwrap_or_else(Error::into_compile_error)
        .into()
}

/// Derive checked metadata and conversions for a fixed `repr(u8)` choice enum.
#[proc_macro_derive(VescChoice, attributes(vesc_choice))]
pub fn derive_choice(input: proc_macro::TokenStream) -> proc_macro::TokenStream {
    choice::expand(&parse_macro_input!(input as DeriveInput))
        .unwrap_or_else(Error::into_compile_error)
        .into()
}

/// Derive telemetry field metadata from a named struct.
#[proc_macro_derive(VescTelemetry, attributes(metric))]
pub fn derive_telemetry(input: proc_macro::TokenStream) -> proc_macro::TokenStream {
    telemetry::expand_telemetry(&parse_macro_input!(input as DeriveInput))
        .unwrap_or_else(Error::into_compile_error)
        .into()
}

/// Derive event metadata and event ID matching from an enum.
#[proc_macro_derive(VescEvent, attributes(event))]
pub fn derive_event(input: proc_macro::TokenStream) -> proc_macro::TokenStream {
    telemetry::expand_event(&parse_macro_input!(input as DeriveInput))
        .unwrap_or_else(Error::into_compile_error)
        .into()
}

/// Derive typed input requirements and selective sampling from a named struct.
#[proc_macro_derive(VescInputs, attributes(required, optional))]
pub fn derive_inputs(input: proc_macro::TokenStream) -> proc_macro::TokenStream {
    inputs::expand(&parse_macro_input!(input as DeriveInput))
        .unwrap_or_else(Error::into_compile_error)
        .into()
}

/// Define a VESC package from an annotated inline module.
#[proc_macro_attribute]
pub fn package(
    attr: proc_macro::TokenStream,
    item: proc_macro::TokenStream,
) -> proc_macro::TokenStream {
    package::expand_package(attr.into(), item.into())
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
            Kind::F32 if self.scaled_f32 => {
                let scaled = (self.default.parse::<f32>().unwrap()
                    * self.scale.parse::<f32>().unwrap())
                .round();
                let value = scaled.to_string().parse::<i16>().unwrap();
                value.to_be_bytes().to_vec()
            }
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

    fn metadata_value(&self, value: &str) -> TokenStream {
        match self.kind {
            Kind::Bool => {
                let value = value == "1";
                quote!(::vescpkg_rs::ConfigValue::Bool(#value))
            }
            Kind::U8 | Kind::U16 => {
                let value = value.parse::<u32>().unwrap();
                quote!(::vescpkg_rs::ConfigValue::Unsigned(#value))
            }
            Kind::I32 => {
                let value = value.parse::<i32>().unwrap();
                quote!(::vescpkg_rs::ConfigValue::Signed(#value))
            }
            Kind::F32 => {
                let value = value.parse::<f32>().unwrap();
                quote!(::vescpkg_rs::ConfigValue::Float(#value))
            }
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
    let attrs = input
        .attrs
        .iter()
        .filter(|attr| attr.path().is_ident("vesc"))
        .collect::<Vec<_>>();
    if attrs
        .iter()
        .any(|attr| contains_schema(attr).unwrap_or(false))
    {
        if attrs.len() != 1 {
            return Err(Error::new_spanned(
                input,
                "combine schema options into one #[vesc(...)] attribute",
            ));
        }
        return image::expand(input, attrs[0]);
    }
    let hooks = parse_hooks(&attrs)?;
    expand_fields(input, hooks)
}

#[derive(Default)]
struct Hooks {
    validate: Option<Path>,
    check: Option<Path>,
    migrate: Option<Path>,
    preview: bool,
}

fn contains_schema(attr: &Attribute) -> Result<bool> {
    let mut schema = false;
    attr.parse_nested_meta(|meta| {
        schema |= meta.path.is_ident("schema");
        if meta.input.peek(syn::Token![=]) {
            meta.value()?.parse::<syn::Expr>()?;
        }
        Ok(())
    })?;
    Ok(schema)
}

fn parse_hooks(attrs: &[&Attribute]) -> Result<Hooks> {
    let mut hooks = Hooks::default();
    for attr in attrs {
        attr.parse_nested_meta(|meta| {
            if meta.path.is_ident("preview") {
                if hooks.preview {
                    return Err(meta.error("duplicate preview option"));
                }
                hooks.preview = meta.value()?.parse::<syn::LitBool>()?.value;
                return Ok(());
            }
            let slot = if meta.path.is_ident("validate") {
                &mut hooks.validate
            } else if meta.path.is_ident("check") {
                &mut hooks.check
            } else if meta.path.is_ident("migrate") {
                &mut hooks.migrate
            } else {
                return Err(meta.error("expected validate, check or migrate"));
            };
            if slot.replace(meta.value()?.parse::<Path>()?).is_some() {
                return Err(meta.error("duplicate config hook"));
            }
            Ok(())
        })?;
    }
    Ok(hooks)
}

fn expand_fields(input: &DeriveInput, hooks: Hooks) -> Result<TokenStream> {
    let name = &input.ident;
    let fields = named_fields(input)?;
    let schema = fields
        .named
        .iter()
        .map(Field::parse)
        .collect::<Result<Vec<_>>>()?;
    let CodecTokens {
        default_bytes,
        defaults,
        checks,
        encode,
        decode,
    } = codec_tokens(fields, &schema)?;
    let (signature, xml, uncompressed_xml) = xml::generate(&schema);
    let mut default_bytes = default_bytes;
    default_bytes[..4].copy_from_slice(&signature.to_be_bytes());
    let len = default_bytes.len();
    let xml = syn::LitByteStr::new(&xml, name.span());
    let uncompressed_xml = syn::LitByteStr::new(&uncompressed_xml, name.span());
    let image = syn::LitByteStr::new(&default_bytes, name.span());
    let metadata = metadata_tokens(&schema);
    let set_field_str = set_field_tokens(fields, &schema);
    let validation = hooks.validate.map_or_else(
        || quote!(),
        |validate| {
            quote! {
                if !#validate(self) {
                    return Err(::vescpkg_rs::ConfigError::InvalidValue(stringify!(#name)));
                }
            }
        },
    );
    let check = hooks
        .check
        .map_or_else(|| quote!(), |check| quote!(#check(self)?;));
    let migration = hooks.migrate.map_or_else(
        || quote!(),
        |migrate| {
            quote! {
                fn migrate(bytes: &[u8]) -> ::core::option::Option<Self::Bytes> {
                    #migrate(bytes)
                }
            }
        },
    );
    let preview = hooks.preview;
    let contract = settings_record(&name.to_string(), signature, len, preview, &schema);
    Ok(quote! {
        #contract
        impl ::core::default::Default for #name {
            fn default() -> Self { Self { #defaults } }
        }
        impl ::vescpkg_rs::VescConfig for #name {
            type Bytes = [u8; #len];
            const LEN: usize = #len;
            const SIGNATURE: u32 = #signature;
            const DEFAULT_BYTES: Self::Bytes = *#image;
            const XML: &'static [u8] = #xml;
            const XML_UNCOMPRESSED: &'static [u8] = #uncompressed_xml;
            const FIELDS: &'static [::vescpkg_rs::ConfigField] = &[#(#metadata),*];
            const PREVIEW: bool = #preview;

            #[cfg(not(target_arch = "arm"))]
            fn set_field_str(
                &mut self,
                name: &str,
                value: &str,
            ) -> ::core::result::Result<(), ::vescpkg_rs::ConfigError> {
                match name {
                    #(#set_field_str),*,
                    _ => Err(::vescpkg_rs::ConfigError::InvalidValue("unknown")),
                }
            }

            fn validate(&self) -> ::core::result::Result<(), ::vescpkg_rs::ConfigError> {
                #checks
                #validation
                #check
                Ok(())
            }

            #migration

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

fn set_field_tokens(fields: &syn::FieldsNamed, schema: &[Field]) -> Vec<TokenStream> {
    fields
        .named
        .iter()
        .zip(schema)
        .map(|(syntax, field)| {
            let ident = syntax.ident.as_ref().unwrap();
            let name = ident.to_string();
            let ty = &syntax.ty;
            let invalid = quote!(::vescpkg_rs::ConfigError::InvalidValue(#name));
            let assignment = if field.kind == Kind::Bool {
                quote! {
                    self.#ident = match value {
                        "true" | "1" => true,
                        "false" | "0" => false,
                        _ => return Err(#invalid),
                    };
                }
            } else if field.typed_choice {
                quote! {
                    self.#ident = if let Ok(tag) = value.parse::<u8>() {
                        <#ty as ::vescpkg_rs::VescChoice>::from_u8(tag).ok_or(#invalid)?
                    } else {
                        <#ty as ::vescpkg_rs::VescChoice>::CHOICES
                            .iter()
                            .find(|choice| choice.label.eq_ignore_ascii_case(value))
                            .and_then(|choice| u8::try_from(choice.value).ok())
                            .and_then(<#ty as ::vescpkg_rs::VescChoice>::from_u8)
                            .ok_or(#invalid)?
                    };
                }
            } else if let Some((_, constructor, _)) = parse::unit_mapping(ty) {
                let constructor = syn::Ident::new(&constructor, ident.span());
                quote! {
                    let parsed = value.parse::<f32>().map_err(|_| #invalid)?;
                    if !parsed.is_finite() { return Err(#invalid); }
                    self.#ident = <#ty>::#constructor(parsed);
                }
            } else if field.kind == Kind::F32 {
                quote! {
                    let parsed = value.parse::<f32>().map_err(|_| #invalid)?;
                    if !parsed.is_finite() { return Err(#invalid); }
                    self.#ident = parsed;
                }
            } else {
                quote! {
                    self.#ident = value.parse::<#ty>().map_err(|_| #invalid)?;
                }
            };
            quote! {
                #name => {
                    #assignment
                    Ok(())
                }
            }
        })
        .collect()
}

struct CodecTokens {
    default_bytes: Vec<u8>,
    defaults: TokenStream,
    checks: TokenStream,
    encode: TokenStream,
    decode: TokenStream,
}

fn codec_tokens(fields: &syn::FieldsNamed, schema: &[Field]) -> Result<CodecTokens> {
    let mut default_bytes = vec![0; 4];
    let mut defaults = TokenStream::new();
    let mut bodies = CodecBodies::default();
    for (field, meta) in fields.named.iter().zip(schema) {
        let ident = field.ident.as_ref().unwrap();
        let ty = &field.ty;
        let offset = default_bytes.len();
        default_bytes.extend(meta.default_bytes());
        let end = default_bytes.len();
        if end > 510 {
            return Err(Error::new_spanned(
                ident,
                "VESC custom configuration exceeds 510 bytes including the signature",
            ));
        }
        let value = if meta.typed_choice {
            quote!(<#ty as ::vescpkg_rs::VescChoice>::DEFAULT)
        } else if let Some((_, constructor, _)) = parse::unit_mapping(ty) {
            let value = meta.default.parse::<f32>().unwrap();
            let constructor = syn::Ident::new(&constructor, ident.span());
            quote!(<#ty>::#constructor(#value))
        } else {
            meta.literal(&meta.default)
        };
        defaults.extend(quote!(#ident: #value,));
        bodies.emit_field(meta, field, offset, end);
    }
    Ok(CodecTokens {
        default_bytes,
        defaults,
        checks: bodies.checks,
        encode: bodies.encode,
        decode: bodies.decode,
    })
}

#[cfg(test)]
mod contract_tests {
    use super::*;
    use quote::quote;
    use vescpkg_schema::contract::{
        EventContract, EventVariantContract, InputFieldContract, InputsContract, MessageContract,
        MessageFieldContract, SettingsContract, SettingsFieldContract, TelemetryContract,
        TelemetryFieldContract,
    };

    fn record_bytes(tokens: TokenStream) -> Vec<u8> {
        fn find(group: &proc_macro2::Group) -> Option<String> {
            for token in group.stream() {
                match token {
                    proc_macro2::TokenTree::Literal(literal) => {
                        let literal: syn::LitStr = syn::parse_str(&literal.to_string()).ok()?;
                        if literal.value().starts_with(".byte ") {
                            return Some(literal.value());
                        }
                    }
                    proc_macro2::TokenTree::Group(group) => {
                        if let Some(found) = find(&group) {
                            return Some(found);
                        }
                    }
                    _ => {}
                }
            }
            None
        }
        let asm = tokens
            .into_iter()
            .find_map(|token| match token {
                proc_macro2::TokenTree::Group(group) => find(&group),
                _ => None,
            })
            .expect("generated record macro has assembler bytes");
        asm.lines()
            .flat_map(|line| line.trim_start_matches(".byte ").split(", "))
            .map(|value| u8::from_str_radix(value.trim_start_matches("0x"), 16).unwrap())
            .collect()
    }

    fn decoded(tokens: TokenStream) -> vescpkg_schema::contract::PackageContract {
        let bytes = record_bytes(tokens);
        vescpkg_schema::contract::decode_contract_section(&bytes).unwrap()
    }

    #[test]
    #[allow(
        clippy::too_many_lines,
        reason = "checks every derive record against its complete decoded contract"
    )]
    fn every_derive_emits_a_decodable_exact_contract_record() {
        let settings = syn::parse2(quote! {
            struct Settings { #[vesc(default = 1, min = 0, max = 3)] level: u8 }
        })
        .unwrap();
        let settings_fields = named_fields(&settings)
            .unwrap()
            .named
            .iter()
            .map(Field::parse)
            .collect::<Result<Vec<_>>>()
            .unwrap();
        let signature = xml::generate(&settings_fields).0;
        let settings_contract = SettingsContract {
            type_name: "Settings".into(),
            signature,
            byte_len: 5,
            preview: false,
            fields: vec![SettingsFieldContract {
                name: "level".into(),
                label: "level".into(),
                kind: "u8".into(),
                unit: String::new(),
                default: "1".into(),
                min: Some("0".into()),
                max: Some("3".into()),
                step: None,
                decimals: None,
                group: "General".into(),
                subgroup: "Settings".into(),
                visible_if: None,
                choices: vec![],
            }],
        };
        let config_expansion = expand_fields(&settings, Hooks::default()).unwrap();
        assert!(
            config_expansion
                .to_string()
                .contains("__vescpkg_contract_record")
        );
        assert_eq!(decoded(config_expansion).settings, vec![settings_contract]);

        let message = syn::parse2(quote! {
            #[vesc_message(id = 7)] struct Ping { value: u16 }
        })
        .unwrap();
        let message_expansion = message::expand(&message).unwrap();
        assert!(
            message_expansion
                .to_string()
                .contains("__vescpkg_contract_record")
        );
        assert_eq!(decoded(message_expansion).messages, vec![MessageContract {
            type_name: "Ping".into(), id: 7, byte_len: 4,
            fields: vec![MessageFieldContract { name: "value".into(), wire_type: "u16".into(), offset: 2, length: 2 }],
            qml_js: "export const PingId = 7;\nexport function encodePing(value) { const bytes = new Uint8Array(4); const view = new DataView(bytes.buffer); view.setUint16(0, 7, false);  view.setUint16(2, value.value, false); return bytes; }\nexport function decodePing(bytes) { if (bytes.byteLength !== 4) throw new RangeError('invalid Ping length'); const view = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength); if (view.getUint16(0, false) !== 7) throw new TypeError('invalid Ping id'); const value = {value: view.getUint16(2, false)};  return value; }".into(),
        }]);

        let tagged_message = syn::parse2(quote! {
            #[vesc_message(id = 8)] enum Command {
                #[vesc_message(tag = 1)] Start { value: u8 },
                #[vesc_message(tag = 2)] Set { value: u8 },
            }
        })
        .unwrap();
        let tagged_expansion = message::expand(&tagged_message).unwrap();
        assert!(
            tagged_expansion
                .to_string()
                .contains("__vescpkg_contract_record")
        );
        let tagged_contract = decoded(tagged_expansion).messages;
        assert_eq!(tagged_contract.len(), 1);
        assert_eq!(tagged_contract[0].type_name, "Command");
        assert_eq!(tagged_contract[0].id, 8);
        assert_eq!(tagged_contract[0].byte_len, 4);
        assert_eq!(
            tagged_contract[0].fields,
            vec![
                MessageFieldContract {
                    name: "Start.value".into(),
                    wire_type: "u8".into(),
                    offset: 3,
                    length: 1,
                },
                MessageFieldContract {
                    name: "Set.value".into(),
                    wire_type: "u8".into(),
                    offset: 3,
                    length: 1,
                },
            ]
        );
        assert!(tagged_contract[0].qml_js.contains("encodeCommand"));

        let telemetry =
            syn::parse2(quote! { struct Metrics { #[metric(id = 1, name = "bus")] bus: Voltage } })
                .unwrap();
        let telemetry_expansion = telemetry::expand_telemetry(&telemetry).unwrap();
        assert!(
            telemetry_expansion
                .to_string()
                .contains("__vescpkg_contract_record")
        );
        assert_eq!(
            decoded(telemetry_expansion).telemetry,
            vec![TelemetryContract {
                type_name: "Metrics".into(),
                fields: vec![TelemetryFieldContract {
                    id: 1,
                    name: "bus".into(),
                    unit: "V".into()
                }]
            }]
        );

        let event = syn::parse2(quote! { enum Events { #[event(id = 2)] Started } }).unwrap();
        let event_expansion = telemetry::expand_event(&event).unwrap();
        assert!(
            event_expansion
                .to_string()
                .contains("__vescpkg_contract_record")
        );
        assert_eq!(
            decoded(event_expansion).events,
            vec![EventContract {
                type_name: "Events".into(),
                variants: vec![EventVariantContract {
                    id: 2,
                    name: "Started".into()
                }]
            }]
        );

        let inputs =
            syn::parse2(quote! { struct Inputs { #[required] speed: Reading<ElectricalSpeed> } })
                .unwrap();
        let inputs_expansion = inputs::expand(&inputs).unwrap();
        assert!(
            inputs_expansion
                .to_string()
                .contains("__vescpkg_contract_record")
        );
        assert_eq!(
            decoded(inputs_expansion).inputs,
            vec![InputsContract {
                type_name: "Inputs".into(),
                fields: vec![InputFieldContract {
                    field: "speed".into(),
                    signal: "ElectricalSpeed".into(),
                    required: true
                }]
            }]
        );
    }
}

#[derive(Default)]
struct CodecBodies {
    checks: TokenStream,
    encode: TokenStream,
    decode: TokenStream,
}

impl CodecBodies {
    fn emit_field(&mut self, field: &Field, syntax: &syn::Field, offset: usize, end: usize) {
        let ident = syntax.ident.as_ref().unwrap();
        let ty = &syntax.ty;
        let label = &field.name;
        let invalid = quote!(::vescpkg_rs::ConfigError::InvalidValue(#label));
        if field.kind == Kind::Bool {
            self.emit_bool(ident, offset, &invalid);
            return;
        }
        if field.typed_choice {
            self.emit_typed_choice(field, ident, ty, offset, &invalid);
            return;
        }
        self.emit_numeric(field, ident, ty, offset, end, &invalid);
    }

    fn emit_bool(&mut self, ident: &syn::Ident, offset: usize, invalid: &TokenStream) {
        self.encode
            .extend(quote!(bytes[#offset] = u8::from(self.#ident);));
        self.decode.extend(quote!(#ident: match bytes[#offset] {
            0 => false, 1 => true, _ => return Err(#invalid),
        },));
    }

    fn emit_typed_choice(
        &mut self,
        field: &Field,
        ident: &syn::Ident,
        ty: &syn::Type,
        offset: usize,
        invalid: &TokenStream,
    ) {
        let choice_count = field.choices.len();
        let default = field.default.parse::<u8>().unwrap();
        let choice_assertions = field
            .choices
            .iter()
            .enumerate()
            .map(|(index, (value, label))| {
                quote! {
                    assert!(<#ty as ::vescpkg_rs::VescChoice>::CHOICES[#index].value == #value);
                    assert!(_vesc_choice_str_eq(
                        <#ty as ::vescpkg_rs::VescChoice>::CHOICES[#index].label,
                        #label,
                    ));
                }
            });
        self.checks.extend(quote! {
            const _: () = {
                const fn _vesc_choice_str_eq(left: &str, right: &str) -> bool {
                    let left = left.as_bytes();
                    let right = right.as_bytes();
                    if left.len() != right.len() { return false; }
                    let mut index = 0;
                    while index < left.len() {
                        if left[index] != right[index] { return false; }
                        index += 1;
                    }
                    true
                }
                assert!(<#ty as ::vescpkg_rs::VescChoice>::CHOICES.len() == #choice_count);
                assert!(<#ty as ::vescpkg_rs::VescChoice>::DEFAULT as u8 == #default);
                #(#choice_assertions)*
            };
        });
        self.encode.extend(quote! {
            bytes[#offset] = <#ty as ::vescpkg_rs::VescChoice>::to_u8(self.#ident);
        });
        self.decode.extend(quote! {
            #ident: <#ty as ::vescpkg_rs::VescChoice>::from_u8(bytes[#offset]).ok_or(#invalid)?,
        });
    }

    fn emit_numeric(
        &mut self,
        field: &Field,
        ident: &syn::Ident,
        ty: &syn::Type,
        offset: usize,
        end: usize,
        invalid: &TokenStream,
    ) {
        let (numeric_value, construct) = parse::unit_mapping(ty).map_or_else(
            || (quote!(self.#ident), None),
            |(getter, constructor, _)| {
                let getter = syn::Ident::new(&getter, ident.span());
                let constructor = syn::Ident::new(&constructor, ident.span());
                (quote!(self.#ident.#getter()), Some(constructor))
            },
        );
        let min = field.literal(&field.min);
        let max = field.literal(&field.max);
        self.checks.extend(quote! {
            if !(#min..=#max).contains(&#numeric_value) {
                return Err(#invalid);
            }
        });
        if field.kind == Kind::F32 && !field.scaled_f32 {
            self.checks.extend(quote! {
                if ::vescpkg_rs::protocol_buffer::float32_auto_bits(#numeric_value) != #numeric_value.to_bits() {
                    return Err(#invalid);
                }
            });
        }
        if field.scaled_f32 {
            let scale = field.scale.parse::<f32>().unwrap();
            self.checks.extend(quote! {
                let scaled = (#numeric_value * #scale).round();
                if !scaled.is_finite() || !(-32768.0..=32767.0).contains(&scaled) {
                    return Err(#invalid);
                }
            });
            self.emit_scaled_f32(ident, ty, offset..end, &numeric_value, construct, scale);
            return;
        }
        if !field.choices.is_empty() {
            let values = field
                .choices
                .iter()
                .map(|(choice, _)| field.literal(&choice.to_string()));
            self.checks.extend(quote! {
                if ![#(#values),*].contains(&self.#ident) {
                    return Err(#invalid);
                }
            });
        }
        self.encode
            .extend(quote!(bytes[#offset..#end].copy_from_slice(&#numeric_value.to_be_bytes());));
        let indexes = offset..end;
        if let Some(constructor) = construct {
            self.decode.extend(
                quote!(#ident: <#ty>::#constructor(f32::from_be_bytes([#(bytes[#indexes]),*])),),
            );
        } else {
            self.decode
                .extend(quote!(#ident: <#ty>::from_be_bytes([#(bytes[#indexes]),*]),));
        }
    }

    fn emit_scaled_f32(
        &mut self,
        ident: &syn::Ident,
        ty: &syn::Type,
        range: std::ops::Range<usize>,
        numeric_value: &TokenStream,
        construct: Option<syn::Ident>,
        scale: f32,
    ) {
        let start = range.start;
        let end = range.end;
        self.encode.extend(quote! {
            let scaled = (#numeric_value * #scale).round();
            #[allow(clippy::cast_possible_truncation)]
            let value = scaled as i16;
            bytes[#start..#end].copy_from_slice(&value.to_be_bytes());
        });
        if let Some(constructor) = construct {
            self.decode.extend(quote! {
                #ident: <#ty>::#constructor(f32::from(i16::from_be_bytes([bytes[#start], bytes[#start + 1]])) / #scale),
            });
        } else {
            self.decode.extend(quote! {
                #ident: f32::from(i16::from_be_bytes([bytes[#start], bytes[#start + 1]])) / #scale,
            });
        }
    }
}

fn metadata_tokens(schema: &[Field]) -> Vec<TokenStream> {
    schema
        .iter()
        .map(|field| {
            let field_name = &field.name;
            let label = &field.label;
            let group = &field.group;
            let subgroup = &field.subgroup;
            let description = &field.description;
            let tooltip = &field.tooltip;
            let visible_if = if let Some(condition) = field.visible_if.as_deref() {
                quote!(Some(#condition))
            } else {
                quote!(None)
            };
            let scale = field.scale.parse::<f32>().unwrap_or(1.0);
            let default = field.metadata_value(&field.default);
            let min = field.metadata_value(&field.min);
            let max = field.metadata_value(&field.max);
            let kind = match (field.kind, field.choices.is_empty()) {
                (Kind::Bool, _) => quote!(::vescpkg_rs::ConfigKind::Bool),
                (Kind::U8 | Kind::U16, false) => quote!(::vescpkg_rs::ConfigKind::Enum),
                (Kind::U8 | Kind::U16, true) => quote!(::vescpkg_rs::ConfigKind::Unsigned),
                (Kind::I32, _) => quote!(::vescpkg_rs::ConfigKind::Signed),
                (Kind::F32, _) => quote!(::vescpkg_rs::ConfigKind::Float),
            };
            let (min, max) = if field.kind == Kind::Bool {
                (quote!(None), quote!(None))
            } else {
                (quote!(Some(#min)), quote!(Some(#max)))
            };
            let unit = &field.unit;
            let step = field.step.as_ref().map_or_else(
                || quote!(None),
                |step| {
                    let step = step.parse::<f32>().unwrap();
                    quote!(Some(#step))
                },
            );
            let decimals = field
                .decimals
                .map_or_else(|| quote!(None), |decimals| quote!(Some(#decimals)));
            let choices = field.choices.iter().map(
            |(value, label)| quote!(::vescpkg_rs::ConfigChoice { value: #value, label: #label }),
        );
            quote! {
                ::vescpkg_rs::ConfigField {
                    name: #field_name,
                    label: #label,
                    group: #group,
                    subgroup: #subgroup,
                    description: #description,
                    tooltip: #tooltip,
                    kind: #kind,
                    default: #default,
                    min: #min,
                    max: #max,
                    unit: #unit,
                    scale: #scale,
                    step: #step,
                    decimals: #decimals,
                    visible_if: #visible_if,
                    choices: &[#(#choices),*],
                }
            }
        })
        .collect()
}
