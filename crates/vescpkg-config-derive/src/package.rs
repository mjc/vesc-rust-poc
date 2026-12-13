//! Expansion for the module-level `#[package]` attribute.

use proc_macro2::TokenStream;
use quote::{format_ident, quote};
use syn::{Error, Expr, Item, ItemMod, LitStr, Meta, Result, Type, parse2};

#[derive(Default)]
struct Options {
    library: bool,
    custom_main: bool,
    name: Option<LitStr>,
    package_type: Option<syn::Ident>,
    requires: Vec<syn::Ident>,
}

struct PeriodicInfo {
    function: syn::Ident,
    name: LitStr,
    interval: u32,
    working_area: usize,
    state_only: bool,
    mutable_state: bool,
    state_index: Option<usize>,
    update_index: Option<usize>,
    signals_index: Option<usize>,
    schedule: syn::Ident,
    signals_type: Option<Type>,
}

struct HandleInfo {
    function: syn::Ident,
    request: Type,
    response: Type,
    returns_option: bool,
    state: Option<(usize, bool)>,
    settings: Option<(usize, bool)>,
    settings_container: bool,
    request_index: usize,
}

struct StopInfo {
    function: syn::Ident,
    returns_unit: bool,
}

struct ImuInfo {
    function: syn::Ident,
    context: bool,
    mutable_state: bool,
}

struct EventsInfo {
    event_type: syn::Ident,
    capacity: usize,
    overflow: syn::Ident,
}

#[derive(Clone, Copy)]
enum RawKind {
    Slice,
    Context,
    StateSlice { mutable: bool },
    StateReply { mutable: bool, packet_type: bool },
}

fn parse_options(tokens: TokenStream) -> Result<Options> {
    let mut options = Options::default();
    if tokens.is_empty() {
        return Ok(options);
    }
    let parser = syn::meta::parser(|meta| {
        if meta.path.is_ident("library") {
            options.library = true;
        } else if meta.path.is_ident("custom_main") {
            options.custom_main = true;
        } else if meta.path.is_ident("name") {
            options.name = Some(meta.value()?.parse()?);
        } else if meta.path.is_ident("package_type") {
            options.package_type = Some(meta.value()?.parse()?);
        } else if meta.path.is_ident("requires") {
            let content;
            syn::bracketed!(content in meta.input);
            options.requires = content
                .parse_terminated(syn::parse::ParseBuffer::parse, syn::Token![,])?
                .into_iter()
                .collect();
        } else {
            return Err(meta.error("unknown package option"));
        }
        Ok(())
    });
    syn::parse::Parser::parse2(parser, tokens)?;
    Ok(options)
}

fn has_attr(attrs: &[syn::Attribute], name: &str) -> bool {
    attrs.iter().any(|attr| attr.path().is_ident(name))
}

fn take_attr(attrs: &mut Vec<syn::Attribute>, name: &str) -> Option<syn::Attribute> {
    let index = attrs.iter().position(|attr| attr.path().is_ident(name))?;
    Some(attrs.remove(index))
}

fn ensure_derive(item: &mut syn::DeriveInput, derive: TokenStream) {
    let Some(attr) = item
        .attrs
        .iter_mut()
        .find(|attr| attr.path().is_ident("derive"))
    else {
        item.attrs.push(syn::parse_quote!(#[derive(#derive)]));
        return;
    };
    let Meta::List(list) = &mut attr.meta else {
        return;
    };
    let parser = syn::punctuated::Punctuated::<syn::Path, syn::Token![,]>::parse_terminated;
    let mut existing = syn::parse::Parser::parse2(parser, list.tokens.clone()).unwrap_or_default();
    let wanted: syn::Path = syn::parse2(derive).unwrap_or_else(|_| syn::parse_quote!(Clone));
    let wanted_name = wanted
        .segments
        .last()
        .map(|segment| segment.ident.to_string());
    if !existing.iter().any(|path| {
        path.segments
            .last()
            .map(|segment| segment.ident.to_string())
            == wanted_name
    }) {
        existing.push(wanted);
    }
    list.tokens = quote!(#existing);
}

fn convert_attr(attrs: &mut Vec<syn::Attribute>, from: &str, to: &str) {
    let mut converted = Vec::new();
    let mut retained = Vec::new();
    let destination = syn::Ident::new(to, proc_macro2::Span::call_site());
    for attr in core::mem::take(attrs) {
        if attr.path().is_ident(from) {
            let converted_attr = match &attr.meta {
                Meta::Path(_) if from == "field" => syn::parse_quote!(#[#destination()]),
                Meta::Path(_) => syn::parse_quote!(#[#destination]),
                Meta::List(list) => {
                    let tokens = &list.tokens;
                    syn::parse_quote!(#[#destination(#tokens)])
                }
                Meta::NameValue(value) => {
                    let value = &value.value;
                    syn::parse_quote!(#[#destination = #value])
                }
            };
            converted.push(converted_attr);
        } else {
            retained.push(attr);
        }
    }
    retained.extend(converted);
    *attrs = retained;
}

fn lower_type_item(item: &mut Item) -> Result<()> {
    match item {
        Item::Enum(item_enum) => {
            if take_attr(&mut item_enum.attrs, "choice").is_some() {
                let mut input: syn::DeriveInput = parse2(quote!(#item_enum))?;
                for variant in &mut item_enum.variants {
                    if let Some(label) = take_attr(&mut variant.attrs, "label") {
                        let value = match label.meta {
                            Meta::List(list) => list.tokens,
                            _ => return Err(Error::new_spanned(label, "label requires a string")),
                        };
                        variant
                            .attrs
                            .push(syn::parse_quote!(#[vesc_choice(label = #value)]));
                    }
                    if take_attr(&mut variant.attrs, "default").is_some() {
                        variant
                            .attrs
                            .push(syn::parse_quote!(#[vesc_choice(default)]));
                    }
                }
                let parsed: syn::DeriveInput = syn::parse2(quote!(#item_enum))?;
                input.data = parsed.data;
                ensure_derive(&mut input, quote!(::vescpkg_rs::VescChoice));
                ensure_derive(&mut input, quote!(Clone));
                ensure_derive(&mut input, quote!(Copy));
                *item_enum = parse2(quote!(#input))?;
            }
            if take_attr(&mut item_enum.attrs, "events").is_some() {
                let mut input: syn::DeriveInput = parse2(quote!(#item_enum))?;
                ensure_derive(&mut input, quote!(Clone));
                ensure_derive(&mut input, quote!(Copy));
                ensure_derive(&mut input, quote!(::vescpkg_rs::VescEvent));
                *item_enum = parse2(quote!(#input))?;
            }
            for variant in &mut item_enum.variants {
                lower_message_fields(&mut variant.fields);
            }
        }
        Item::Struct(item_struct) => {
            let settings = take_attr(&mut item_struct.attrs, "settings");
            let telemetry = take_attr(&mut item_struct.attrs, "telemetry").is_some();
            if settings.is_some() || telemetry {
                let mut input: syn::DeriveInput = parse2(quote!(#item_struct))?;
                if let syn::Data::Struct(data) = &mut input.data
                    && let syn::Fields::Named(fields) = &mut data.fields
                {
                    for field in &mut fields.named {
                        convert_attr(&mut field.attrs, "setting", "vesc");
                        if telemetry && !is_metric_slot(&field.ty) {
                            let ty = &field.ty;
                            field.ty = parse2(quote!(::vescpkg_rs::MetricSlot<#ty>))?;
                        }
                    }
                }
                if let Some(attr) = settings {
                    ensure_derive(&mut input, quote!(Clone));
                    ensure_derive(&mut input, quote!(::vescpkg_rs::VescConfig));
                    let arguments = match attr.meta {
                        Meta::List(list) => list.tokens,
                        _ => TokenStream::new(),
                    };
                    if !arguments.is_empty() {
                        input.attrs.push(syn::parse_quote!(#[vesc(#arguments)]));
                    }
                }
                if telemetry {
                    ensure_derive(&mut input, quote!(Default));
                    ensure_derive(&mut input, quote!(::vescpkg_rs::VescTelemetry));
                }
                *item_struct = parse2(quote!(#input))?;
            }
            lower_message_fields(&mut item_struct.fields);
        }
        _ => {}
    }
    Ok(())
}

fn lower_message_item(item: &mut Item) -> Result<()> {
    let attrs = match item {
        Item::Struct(value) => &mut value.attrs,
        Item::Enum(value) => &mut value.attrs,
        _ => return Ok(()),
    };
    let message = take_attr(attrs, "message");
    let request = take_attr(attrs, "request");
    if let Some(attr) = message {
        let arguments = match attr.meta {
            Meta::List(list) => list.tokens,
            _ => TokenStream::new(),
        };
        let mut input: syn::DeriveInput = parse2(quote!(#item))?;
        ensure_derive(&mut input, quote!(::vescpkg_rs::VescMessage));
        input
            .attrs
            .push(syn::parse_quote!(#[vesc_message(#arguments)]));
        *item = parse2(quote!(#input))?;
    } else if let Some(attr) = request {
        let mut id = None;
        attr.parse_nested_meta(|meta| {
            if meta.path.is_ident("id") {
                id = Some(meta.value()?.parse::<Expr>()?);
                Ok(())
            } else if meta.path.is_ident("reply") {
                let _: Type = meta.value()?.parse()?;
                Ok(())
            } else {
                Err(meta.error("expected id or reply"))
            }
        })?;
        let id = id.ok_or_else(|| Error::new_spanned(&attr, "request requires id = <u16>"))?;
        let mut input: syn::DeriveInput = parse2(quote!(#item))?;
        ensure_derive(&mut input, quote!(::vescpkg_rs::VescMessage));
        input
            .attrs
            .push(syn::parse_quote!(#[vesc_message(id = #id)]));
        *item = parse2(quote!(#input))?;
    }
    Ok(())
}

fn lower_message_fields(fields: &mut syn::Fields) {
    fn lower<'a>(fields: impl Iterator<Item = &'a mut syn::Field>) {
        for field in fields {
            let mut converted = Vec::new();
            let mut retained = Vec::new();
            for attr in core::mem::take(&mut field.attrs) {
                if !attr.path().is_ident("field") {
                    retained.push(attr);
                    continue;
                }
                if let Meta::List(list) = attr.meta {
                    let tokens = list.tokens;
                    converted.push(syn::parse_quote!(#[vesc_message(#tokens)]));
                }
            }
            retained.extend(converted);
            field.attrs = retained;
        }
    }
    match fields {
        syn::Fields::Named(fields) => {
            lower(fields.named.iter_mut());
        }
        syn::Fields::Unnamed(fields) => {
            lower(fields.unnamed.iter_mut());
        }
        syn::Fields::Unit => {}
    }
}

fn is_metric_slot(ty: &Type) -> bool {
    match ty {
        Type::Path(path) => path
            .path
            .segments
            .last()
            .is_some_and(|segment| segment.ident == "MetricSlot"),
        _ => false,
    }
}

fn parse_metric_id_name(attr: &syn::Attribute) -> Result<(u16, LitStr)> {
    let mut id = None;
    let mut name = None;
    attr.parse_nested_meta(|meta| {
        if meta.path.is_ident("id") {
            id = Some(
                meta.value()?
                    .parse::<syn::LitInt>()?
                    .base10_parse::<u16>()?,
            );
        } else if meta.path.is_ident("name") {
            name = Some(meta.value()?.parse::<LitStr>()?);
        } else if meta.path.is_ident("unit") {
            let _: LitStr = meta.value()?.parse()?;
        } else {
            return Err(meta.error("expected metric id, name or unit"));
        }
        Ok(())
    })?;
    let id = id.ok_or_else(|| Error::new_spanned(attr, "metric requires id = <u16>"))?;
    let name = name.ok_or_else(|| Error::new_spanned(attr, "metric requires name = \"...\""))?;
    Ok((id, name))
}

#[allow(clippy::too_many_lines)]
fn parse_periodic(
    attr: &syn::Attribute,
    function: &syn::ItemFn,
    state_type: Option<&Type>,
) -> Result<PeriodicInfo> {
    let mut milliseconds = None;
    let mut hertz = None;
    let mut name = None;
    let mut area = None;
    let mut schedule = syn::Ident::new("FixedDelay", proc_macro2::Span::call_site());
    attr.parse_nested_meta(|meta| {
        if meta.path.is_ident("ms") {
            milliseconds = Some(
                meta.value()?
                    .parse::<syn::LitInt>()?
                    .base10_parse::<u32>()?,
            );
        } else if meta.path.is_ident("hz") {
            hertz = Some(
                meta.value()?
                    .parse::<syn::LitInt>()?
                    .base10_parse::<u32>()?,
            );
        } else if meta.path.is_ident("name") {
            name = Some(meta.value()?.parse::<LitStr>()?);
        } else if meta.path.is_ident("working_area") {
            area = Some(
                meta.value()?
                    .parse::<syn::LitInt>()?
                    .base10_parse::<usize>()?,
            );
        } else if meta.path.is_ident("schedule") {
            let requested: syn::Ident = meta.value()?.parse()?;
            if requested != "fixed_delay" && requested != "fixed_rate" {
                return Err(Error::new_spanned(
                    requested,
                    "schedule must be fixed_delay or fixed_rate",
                ));
            }
            schedule = if requested == "fixed_rate" {
                syn::Ident::new("FixedRate", proc_macro2::Span::call_site())
            } else {
                syn::Ident::new("FixedDelay", proc_macro2::Span::call_site())
            };
        } else {
            return Err(meta.error("unknown periodic option"));
        }
        Ok(())
    })?;
    let interval = match (milliseconds, hertz) {
        (Some(ms), None) if ms > 0 => ms,
        (None, Some(hz)) if hz > 0 => (1_000 / hz).max(1),
        (Some(_), Some(_)) => {
            return Err(Error::new_spanned(
                attr,
                "periodic accepts ms or hz, not both",
            ));
        }
        (None, None) => {
            return Err(Error::new_spanned(
                attr,
                "periodic requires ms = <u32> or hz = <u32>",
            ));
        }
        _ => {
            return Err(Error::new_spanned(
                attr,
                "periodic interval must be greater than zero",
            ));
        }
    };
    let mut state_index = None;
    let mut state_mutability = false;
    let mut update_index = None;
    let mut signals_index = None;
    let mut signals_type = None;
    for (index, argument) in function.sig.inputs.iter().enumerate() {
        let syn::FnArg::Typed(argument) = argument else {
            return Err(Error::new_spanned(
                argument,
                "#[periodic] does not accept a receiver",
            ));
        };
        let last = type_last_ident(&argument.ty);
        if last
            .as_ref()
            .is_some_and(|ident| ident == "Update" || ident == "PackageUpdate")
        {
            update_index = Some(index);
        } else if let Type::Reference(reference) = &*argument.ty {
            if last.as_ref().is_some_and(|ident| ident == "Settings") {
                return Err(Error::new_spanned(
                    &argument.ty,
                    "periodic settings must come from Update::settings()",
                ));
            }
            let is_named_state =
                matches!(&*argument.pat, syn::Pat::Ident(pattern) if pattern.ident == "state");
            let is_typed_state = state_type
                .and_then(type_last_ident)
                .is_some_and(|ident| last.as_ref() == Some(&ident));
            if state_index.is_none() && (is_named_state || is_typed_state) {
                state_index = Some(index);
                state_mutability = reference.mutability.is_some();
            } else {
                if signals_index.is_some() {
                    return Err(Error::new_spanned(
                        &argument.ty,
                        "#[periodic] accepts at most one signals parameter",
                    ));
                }
                signals_index = Some(index);
                signals_type = Some((*argument.ty).clone());
            }
        } else {
            signals_index = Some(index);
            signals_type = Some((*argument.ty).clone());
        }
    }
    let state_only = state_index.is_some() && update_index.is_none() && signals_index.is_none();
    Ok(PeriodicInfo {
        function: function.sig.ident.clone(),
        name: name.unwrap_or_else(|| {
            LitStr::new(&function.sig.ident.to_string(), function.sig.ident.span())
        }),
        interval,
        working_area: area.unwrap_or(if state_only { 1_024 } else { 2_048 }),
        state_only,
        mutable_state: state_mutability,
        state_index,
        update_index,
        signals_index,
        schedule,
        signals_type,
    })
}

fn parse_events(attr: &syn::Attribute, event_type: syn::Ident) -> Result<EventsInfo> {
    let mut capacity = None;
    let mut overflow = None;
    attr.parse_nested_meta(|meta| {
        if meta.path.is_ident("capacity") {
            capacity = Some(
                meta.value()?
                    .parse::<syn::LitInt>()?
                    .base10_parse::<usize>()?,
            );
        } else if meta.path.is_ident("overflow") {
            let value: syn::Ident = meta.value()?.parse()?;
            overflow = Some(match value.to_string().as_str() {
                "drop_newest" => syn::Ident::new("DropNewest", value.span()),
                "overwrite_oldest" => syn::Ident::new("OverwriteOldest", value.span()),
                _ => {
                    return Err(Error::new_spanned(
                        value,
                        "overflow must be drop_newest or overwrite_oldest",
                    ));
                }
            });
        } else {
            return Err(meta.error("expected capacity or overflow"));
        }
        Ok(())
    })?;
    Ok(EventsInfo {
        event_type,
        capacity: capacity.unwrap_or(8),
        overflow: overflow
            .unwrap_or_else(|| syn::Ident::new("DropNewest", proc_macro2::Span::call_site())),
    })
}

fn parse_worker_start(attr: &syn::Attribute, fallback: &syn::Ident) -> Result<syn::Ident> {
    match &attr.meta {
        Meta::Path(_) => Ok(fallback.clone()),
        Meta::List(list) => {
            if let Ok(target) = syn::parse2::<syn::Ident>(list.tokens.clone()) {
                Ok(target)
            } else {
                syn::parse2::<LitStr>(list.tokens.clone())
                    .map(|value| syn::Ident::new(&value.value(), value.span()))
                    .map_err(|_| Error::new_spanned(attr, "worker_start expects a worker name"))
            }
        }
        Meta::NameValue(_) => Err(Error::new_spanned(
            attr,
            "worker_start expects a worker name",
        )),
    }
}

fn parse_handle(
    function: &syn::ItemFn,
    state_type: Option<&Type>,
    settings_type: Option<&Type>,
) -> Result<HandleInfo> {
    let mut request = None;
    let mut request_index = 0;
    let mut state = None;
    let mut settings = None;
    let mut settings_container = false;
    for (index, argument) in function.sig.inputs.iter().enumerate() {
        let syn::FnArg::Typed(argument) = argument else {
            return Err(Error::new_spanned(
                argument,
                "#[handle] does not accept a receiver",
            ));
        };
        let last = type_last_ident(&argument.ty);
        if last.as_ref().is_some_and(|ident| ident == "Settings") {
            let mutable = match &*argument.ty {
                Type::Reference(reference) => reference.mutability.is_some(),
                _ => false,
            };
            settings = Some((index, mutable));
            settings_container = true;
        } else if let Type::Reference(reference) = &*argument.ty {
            let is_named_settings =
                matches!(&*argument.pat, syn::Pat::Ident(pattern) if pattern.ident == "settings");
            let is_typed_settings = settings_type
                .and_then(type_last_ident)
                .is_some_and(|ident| last.as_ref() == Some(&ident));
            if is_named_settings || is_typed_settings {
                settings = Some((index, reference.mutability.is_some()));
                settings_container = false;
                continue;
            }
            let is_named_state =
                matches!(&*argument.pat, syn::Pat::Ident(pattern) if pattern.ident == "state");
            let is_typed_state = state_type
                .and_then(type_last_ident)
                .is_some_and(|ident| last.as_ref() == Some(&ident));
            if is_named_state || is_typed_state {
                if state.is_some() {
                    return Err(Error::new_spanned(
                        &argument.ty,
                        "#[handle] accepts at most one state parameter",
                    ));
                }
                state = Some((index, reference.mutability.is_some()));
            } else {
                return Err(Error::new_spanned(
                    &argument.ty,
                    "#[handle] reference parameters must be the package state or Settings",
                ));
            }
        } else if request.is_none() {
            request = Some((*argument.ty).clone());
            request_index = index;
        } else {
            return Err(Error::new_spanned(
                &argument.ty,
                "#[handle] accepts exactly one request parameter by value",
            ));
        }
    }
    if request.is_none() {
        return Err(Error::new_spanned(
            &function.sig,
            "#[handle] requires exactly one request parameter by value",
        ));
    }
    let syn::ReturnType::Type(_, output) = &function.sig.output else {
        return Err(Error::new_spanned(
            &function.sig,
            "#[handle] must return a response type",
        ));
    };
    let (response, returns_option) =
        option_inner(output).map_or_else(|| ((**output).clone(), false), |inner| (inner, true));
    Ok(HandleInfo {
        function: function.sig.ident.clone(),
        request: request.unwrap_or_else(|| syn::parse_quote!(())),
        response,
        returns_option,
        state,
        settings,
        settings_container,
        request_index,
    })
}

fn parse_raw_kind(function: &syn::ItemFn) -> Result<RawKind> {
    let args: Vec<&syn::PatType> = function
        .sig
        .inputs
        .iter()
        .filter_map(|argument| match argument {
            syn::FnArg::Typed(argument) => Some(argument),
            syn::FnArg::Receiver(_) => None,
        })
        .collect();
    let first = args
        .first()
        .ok_or_else(|| Error::new_spanned(&function.sig, "#[raw_request] requires arguments"))?;
    if args.len() == 1 {
        return Ok(RawKind::Slice);
    }
    if args.len() == 3
        && type_last_ident(&first.ty).is_some_and(|ident| ident == "StatefulCallbackContext")
    {
        return Ok(RawKind::Context);
    }
    let Type::Reference(state_reference) = &*first.ty else {
        return Err(Error::new_spanned(
            &first.ty,
            "raw request state must be borrowed",
        ));
    };
    let mutable = state_reference.mutability.is_some();
    if args.len() == 2 {
        return Ok(RawKind::StateSlice { mutable });
    }
    if args.len() == 3 {
        let packet_type =
            type_last_ident(&args[1].ty).is_some_and(|ident| ident == "AppDataPacket");
        return Ok(RawKind::StateReply {
            mutable,
            packet_type,
        });
    }
    Err(Error::new_spanned(
        &function.sig,
        "unsupported #[raw_request] signature",
    ))
}

fn option_inner(ty: &Type) -> Option<Type> {
    let Type::Path(path) = ty else { return None };
    let segment = path.path.segments.last()?;
    if segment.ident != "Option" {
        return None;
    }
    let syn::PathArguments::AngleBracketed(arguments) = &segment.arguments else {
        return None;
    };
    match arguments.args.first()? {
        syn::GenericArgument::Type(inner) => Some(inner.clone()),
        _ => None,
    }
}

fn type_last_ident(ty: &Type) -> Option<syn::Ident> {
    match ty {
        Type::Path(path) => path
            .path
            .segments
            .last()
            .map(|segment| segment.ident.clone()),
        Type::Reference(reference) => type_last_ident(&reference.elem),
        _ => None,
    }
}

#[allow(clippy::too_many_lines)]
fn make_worker(
    periodic: &PeriodicInfo,
    runtime_state: &TokenStream,
    with_settings: bool,
    telemetry: Option<&syn::Ident>,
    events: Option<&EventsInfo>,
    worker_start: Option<&syn::Ident>,
    worker_start_context: bool,
) -> TokenStream {
    let worker = format_ident!("Worker_{}", periodic.function.to_string().to_uppercase());
    let function = &periodic.function;
    let interval = periodic.interval;
    let worker_start = worker_start.map(|hook| {
        if worker_start_context {
            quote!(#hook(ctx);)
        } else if with_settings {
            quote!(let _ = ctx.with_state_mut(|runtime| #hook(&mut runtime.state));)
        } else {
            quote!(let _ = ctx.with_state_mut(|state| #hook(state));)
        }
    });
    if periodic.state_only && !with_settings {
        let state_borrow = if periodic.mutable_state {
            quote!(&mut)
        } else {
            quote!(&)
        };
        let access = if periodic.mutable_state {
            quote!(with_state_mut)
        } else {
            quote!(with_state)
        };
        let state_call = quote!(let _ = ctx.#access(|state| #function(#state_borrow *state)););
        return quote! {
            #[derive(Default)]
            struct #worker;
            impl ::vescpkg_rs::FirmwareThread for #worker {
                type State = #runtime_state;
                fn run(self, ctx: &mut ::vescpkg_rs::ThreadContext<Self::State>) {
                    let firmware = ctx.firmware();
                    let threads = firmware.threads();
                    #worker_start
                    while !::vescpkg_rs::FirmwareThreads::should_terminate(&threads) {
                        #state_call
                        ::vescpkg_rs::FirmwareThreads::sleep_for(&threads, ::core::time::Duration::from_millis(::core::primitive::u64::from(#interval)));
                    }
                }
            }
        };
    }
    let mut args = Vec::new();
    for index in 0..periodic
        .state_index
        .map_or(0, |state| state + 1)
        .max(periodic.update_index.map_or(0, |update| update + 1))
        .max(periodic.signals_index.map_or(0, |signals| signals + 1))
    {
        if periodic.state_index == Some(index) {
            let field = if with_settings {
                quote!(runtime.state)
            } else {
                quote!(runtime)
            };
            args.push(if periodic.mutable_state {
                quote!(&mut #field)
            } else {
                quote!(&#field)
            });
        } else if periodic.update_index == Some(index) {
            args.push(quote!(&mut update_context));
        } else if periodic.signals_index == Some(index) {
            args.push(
                if periodic
                    .signals_type
                    .as_ref()
                    .is_some_and(|ty| matches!(ty, Type::Reference(_)))
                {
                    quote!(&signals)
                } else {
                    quote!(signals)
                },
            );
        }
    }
    let telemetry_type = telemetry.map_or_else(|| quote!(()), |ty| quote!(#ty));
    let event_value = events.map_or_else(
        || quote!(()),
        |info| {
            let ty = &info.event_type;
            let cap = info.capacity;
            quote!(::vescpkg_rs::EventQueue<#ty, #cap>)
        },
    );
    let update_setup = periodic.update_index.map(|_| {
        let settings_ref = if with_settings { quote!(&*runtime.settings) } else { quote!(&()) };
        let events_create = events.map_or_else(
            || quote!(()),
            |info| { let ty = &info.event_type; let cap = info.capacity; let overflow = &info.overflow; quote!(::vescpkg_rs::EventQueue::<#ty, #cap>::new(::vescpkg_rs::OverflowPolicy::#overflow)) },
        );
        quote!(let mut telemetry: #telemetry_type = ::core::default::Default::default(); let mut events: #event_value = #events_create; let mut update_context = ::vescpkg_rs::PackageUpdate::new(#settings_ref, &mut telemetry, &mut events, tick);)
    });
    let state_call = if periodic.state_index.is_some() {
        let access = if periodic.mutable_state {
            quote!(with_state_mut)
        } else {
            quote!(with_state)
        };
        quote!(let _ = ctx.#access(|runtime| { #update_setup #function(#(#args),*) });)
    } else if with_settings {
        quote!(let _ = ctx.with_state(|runtime| { #update_setup #function(#(#args),*) });)
    } else {
        quote!({ #update_setup #function(#(#args),*); })
    };
    let has_rich_context = periodic.update_index.is_some()
        || periodic.signals_index.is_some()
        || (periodic.state_only && with_settings);
    let rich_setup = has_rich_context.then(|| {
        let signals_setup = periodic.signals_index.and(periodic.signals_type.as_ref()).map(|ty| {
            let value_type = match ty { Type::Reference(reference) => &*reference.elem, _ => ty };
            quote!(let signals = <#value_type as ::vescpkg_rs::TypedInputs>::sample_from(&::vescpkg_rs::FirmwareInputSource::new(firmware, tick.now, presence));)
        });
        let schedule = &periodic.schedule;
        quote! {
            let presence = firmware.capabilities().presence();
            let mut clock = ::vescpkg_rs::PeriodicClock::new();
            #worker_start
            while ::vescpkg_rs::__macro_support::wait_periodic_interval(&threads, #interval) {
                let tick = ::vescpkg_rs::__macro_support::advance_periodic_clock(firmware, presence, &mut clock, ::core::time::Duration::from_millis(::core::primitive::u64::from(#interval)), ::vescpkg_rs::SchedulePolicy::#schedule);
                #signals_setup
                #state_call
            }
        }
    });
    let simple_loop = (!has_rich_context).then(|| quote! {
        #worker_start
        while !::vescpkg_rs::FirmwareThreads::should_terminate(&threads) {
            #state_call
            ::vescpkg_rs::FirmwareThreads::sleep_for(&threads, ::core::time::Duration::from_millis(::core::primitive::u64::from(#interval)));
        }
    });
    quote! {
        #[derive(Default)]
        struct #worker;
        impl ::vescpkg_rs::FirmwareThread for #worker {
            type State = #runtime_state;
            fn run(self, ctx: &mut ::vescpkg_rs::ThreadContext<Self::State>) {
                let firmware = ctx.firmware();
                let threads = firmware.threads();
                #rich_setup
                #simple_loop
            }
        }
    }
}

/// Expand a package module into SDK lifecycle and host integration items.
#[allow(clippy::too_many_lines)]
pub(crate) fn expand_package(attr: TokenStream, item: TokenStream) -> Result<TokenStream> {
    let options = parse_options(attr)?;
    let mut module: ItemMod = parse2(item)?;
    let Some((brace, items)) = module.content.take() else {
        return Err(Error::new_spanned(
            &module,
            "#[package] requires an inline module",
        ));
    };
    let module_name = module.ident.clone();
    let package_type = options
        .package_type
        .clone()
        .unwrap_or_else(|| format_ident!("Package"));
    let display_name = options
        .name
        .unwrap_or_else(|| LitStr::new(&module_name.to_string(), module_name.span()));
    let state_type_hint = items.iter().find_map(|item| match item {
        Item::Struct(item) if has_attr(&item.attrs, "state") => {
            let ident = &item.ident;
            Some(parse2::<Type>(quote!(#ident)).ok()?)
        }
        Item::Type(item) if has_attr(&item.attrs, "state") => Some((*item.ty).clone()),
        _ => None,
    });
    let settings_type_hint = items.iter().find_map(|item| match item {
        Item::Struct(item) if has_attr(&item.attrs, "settings") => {
            let ident = &item.ident;
            Some(parse2::<Type>(quote!(#ident)).ok()?)
        }
        Item::Type(item) if has_attr(&item.attrs, "settings") => {
            let ident = &item.ident;
            Some(parse2::<Type>(quote!(#ident)).ok()?)
        }
        _ => None,
    });
    let mut retained = Vec::new();
    let mut settings_ty: Option<Type> = None;
    let mut state_ty: Option<Type> = None;
    let mut state_initializer: Option<Expr> = None;
    let mut message_types = Vec::new();
    let mut request_replies = Vec::new();
    let mut raw_handler = None;
    let mut raw_kind = None;
    let mut telemetry_type: Option<syn::Ident> = None;
    let mut events_info: Option<EventsInfo> = None;
    let mut periodic = Vec::new();
    let mut handles = Vec::new();
    let mut startup_hook = None;
    let mut stop_hook: Option<StopInfo> = None;
    let mut worker_start_hooks: Vec<(syn::Ident, syn::Ident, bool)> = Vec::new();
    let mut imu_hook: Option<ImuInfo> = None;
    let mut settings_count = 0_usize;
    let mut state_count = 0_usize;
    for mut item in items {
        if let Item::Fn(function) = &mut item {
            if let Some(attr) = take_attr(&mut function.attrs, "worker_start") {
                let target = parse_worker_start(&attr, &function.sig.ident)?;
                let context = function
                    .sig
                    .inputs
                    .first()
                    .is_some_and(|argument| match argument {
                        syn::FnArg::Typed(argument) => type_last_ident(&argument.ty)
                            .is_some_and(|ident| ident == "ThreadContext"),
                        syn::FnArg::Receiver(_) => false,
                    });
                worker_start_hooks.push((target, function.sig.ident.clone(), context));
            }
            if take_attr(&mut function.attrs, "imu").is_some() {
                if imu_hook.is_some() {
                    return Err(Error::new_spanned(
                        &function.sig.ident,
                        "only one #[imu] handler is allowed",
                    ));
                }
                let first = function
                    .sig
                    .inputs
                    .first()
                    .and_then(|argument| match argument {
                        syn::FnArg::Typed(argument) => Some(&*argument.ty),
                        syn::FnArg::Receiver(_) => None,
                    });
                let context = first.is_some_and(|ty| {
                    type_last_ident(ty).is_some_and(|ident| ident == "StatefulCallbackContext")
                });
                let mutable_state = first.is_some_and(
                    |ty| matches!(ty, Type::Reference(reference) if reference.mutability.is_some()),
                );
                imu_hook = Some(ImuInfo {
                    function: function.sig.ident.clone(),
                    context,
                    mutable_state,
                });
            }
            if take_attr(&mut function.attrs, "startup").is_some()
                && startup_hook.replace(function.sig.ident.clone()).is_some()
            {
                return Err(Error::new_spanned(
                    &function.sig.ident,
                    "only one #[startup] handler is allowed",
                ));
            }
            if take_attr(&mut function.attrs, "stop").is_some() {
                let hook = StopInfo {
                    function: function.sig.ident.clone(),
                    returns_unit: matches!(function.sig.output, syn::ReturnType::Default),
                };
                if stop_hook.replace(hook).is_some() {
                    return Err(Error::new_spanned(
                        &function.sig.ident,
                        "only one #[stop] handler is allowed",
                    ));
                }
            }
            if take_attr(&mut function.attrs, "raw_request").is_some() {
                if raw_handler.replace(function.sig.ident.clone()).is_some() {
                    return Err(Error::new_spanned(
                        &function.sig.ident,
                        "only one #[raw_request] handler is allowed",
                    ));
                }
                raw_kind = Some(parse_raw_kind(function)?);
            }
            if let Some(attr) = take_attr(&mut function.attrs, "periodic") {
                periodic.push(parse_periodic(&attr, function, state_type_hint.as_ref())?);
            }
            if take_attr(&mut function.attrs, "handle").is_some() {
                handles.push(parse_handle(
                    function,
                    state_type_hint.as_ref(),
                    settings_type_hint.as_ref(),
                )?);
            }
        }
        if let Item::Type(alias) = &mut item {
            if take_attr(&mut alias.attrs, "settings").is_some() {
                settings_count += 1;
                let alias_name = &alias.ident;
                settings_ty = Some(parse2(quote!(#alias_name))?);
            }
            if let Some(attr) = take_attr(&mut alias.attrs, "state") {
                state_count += 1;
                state_ty = Some(parse_state_type(&attr, &alias.ty)?);
                state_initializer = parse_state_initializer(&attr)?;
            }
        }
        if let Item::Struct(s) = &mut item {
            if let Some(attr) = take_attr(&mut s.attrs, "settings") {
                settings_count += 1;
                let settings_name = &s.ident;
                settings_ty = Some(parse2(quote!(#settings_name))?);
                // Restore for the lowerer, which consumes and rewrites it.
                s.attrs.push(attr);
            }
            if let Some(attr) = take_attr(&mut s.attrs, "state") {
                state_count += 1;
                let state_name = &s.ident;
                let state_name_ty: Type = parse2(quote!(#state_name))?;
                state_ty = Some(parse_state_type(&attr, &state_name_ty)?);
                state_initializer = parse_state_initializer(&attr)?;
            }
            if take_attr(&mut s.attrs, "telemetry").is_some() {
                telemetry_type = Some(s.ident.clone());
                s.attrs.push(syn::parse_quote!(#[telemetry]));
            }
        }
        if let Item::Enum(e) = &mut item
            && let Some(attr) = take_attr(&mut e.attrs, "events")
        {
            if events_info.is_some() {
                return Err(Error::new_spanned(
                    &e.ident,
                    "only one #[events] enum is allowed",
                ));
            }
            events_info = Some(parse_events(&attr, e.ident.clone())?);
            e.attrs.push(syn::parse_quote!(#[events]));
        }
        match &item {
            Item::Struct(s) if has_attr(&s.attrs, "message") || has_attr(&s.attrs, "request") => {
                message_types.push(s.ident.clone());
                if let Some(attr) = s.attrs.iter().find(|attr| attr.path().is_ident("request"))
                    && let Some(reply) = parse_reply_type(attr)?
                {
                    request_replies.push((s.ident.clone(), reply));
                }
            }
            Item::Enum(e) if has_attr(&e.attrs, "message") || has_attr(&e.attrs, "request") => {
                message_types.push(e.ident.clone());
                if let Some(attr) = e.attrs.iter().find(|attr| attr.path().is_ident("request"))
                    && let Some(reply) = parse_reply_type(attr)?
                {
                    request_replies.push((e.ident.clone(), reply));
                }
            }
            _ => {}
        }
        lower_type_item(&mut item)?;
        lower_message_item(&mut item)?;
        strip_function_markers(&mut item);
        retained.push(item);
    }
    if settings_count > 1 {
        return Err(Error::new_spanned(
            &module_name,
            "only one #[settings] item is allowed",
        ));
    }
    if state_count > 1 {
        return Err(Error::new_spanned(
            &module_name,
            "only one #[state] item is allowed",
        ));
    }
    module.content = Some((brace, retained));

    let user_state = state_ty.clone().unwrap_or_else(|| syn::parse_quote!(()));
    let runtime_state = if settings_ty.is_some() {
        quote!(__VescpkgRuntimeState)
    } else {
        quote!(#user_state)
    };
    let state_init = if let Some(expression) = state_initializer.as_ref() {
        if matches!(expression, Expr::Path(_)) {
            quote!((#expression)())
        } else {
            quote!(#expression)
        }
    } else if let Some(ty) = state_ty.as_ref() {
        quote!(<#ty as ::core::default::Default>::default())
    } else {
        quote!(())
    };
    let (state_declaration, runtime_initial, custom_config, config_option) = if let Some(settings) =
        settings_ty.as_ref()
    {
        let init = state_init;
        let app_alias = (type_last_ident(&user_state)
            .as_ref()
            .is_none_or(|ident| ident != "App"))
        .then(|| {
            quote! {
                /// Public alias for this package's runtime state.
                pub type App = __VescpkgRuntimeState;
            }
        });
        (
            quote! {
                /// Runtime state combining package state and validated settings.
                pub struct __VescpkgRuntimeState {
                    /// User package state.
                    pub state: #user_state,
                    /// Validated package settings.
                    pub settings: ::vescpkg_rs::Settings<#settings>,
                }
                #app_alias
                impl __VescpkgRuntimeState {
                    /// Construct default package state and settings.
                    #[must_use]
                    pub fn new() -> Self {
                        Self { state: #init, settings: ::vescpkg_rs::Settings::default() }
                    }
                }
                impl ::core::default::Default for __VescpkgRuntimeState {
                    fn default() -> Self { Self::new() }
                }
            },
            quote!(__VescpkgRuntimeState::new()),
            quote! {
                impl ::vescpkg_rs::StatefulCustomConfigCallback<{ <#settings as ::vescpkg_rs::VescConfig>::LEN }> for #package_type {
                    type State = __VescpkgRuntimeState;
                    type Error = ::vescpkg_rs::ConfigError;
                    fn default_config() -> ::vescpkg_rs::ConfigBytes<'static, { <#settings as ::vescpkg_rs::VescConfig>::LEN }> {
                        ::vescpkg_rs::ConfigBytes::new(&<#settings as ::vescpkg_rs::VescConfig>::DEFAULT_BYTES)
                    }
                    fn current_config(state: &Self::State) -> ::vescpkg_rs::ConfigBytes<'_, { <#settings as ::vescpkg_rs::VescConfig>::LEN }> {
                        ::vescpkg_rs::ConfigBytes::new(state.settings.image())
                    }
                    fn set_config(context: &mut ::vescpkg_rs::StatefulCallbackContext<'_, Self::State>, config: ::vescpkg_rs::ConfigBytes<'_, { <#settings as ::vescpkg_rs::VescConfig>::LEN }>) -> Result<(), Self::Error> {
                        context.with_state_mut(|state| state.settings.apply_bytes(config.as_bytes()))
                    }
                    fn config_xml() -> ::vescpkg_rs::ConfigXml<'static> { ::vescpkg_rs::ConfigXml::new(<#settings as ::vescpkg_rs::VescConfig>::XML) }
                }
            },
            quote!(Some(::vescpkg_rs::run_settings_preview_cli::<#settings>)),
        )
    } else if state_ty.is_some() {
        let app_alias = type_last_ident(&user_state)
            .as_ref()
            .is_none_or(|ident| ident != "App")
            .then(|| {
                quote! {
                    /// Public alias for this package's app state.
                    pub type App = #user_state;
                }
            });
        (
            quote!(#app_alias),
            state_init,
            TokenStream::new(),
            quote!(None),
        )
    } else {
        (
            TokenStream::new(),
            quote!(()),
            TokenStream::new(),
            quote!(None),
        )
    };
    let messages = if message_types.is_empty() {
        quote!(None)
    } else {
        quote!(Some(&[#(<#message_types as ::vescpkg_rs::VescMessage>::QML_JS),*]))
    };
    let event_sink = events_info.as_ref().map(|info| {
        let event_type = &info.event_type;
        let capacity = info.capacity;
        let overflow = &info.overflow;
        quote!(
            /// Fixed-capacity event sink for this package.
            pub type __VescpkgEventSink = ::vescpkg_rs::EventQueue<#event_type, #capacity>;
            const _: ::vescpkg_rs::OverflowPolicy = ::vescpkg_rs::OverflowPolicy::#overflow;
        )
    });
    let pkg_record = package_record(display_name.value().as_str());
    let main = if options.library || options.custom_main {
        TokenStream::new()
    } else {
        quote! {
            #[cfg(all(not(target_arch = "arm"), not(test)))]
            fn main() -> ::std::process::ExitCode { #module_name::host_main() }
        }
    };
    let reply_checks = request_replies.iter().filter_map(|(request, reply)| {
        let matched = handles
            .iter()
            .find(|handler| type_last_ident(&handler.request).as_ref() == Some(request));
        matched.map(|handler| {
            let response = &handler.response;
            quote!(const _: fn(#response) -> #reply = |value| value;)
        })
    });
    let preview = config_option;
    let host_stop = stop_hook.as_ref().map(|hook| {
        let function = &hook.function;
        let state = if settings_ty.is_some() {
            quote!(&mut self.state)
        } else {
            quote!(self)
        };
        quote!(#function(#state);)
    });
    let host_routes = handles.iter().map(|handle| {
        let function = &handle.function;
        let request = &handle.request;
        let response = &handle.response;
        let argument_count = handle
            .state
            .map_or(0, |(index, _)| index + 1)
            .max(handle.settings.map_or(0, |(index, _)| index + 1))
            .max(handle.request_index + 1);
        let mut args = Vec::new();
        for index in 0..argument_count {
            if handle.state.is_some_and(|(position, _)| position == index) {
                let (_, mutable) = handle.state.unwrap_or((index, false));
                let state = if settings_ty.is_some() {
                    quote!(self.state)
                } else {
                    quote!(*self)
                };
                args.push(if mutable {
                    quote!(&mut #state)
                } else {
                    quote!(&#state)
                });
            } else if handle
                .settings
                .is_some_and(|(position, _)| position == index)
            {
                let (_, mutable) = handle.settings.unwrap_or((index, false));
                let settings = if handle.settings_container {
                    quote!(self.settings)
                } else {
                    quote!(*self.settings)
                };
                args.push(if mutable {
                    quote!(&mut #settings)
                } else {
                    quote!(&#settings)
                });
            } else {
                args.push(quote!(request));
            }
        }
        let body = if handle.returns_option {
            quote!(#function(#(#args),*))
        } else {
            quote!(Some(#function(#(#args),*)))
        };
        quote!(.on::<#request, #response>(|request| #body))
    });
    let host_on_message = if !handles.is_empty() || raw_handler.is_some() {
        let raw = raw_handler.as_ref().zip(raw_kind).map_or_else(|| quote!(let _ = router.finish();), |(handler, kind)| match kind {
            RawKind::Slice => quote! { if let Ok(false) = router.finish() { if let Some(bytes) = #handler(message) { let _ = reply.write(bytes); } } },
            RawKind::StateSlice { mutable } => {
                let state = if settings_ty.is_some() { quote!(self.state) } else { quote!(*self) };
                let call = if mutable { quote!(#handler(&mut #state, message)) } else { quote!(#handler(&#state, message)) };
                quote! { if let Ok(false) = router.finish() { if let Some(bytes) = #call { let _ = reply.write(bytes); } } }
            }
            RawKind::StateReply { mutable, packet_type } => {
                let state = if settings_ty.is_some() { quote!(self.state) } else { quote!(*self) };
                let req = if packet_type { quote!(packet) } else { quote!(message) };
                let call = if mutable { quote!(#handler(&mut #state, #req, reply)) } else { quote!(#handler(&#state, #req, reply)) };
                quote! { if let Ok(false) = router.finish() { #call; } }
            }
            RawKind::Context => quote!(let _ = router.finish();),
        });
        Some(quote! {
            fn on_message(&mut self, message: &[u8], reply: &mut ::vescpkg_rs::AppDataReply<'_>) {
                let packet = ::vescpkg_rs::AppDataPacket::from_bytes(message);
                let router = ::vescpkg_rs::MessageRouter::new(packet, reply) #(#host_routes)*;
                #raw
            }
        })
    } else {
        None
    };
    let host_app = if periodic.len() == 1 {
        let info = &periodic[0];
        let worker = &info.function;
        let interval = syn::LitInt::new(&info.interval.to_string(), proc_macro2::Span::call_site());
        let mut args = Vec::new();
        let argument_count = info
            .state_index
            .map_or(0, |index| index + 1)
            .max(info.update_index.map_or(0, |index| index + 1))
            .max(info.signals_index.map_or(0, |index| index + 1));
        for index in 0..argument_count {
            if info.state_index == Some(index) {
                let field = if settings_ty.is_some() {
                    quote!(self.state)
                } else {
                    quote!(*self)
                };
                args.push(if info.mutable_state {
                    quote!(&mut #field)
                } else {
                    quote!(&#field)
                });
            } else if info.update_index == Some(index) {
                args.push(quote!(&mut update_context));
            } else if info.signals_index == Some(index) {
                args.push(
                    if info
                        .signals_type
                        .as_ref()
                        .is_some_and(|ty| matches!(ty, Type::Reference(_)))
                    {
                        quote!(&signals)
                    } else {
                        quote!(signals)
                    },
                );
            }
        }
        let settings = if settings_ty.is_some() {
            quote!(&*self.settings)
        } else {
            quote!(&())
        };
        let telemetry = telemetry_type
            .as_ref()
            .map_or_else(|| quote!(()), |ty| quote!(#ty));
        let events_ty = events_info.as_ref().map_or_else(
            || quote!(()),
            |info| {
                let ty = &info.event_type;
                let capacity = info.capacity;
                quote!(::vescpkg_rs::EventQueue<#ty, #capacity>)
            },
        );
        let events_init = events_info.as_ref().map_or_else(
            || quote!(()),
            |info| { let ty = &info.event_type; let capacity = info.capacity; let overflow = &info.overflow; quote!(::vescpkg_rs::EventQueue::<#ty, #capacity>::new(::vescpkg_rs::OverflowPolicy::#overflow)) },
        );
        let rich_setup = (info.update_index.is_some() || info.signals_index.is_some()).then(|| {
            let signals = info.signals_index.and(info.signals_type.as_ref()).map(|ty| {
                let value_type = match ty { Type::Reference(reference) => &*reference.elem, _ => ty };
                quote!(let signals = <#value_type as ::vescpkg_rs::TypedInputs>::sample_from(&source);)
            });
            let update = info.update_index.map(|_| quote!(let mut telemetry: #telemetry = ::core::default::Default::default(); let mut events: #events_ty = #events_init; let mut update_context = ::vescpkg_rs::PackageUpdate::new(#settings, &mut telemetry, &mut events, tick);));
            quote!(let tick = ::vescpkg_rs::__macro_support::tick_from_app_clock(context.clock()); let source = ::vescpkg_rs::HostInputSource::new(tick.now, context.readings()); #signals #update)
        });
        let flush = info.update_index.map(|_| {
            let events_flush = events_info.as_ref().map(|_| quote!(events.flush_to_outputs(context.outputs());));
            quote!(::vescpkg_rs::TelemetryFlush::flush_to_outputs(&telemetry, context.outputs()); #events_flush)
        });
        let call = quote!(#worker(#(#args),*););
        let update_body = quote!(#rich_setup #call #flush);
        let configurable = settings_ty.as_ref().map(|settings| quote! {
            #[cfg(not(target_arch = "arm"))]
            impl ::vescpkg_rs::ConfigurableApp for #runtime_state {
                type Config = #settings;
                fn settings(&self) -> &::vescpkg_rs::Settings<Self::Config> { &self.settings }
                fn settings_mut(&mut self) -> &mut ::vescpkg_rs::Settings<Self::Config> { &mut self.settings }
            }
        });
        quote! {
            #[cfg(not(target_arch = "arm"))]
            impl ::vescpkg_rs::VescApp for #runtime_state {
                const UPDATE_INTERVAL_MS: u16 = if #interval < 1 { 1 } else if #interval > 1000 { 1000 } else { #interval };
                const USES_TYPED_CONTEXT: bool = true;
                fn start() -> Self { #runtime_initial }
                fn update_with_context(&mut self, context: &mut ::vescpkg_rs::AppContext<'_>) { #update_body }
                #host_on_message
                fn stop(&mut self) { #host_stop }
            }
            #configurable
        }
    } else {
        TokenStream::new()
    };
    let simulation = if periodic.len() == 1 {
        if settings_ty.is_some() {
            quote!(Some(::vescpkg_rs::run_simulation_cli_with_config::<#runtime_state>))
        } else {
            quote!(Some(::vescpkg_rs::run_simulation_cli::<#runtime_state>))
        }
    } else {
        quote!(None)
    };
    let raw_host = if periodic.len() == 1 {
        quote!(::vescpkg_rs::__macro_support::run_package_host_main::<#runtime_state>(#preview, #messages, #simulation))
    } else {
        raw_handler
            .as_ref()
            .filter(|_| matches!(raw_kind, Some(RawKind::Slice)))
            .map_or_else(
                || quote!(::std::process::ExitCode::SUCCESS),
                |handler| quote!(::vescpkg_rs::__macro_support::run_raw_request_cli(#handler)),
            )
    };
    let requires = options.requires.iter();
    let install_state = if state_ty.is_some() || settings_ty.is_some() {
        quote!(start.install_runtime_state(#runtime_initial)?)
    } else {
        quote!(start.install_stateless()?)
    };
    let call_startup = startup_hook
        .as_ref()
        .map(|handler| quote!(#handler(&mut started)?;));
    let stop_body = stop_hook.as_ref().map_or_else(
        || quote!(::vescpkg_rs::PackageStopDisposition::Drop),
        |hook| {
            let function = &hook.function;
            let state_argument = if settings_ty.is_some() {
                quote!(&mut state.state)
            } else {
                quote!(state)
            };
            if hook.returns_unit {
                quote!({ #function(#state_argument); ::vescpkg_rs::PackageStopDisposition::Drop })
            } else {
                quote!({ #function(#state_argument) })
            }
        },
    );
    let register_config = settings_ty.as_ref().map(|_| quote!(started.register_custom_config::<Self, { <#settings_ty as ::vescpkg_rs::VescConfig>::LEN }>()?;));
    let has_app_data = !handles.is_empty() || raw_handler.is_some();
    let start_is_mut = startup_hook.is_some()
        || settings_ty.is_some()
        || has_app_data
        || !periodic.is_empty()
        || imu_hook.is_some();
    let mutability = if start_is_mut {
        quote!(mut)
    } else {
        TokenStream::new()
    };
    let register_raw = has_app_data.then(|| quote!(started.register_app_data::<Self>()?;));
    let register_imu = imu_hook
        .as_ref()
        .map(|_| quote!(started.register_imu_read_callback::<Self>()?;));
    let macro_imu = imu_hook
        .as_ref()
        .map(|_| quote!(, imu_read = #package_type));
    let imu_impl = imu_hook.as_ref().map(|hook| {
        let function = &hook.function;
        let body = if hook.context {
            quote!(#function(context, sample);)
        } else {
            let argument = if hook.mutable_state {
                if settings_ty.is_some() { quote!(&mut runtime.state) } else { quote!(runtime) }
            } else if settings_ty.is_some() { quote!(&runtime.state) } else { quote!(runtime) };
            if hook.mutable_state {
                quote!(context.with_state_mut(|runtime| #function(#argument, sample));)
            } else {
                quote!(context.with_state(|runtime| #function(#argument, sample));)
            }
        };
        quote! {
            impl ::vescpkg_rs::ImuReadHandler for #package_type {
                type State = #runtime_state;
                fn read(context: &mut ::vescpkg_rs::StatefulCallbackContext<'_, Self::State>, sample: ::vescpkg_rs::ImuReadSample) { #body }
            }
        }
    });
    let macro_state = if state_ty.is_some() || settings_ty.is_some() {
        quote!(, state = #runtime_state)
    } else {
        TokenStream::new()
    };
    let macro_config = settings_ty.as_ref().map(|_| quote!(, custom_config = (#package_type, { <#settings_ty as ::vescpkg_rs::VescConfig>::LEN })));
    let macro_app_data = has_app_data.then(|| quote!(, app_data = #package_type));
    let workers: Vec<_> = periodic
        .iter()
        .map(|worker| {
            let startup = worker_start_hooks
                .iter()
                .find(|(target, _, _)| target == &worker.function);
            make_worker(
                worker,
                &runtime_state,
                settings_ty.is_some(),
                telemetry_type.as_ref(),
                events_info.as_ref(),
                startup.map(|(_, function, _)| function),
                startup.is_some_and(|(_, _, context)| *context),
            )
        })
        .collect();
    let worker_specs: Vec<_> = periodic.iter().map(|worker| {
        let worker_type = format_ident!("Worker_{}", worker.function.to_string().to_uppercase());
        let area = worker.working_area;
        let name = &worker.name;
        quote!(::vescpkg_rs::ThreadSpec::stateful::<#worker_type, #area>(::vescpkg_rs::thread_name!(#name)))
    }).collect();
    let spawn_workers = if worker_specs.is_empty() {
        TokenStream::new()
    } else {
        quote!(started.spawn_threads((#(#worker_specs,)*))?;)
    };
    let routes = handles.iter().map(|handle| {
        let function = &handle.function;
        let request = &handle.request;
        let response = &handle.response;
        let argument_count = handle
            .state
            .map_or(0, |(index, _)| index + 1)
            .max(handle.settings.map_or(0, |(index, _)| index + 1))
            .max(handle.request_index + 1);
        let mut arguments = Vec::new();
        for index in 0..argument_count {
            if handle.state.is_some_and(|(position, _)| position == index) {
                let (_, mutable) = handle.state.unwrap_or((index, false));
                let state = if settings_ty.is_some() {
                    quote!(runtime.state)
                } else {
                    quote!(runtime)
                };
                arguments.push(if mutable {
                    quote!(&mut #state)
                } else {
                    quote!(&#state)
                });
            } else if handle
                .settings
                .is_some_and(|(position, _)| position == index)
            {
                let (_, mutable) = handle.settings.unwrap_or((index, false));
                let settings = if handle.settings_container {
                    quote!(runtime.settings)
                } else {
                    quote!(*runtime.settings)
                };
                arguments.push(if mutable {
                    quote!(&mut #settings)
                } else {
                    quote!(&#settings)
                });
            } else {
                arguments.push(quote!(request));
            }
        }
        let result = if handle.returns_option {
            quote!(#function(#(#arguments),*))
        } else {
            quote!(Some(#function(#(#arguments),*)))
        };
        let body = if handle.state.is_some() || handle.settings.is_some() {
            let mutable = handle.state.is_some_and(|(_, mutable)| mutable)
                || handle.settings.is_some_and(|(_, mutable)| mutable);
            let access = if mutable {
                quote!(with_state_mut)
            } else {
                quote!(with_state)
            };
            quote!(context.#access(|runtime| #result))
        } else {
            result
        };
        quote!(.on::<#request, #response>(|request| #body))
    });
    let route_finish = raw_handler
        .as_ref()
        .zip(raw_kind)
        .map_or_else(|| quote!(let _ = router.finish();), |(handler, kind)| match kind {
            RawKind::Slice => quote! {
                if let Ok(false) = router.finish() {
                    if let Some(bytes) = #handler(packet.as_bytes()) { let _ = reply.write(bytes); }
                }
            },
            RawKind::Context => quote! {
                if let Ok(false) = router.finish() { #handler(context, packet, reply); }
            },
            RawKind::StateSlice { mutable } => {
                let lookup = if mutable {
                    quote!(context.with_state_mut(|state| #handler(state, packet.as_bytes())))
                } else {
                    quote!(context.with_state(|state| #handler(state, packet.as_bytes())))
                };
                quote! {
                    if let Ok(false) = router.finish() {
                        if let Some(bytes) = #lookup { let _ = reply.write(bytes); }
                    }
                }
            }
            RawKind::StateReply { mutable, packet_type } => {
                let request = if packet_type { quote!(packet) } else { quote!(packet.as_bytes()) };
                if mutable {
                    quote! { if let Ok(false) = router.finish() { context.with_state_mut(|state| #handler(state, #request, reply)); } }
                } else {
                    quote! { if let Ok(false) = router.finish() { context.with_state(|state| #handler(state, #request, reply)); } }
                }
            }
        });
    let direct_raw = raw_handler
        .as_ref()
        .zip(raw_kind)
        .map(|(handler, kind)| match kind {
            RawKind::Slice => quote! {
                if let Some(bytes) = #handler(packet.as_bytes()) { let _ = reply.write(bytes); }
            },
            RawKind::Context => quote!(#handler(context, packet, reply);),
            RawKind::StateSlice { mutable } => {
                let argument = if mutable {
                    if settings_ty.is_some() {
                        quote!(&mut runtime.state)
                    } else {
                        quote!(runtime)
                    }
                } else if settings_ty.is_some() {
                    quote!(&runtime.state)
                } else {
                    quote!(runtime)
                };
                let call = if mutable {
                    quote!(context.with_state_mut(|runtime| #handler(#argument, packet.as_bytes())))
                } else {
                    quote!(context.with_state(|runtime| #handler(#argument, packet.as_bytes())))
                };
                quote! { if let Some(bytes) = #call { let _ = reply.write(bytes); } }
            }
            RawKind::StateReply {
                mutable,
                packet_type,
            } => {
                let request = if packet_type {
                    quote!(packet)
                } else {
                    quote!(packet.as_bytes())
                };
                let argument = if mutable {
                    if settings_ty.is_some() {
                        quote!(&mut runtime.state)
                    } else {
                        quote!(runtime)
                    }
                } else if settings_ty.is_some() {
                    quote!(&runtime.state)
                } else {
                    quote!(runtime)
                };
                if mutable {
                    quote!(context.with_state_mut(|runtime| #handler(#argument, #request, reply));)
                } else {
                    quote!(context.with_state(|runtime| #handler(#argument, #request, reply));)
                }
            }
        });
    let routed_impl = has_app_data.then(|| {
        if handles.is_empty() {
            let body = direct_raw.unwrap_or_else(|| quote!());
            quote! {
                impl ::vescpkg_rs::AppDataHandler for #package_type {
                    type State = #runtime_state;
                    fn handle(
                        context: &mut ::vescpkg_rs::StatefulCallbackContext<'_, Self::State>,
                        packet: ::vescpkg_rs::AppDataPacket<'_>,
                        reply: &mut ::vescpkg_rs::AppDataReply<'_>,
                    ) { #body }
                }
            }
        } else {
            quote! {
                impl ::vescpkg_rs::AppDataHandler for #package_type {
                    type State = #runtime_state;
                    fn handle(
                        context: &mut ::vescpkg_rs::StatefulCallbackContext<'_, Self::State>,
                        packet: ::vescpkg_rs::AppDataPacket<'_>,
                        reply: &mut ::vescpkg_rs::AppDataReply<'_>,
                    ) {
                        let router = ::vescpkg_rs::MessageRouter::new(packet, reply) #(#routes)*;
                        #route_finish
                    }
                }
            }
        }
    });
    let telemetry_flush = if let Some(telemetry) = telemetry_type.as_ref() {
        let fields = module
            .content
            .as_ref()
            .map(|(_, items)| {
                items
                    .iter()
                    .find_map(|item| match item {
                        Item::Struct(structure) if structure.ident == *telemetry => Some(
                            structure
                                .fields
                                .iter()
                                .filter_map(|field| {
                                    let field_ident = field.ident.as_ref()?;
                                    let attr = field
                                        .attrs
                                        .iter()
                                        .find(|attribute| attribute.path().is_ident("metric"))?;
                                    Some(
                                        parse_metric_id_name(attr)
                                            .map(|(id, name)| (field_ident.clone(), id, name)),
                                    )
                                })
                                .collect::<Vec<_>>(),
                        ),
                        _ => None,
                    })
                    .unwrap_or_default()
            })
            .unwrap_or_default();
        let fields: Vec<_> = fields.into_iter().collect::<Result<Vec<_>>>()?;
        let clear = fields
            .iter()
            .map(|(field, _, _)| quote!(self.#field.clear();));
        let flush = fields.iter().map(|(field, id, name)| quote! {
            if let Some(value) = self.#field.get() {
                outputs.publish_named(#id, #name, ::vescpkg_rs::MetricValue::as_telemetry_f32(value));
            }
        });
        quote! {
            impl ::vescpkg_rs::TelemetryFlush for #telemetry {
                fn clear(&mut self) { #(#clear)* }
                fn flush_to_outputs(&self, outputs: &mut ::vescpkg_rs::AppOutputs) { #(#flush)* }
            }
        }
    } else {
        TokenStream::new()
    };
    let generated = quote! {
        #state_declaration
        #pkg_record
        #(#reply_checks)*
        #custom_config
        #telemetry_flush
        #event_sink
        #(#workers)*
        #host_app
        /// Generated package lifecycle type.
        pub struct #package_type;
        #routed_impl
        #imu_impl
        /// Process host package tooling commands.
        #[cfg(not(target_arch = "arm"))]
        pub fn run_tooling_cli() -> Result<bool, ::std::string::String> {
            ::vescpkg_rs::__macro_support::run_package_tooling_cli(#preview, #messages, #simulation)
        }
        /// Run this package's host command line entrypoint.
        #[cfg(not(target_arch = "arm"))]
        pub fn host_main() -> ::std::process::ExitCode {
            #raw_host
        }
        impl ::vescpkg_rs::VescPackage for #package_type {
            type State = #runtime_state;
            fn start(start: ::vescpkg_rs::PackageStart<'_>) -> ::vescpkg_rs::PackageStartResult<'_, Self::State> {
                #(let _ = start.firmware().capabilities().#requires()?;)*
                let #mutability started = #install_state;
                #call_startup
                #register_config
                #register_raw
                #register_imu
                #spawn_workers
                Ok(started)
            }
            fn stop(state: &mut Self::State) -> ::vescpkg_rs::PackageStopDisposition {
                #stop_body
            }
        }
        ::vescpkg_rs::vesc_package!(#package_type #macro_state #macro_config #macro_app_data #macro_imu, library);
    };
    if let Some((_, module_items)) = &mut module.content {
        module_items.push(Item::Verbatim(generated));
    }
    Ok(quote! {
        #module
        #main
    })
}

fn strip_function_markers(item: &mut Item) {
    if let Item::Fn(function) = item {
        function.attrs.retain(|attr| {
            ![
                "state",
                "startup",
                "stop",
                "worker_start",
                "periodic",
                "imu",
                "raw_request",
                "handle",
            ]
            .iter()
            .any(|name| attr.path().is_ident(name))
        });
    }
}

fn parse_state_type(attr: &syn::Attribute, ty: &Type) -> Result<Type> {
    let _ = parse_state_initializer(attr)?;
    Ok(ty.clone())
}

fn parse_state_initializer(attr: &syn::Attribute) -> Result<Option<Expr>> {
    let mut found = None;
    if let Meta::List(list) = &attr.meta {
        let parser = syn::meta::parser(|meta| {
            if meta.path.is_ident("init") {
                let expression: Expr = meta.value()?.parse()?;
                found = Some(expression);
                Ok(())
            } else {
                Err(meta.error("expected init = expression"))
            }
        });
        syn::parse::Parser::parse2(parser, list.tokens.clone())?;
    }
    Ok(found)
}

fn parse_reply_type(attr: &syn::Attribute) -> Result<Option<Type>> {
    let mut reply = None;
    attr.parse_nested_meta(|meta| {
        if meta.path.is_ident("reply") {
            reply = Some(meta.value()?.parse()?);
            Ok(())
        } else if meta.path.is_ident("id") {
            let _: syn::LitInt = meta.value()?.parse()?;
            Ok(())
        } else {
            Err(meta.error("expected id or reply"))
        }
    })?;
    Ok(reply)
}

fn package_record(name: &str) -> TokenStream {
    use vescpkg_schema::contract::{ContractRecordKind, PackageContract};
    let bytes = vescpkg_schema::contract::encode_contract_record(
        ContractRecordKind::Package,
        &PackageContract {
            package_name: Some(name.into()),
            ..Default::default()
        },
    )
    .expect("package contract serializes");
    let asm = vescpkg_schema::contract::format_asm_bytes(&bytes);
    let asm = LitStr::new(&asm, proc_macro2::Span::call_site());
    quote!(::vescpkg_rs::__vescpkg_contract_record!(#asm);)
}

#[cfg(test)]
mod tests {
    use super::expand_package;
    use quote::quote;

    #[test]
    fn rejects_non_inline_module() {
        assert!(
            expand_package(
                quote!(),
                quote!(
                    mod external;
                )
            )
            .is_err()
        );
    }

    #[test]
    fn rejects_duplicate_state() {
        let input = quote!(
            mod app {
                #[state]
                struct A;
                #[state]
                struct B;
            }
        );
        assert!(expand_package(quote!(library), input).is_err());
    }

    #[test]
    fn rejects_unknown_option() {
        assert!(
            expand_package(
                quote!(mystery),
                quote!(
                    mod app {}
                )
            )
            .is_err()
        );
    }

    #[test]
    fn raw_responder_has_only_module_and_outer_entrypoint() {
        let expanded = expand_package(
            quote!(),
            quote!(
                mod app {
                    #[raw_request]
                    fn raw(_: &[u8]) -> Option<&[u8]> {
                        None
                    }
                }
            ),
        )
        .unwrap()
        .to_string();
        assert!(
            expanded.contains("ContractRecordKind")
                || expanded.contains("__vescpkg_contract_record")
        );
        assert!(expanded.contains("fn main"));
        assert!(!expanded.contains("spawn_threads"));
        assert!(!expanded.contains("FirmwareThread"));
        assert!(!expanded.contains("StatefulCustomConfigCallback"));
    }

    #[test]
    fn rejects_periodic_handler_without_period() {
        let input = quote!(
            mod app {
                #[periodic]
                fn update(state: &mut State) {}
            }
        );
        assert!(expand_package(quote!(library), input).is_err());
    }

    #[test]
    fn full_dashboard_shape_emits_shared_package_facilities() {
        let input = quote! {
            mod dashboard {
                #[choice]
                #[repr(u8)]
                enum Mode { #[label("Off")] #[default] Off = 0 }
                #[settings(preview = true)]
                struct Preferences { #[setting(label = "Gain", default = 1)] gain: u8 }
                #[telemetry]
                #[derive(Default)]
                struct Live { #[metric(id = 1, name = "speed")] speed: f32 }
                #[events(capacity = 8, overflow = drop_newest)]
                enum Alert { #[event(id = 1)] Fault }
                #[request(id = 0x4101, reply = StatusReply)]
                struct GetStatus { #[field] code: u8 }
                #[message(id = 0x4102)]
                struct StatusReply { #[field] code: u8 }
                #[state]
                struct DashboardState { count: u32 }
                #[handle]
                fn status(request: GetStatus) -> Option<StatusReply> { None }
                #[periodic(ms = 50)]
                fn update(state: &mut DashboardState) { state.count += 1; }
            }
        };
        let expanded = expand_package(quote!(library), input).unwrap().to_string();
        for marker in [
            "MessageRouter",
            "fn (StatusReply) -> StatusReply",
            "TelemetryFlush",
            "StatefulCustomConfigCallback",
            "VescApp",
            "ConfigurableApp",
            "run_tooling_cli",
            "spawn_threads",
        ] {
            assert!(expanded.contains(marker), "missing {marker}");
        }
    }
}
