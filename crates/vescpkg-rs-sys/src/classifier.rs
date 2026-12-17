//! Bindgen `vesc_c_if` slot classifier shared between `build.rs` and unit tests.

use ::std::collections::HashSet;
use ::std::string::{String, ToString};
use ::std::vec::Vec;

use quote::ToTokens;
use syn::{Fields, GenericArgument, Item, PathArguments, Type};

#[derive(Clone, Copy)]
pub(crate) enum SlotKind {
    Function,
    Scalar,
}

impl SlotKind {
    #[allow(
        dead_code,
        reason = "build.rs consumes is_function while lib tests exercise SlotKind"
    )]
    pub(crate) const fn is_function(self) -> bool {
        match self {
            Self::Function => true,
            Self::Scalar => false,
        }
    }
}

#[allow(
    dead_code,
    reason = "build.rs consumes every field while lib tests only inspect SlotKind"
)]
pub(crate) struct SlotDeclaration {
    pub(crate) c_name: String,
    pub(crate) index: usize,
    pub(crate) kind: SlotKind,
    pub(crate) signature: String,
    pub(crate) line: usize,
}

pub(crate) fn slots_from_bindings(bindings: &str) -> Vec<SlotDeclaration> {
    let file = syn::parse_file(bindings).expect("parse generated VESC Rust bindings");
    let function_aliases = function_aliases(&file);
    let table = file
        .items
        .into_iter()
        .find_map(|item| match item {
            Item::Struct(item) if item.ident == "vesc_c_if" => Some(item),
            _ => None,
        })
        .expect("bindgen must generate vesc_c_if");
    let Fields::Named(fields) = table.fields else {
        panic!("bindgen vesc_c_if must have named fields");
    };

    fields
        .named
        .into_iter()
        .enumerate()
        .map(|(index, field)| SlotDeclaration {
            c_name: field.ident.expect("named VESC_IF field").to_string(),
            index,
            kind: if is_function_type(&field.ty, &function_aliases) {
                SlotKind::Function
            } else {
                SlotKind::Scalar
            },
            signature: field.ty.to_token_stream().to_string(),
            line: 0,
        })
        .collect()
}

fn function_aliases(file: &syn::File) -> HashSet<String> {
    let aliases = file
        .items
        .iter()
        .filter_map(|item| match item {
            Item::Type(item) => Some((item.ident.to_string(), &item.ty)),
            _ => None,
        })
        .collect::<Vec<_>>();
    let mut functions = HashSet::new();

    loop {
        let previous_len = functions.len();
        for (name, ty) in &aliases {
            if is_function_type(ty, &functions) {
                functions.insert(name.clone());
            }
        }
        if functions.len() == previous_len {
            return functions;
        }
    }
}

fn is_function_type(ty: &Type, function_aliases: &HashSet<String>) -> bool {
    match ty {
        Type::FnPtr(_) => true,
        Type::Paren(paren) => is_function_type(&paren.elem, function_aliases),
        Type::Path(path) => path.path.segments.last().is_some_and(|segment| {
            if function_aliases.contains(&segment.ident.to_string()) {
                return true;
            }
            if segment.ident != "Option" {
                return false;
            }
            let PathArguments::AngleBracketed(arguments) = &segment.arguments else {
                return false;
            };
            arguments.args.iter().any(|argument| match argument {
                GenericArgument::Type(inner) => is_function_type(inner, function_aliases),
                _ => false,
            })
        }),
        _ => false,
    }
}

#[cfg(test)]
mod tests {
    use super::slots_from_bindings;

    #[test]
    fn verify_function_classifier() {
        let fixture = r#"
            pub type ScalarOption = Option<u32>;
            pub type Callback = Option<unsafe extern "C" fn()>;
            pub type CallbackAlias = Callback;
            pub struct vesc_c_if {
                pub scalar: ScalarOption,
                pub callback: CallbackAlias,
                pub direct: Option<unsafe extern "C" fn()>,
            }
        "#;
        let slots = slots_from_bindings(fixture);
        assert_eq!(slots.len(), 3, "classifier fixture must cover every field");
        assert!(!slots[0].kind.is_function());
        assert!(slots[1].kind.is_function());
        assert!(slots[2].kind.is_function());
    }
}
