use proc_macro2::{Literal, Span, TokenStream};
use quote::quote;
use syn::parse::ParseStream;
use syn::spanned::Spanned;
use syn::{Expr, ExprArray, ExprLit, Ident, Lit, Path, Result, Token, Type};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Endian {
    Big,
    Little,
}

impl Endian {
    pub(crate) fn parse_lit(lit: &syn::LitStr) -> Result<Self> {
        match lit.value().as_str() {
            "be" | "big" => Ok(Self::Big),
            "le" | "little" => Ok(Self::Little),
            other => Err(syn::Error::new(
                lit.span(),
                format!("unsupported endianness `{other}`; expected \"be\" or \"le\""),
            )),
        }
    }

    pub(crate) fn to_bytes_method(self) -> Ident {
        match self {
            Self::Big => Ident::new("to_be_bytes", Span::mixed_site()),
            Self::Little => Ident::new("to_le_bytes", Span::mixed_site()),
        }
    }

    pub(crate) fn decode_bytes_method(self) -> Ident {
        match self {
            Self::Big => Ident::new("from_be_bytes", Span::mixed_site()),
            Self::Little => Ident::new("from_le_bytes", Span::mixed_site()),
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum WirePrim {
    Bool,
    U8,
    I8,
    U16,
    I16,
    U32,
    I32,
    F32,
}

impl WirePrim {
    pub(crate) fn from_ident(ident: &Ident) -> Option<Self> {
        match ident.to_string().as_str() {
            "bool" => Some(Self::Bool),
            "u8" => Some(Self::U8),
            "i8" => Some(Self::I8),
            "u16" => Some(Self::U16),
            "i16" => Some(Self::I16),
            "u32" => Some(Self::U32),
            "i32" => Some(Self::I32),
            "f32" => Some(Self::F32),
            _ => None,
        }
    }

    pub(crate) fn from_type(ty: &Type) -> Option<Self> {
        let Type::Path(path) = ty else {
            return None;
        };
        if path.qself.is_some() {
            return None;
        }
        path.path.get_ident().and_then(Self::from_ident)
    }

    pub(crate) const fn byte_len(self) -> usize {
        match self {
            Self::Bool | Self::U8 | Self::I8 => 1,
            Self::U16 | Self::I16 => 2,
            Self::U32 | Self::I32 | Self::F32 => 4,
        }
    }

    pub(crate) const fn is_scaled_int(self) -> bool {
        match self {
            Self::Bool | Self::F32 => false,
            Self::U8 | Self::I8 | Self::U16 | Self::I16 | Self::U32 | Self::I32 => true,
        }
    }

    pub(crate) fn rust_type(self) -> TokenStream {
        match self {
            Self::Bool => quote!(bool),
            Self::U8 => quote!(u8),
            Self::I8 => quote!(i8),
            Self::U16 => quote!(u16),
            Self::I16 => quote!(i16),
            Self::U32 => quote!(u32),
            Self::I32 => quote!(i32),
            Self::F32 => quote!(f32),
        }
    }

    pub(crate) fn to_bytes_expr(self, val: &TokenStream, endian: Endian) -> TokenStream {
        let method = endian.to_bytes_method();
        match self {
            Self::Bool => quote!([u8::from(#val)]),
            Self::U8 => quote!([#val]),
            Self::I8 => quote!(i8::#method(#val)),
            Self::U16 => quote!(u16::#method(#val)),
            Self::I16 => quote!(i16::#method(#val)),
            Self::U32 => quote!(u32::#method(#val)),
            Self::I32 => quote!(i32::#method(#val)),
            Self::F32 => quote!(f32::#method(#val)),
        }
    }

    pub(crate) fn decode_bytes_expr(self, head: &Ident, endian: Endian) -> TokenStream {
        let method = endian.decode_bytes_method();
        match self {
            Self::Bool => quote!({
                let [__vesc_byte] = *#head;
                match __vesc_byte {
                    0 => false,
                    1 => true,
                    _ => return ::core::option::Option::None,
                }
            }),
            Self::U8 => quote!({
                let [__vesc_byte] = *#head;
                __vesc_byte
            }),
            Self::I8 => quote!(i8::#method(*#head)),
            Self::U16 => quote!(u16::#method(*#head)),
            Self::I16 => quote!(i16::#method(*#head)),
            Self::U32 => quote!(u32::#method(*#head)),
            Self::I32 => quote!(i32::#method(*#head)),
            Self::F32 => quote!(f32::#method(*#head)),
        }
    }

    pub(crate) fn f32_to_scaled_int(self, crate_path: &Path, val: &TokenStream) -> TokenStream {
        match self {
            Self::U8 => quote!(#crate_path::__wire_support::saturating_round_f32_to_u8(#val)),
            Self::I8 => quote!(#crate_path::__wire_support::saturating_round_f32_to_i8(#val)),
            Self::U16 => quote!(#crate_path::__wire_support::saturating_round_f32_to_u16(#val)),
            Self::I16 => quote!(#crate_path::__wire_support::saturating_round_f32_to_i16(#val)),
            Self::U32 => quote!(#crate_path::__wire_support::saturating_round_f32_to_u32(#val)),
            Self::I32 => quote!(#crate_path::__wire_support::saturating_round_f32_to_i32(#val)),
            Self::Bool | Self::F32 => unreachable!("validated scaled integer wire type"),
        }
    }

    pub(crate) fn scaled_int_to_f32(self, crate_path: &Path, raw: &TokenStream) -> TokenStream {
        match self {
            Self::U8 | Self::I8 | Self::U16 | Self::I16 => quote!(f32::from(#raw)),
            Self::U32 => quote!(#crate_path::__wire_support::u32_to_f32(#raw)),
            Self::I32 => quote!(#crate_path::__wire_support::i32_to_f32(#raw)),
            Self::Bool | Self::F32 => unreachable!("validated scaled integer wire type"),
        }
    }
}

pub(crate) fn parse_byte_array_len(ty: &Type) -> Option<&Expr> {
    let Type::Array(arr) = ty else {
        return None;
    };
    if WirePrim::from_type(&arr.elem) == Some(WirePrim::U8) {
        Some(&arr.len)
    } else {
        None
    }
}

pub(crate) fn is_wire_byte_type(ty: &Type) -> bool {
    let Type::Path(path) = ty else {
        return false;
    };
    if path.qself.is_some() {
        return false;
    }
    path.path
        .segments
        .last()
        .is_some_and(|seg| seg.ident == "WireByte" && seg.arguments.is_empty())
}

pub(crate) fn default_crate_path() -> Path {
    syn::parse_quote!(::vescpkg_rs)
}

pub(crate) fn default_protocol_crate_path() -> Path {
    syn::parse_quote!(::vesc_protocol)
}

#[derive(Clone)]
pub(crate) struct ParsedF32 {
    pub(crate) tokens: TokenStream,
    pub(crate) needs_const_check: bool,
}

pub(crate) fn scale_const_assert(scale: &ParsedF32) -> Option<TokenStream> {
    if !scale.needs_const_check {
        return None;
    }
    let scale_tokens = &scale.tokens;
    let scale_const = Ident::new("__VESCPKG_SCALE", Span::mixed_site());
    Some(quote! {
        {
            let #scale_const: f32 = (#scale_tokens);
            assert!(
                #scale_const.is_finite() && #scale_const > 0.0_f32,
                "scale must be finite and positive"
            );
        }
    })
}

pub(crate) fn offset_const_assert(offset: &ParsedF32) -> Option<TokenStream> {
    if !offset.needs_const_check {
        return None;
    }
    let offset_tokens = &offset.tokens;
    let offset_const = Ident::new("__VESCPKG_OFFSET", Span::mixed_site());
    Some(quote! {
        {
            let #offset_const: f32 = (#offset_tokens);
            assert!(#offset_const.is_finite(), "offset must be finite");
        }
    })
}

pub(crate) fn parse_f32_expr(input: ParseStream<'_>, positive_only: bool) -> Result<ParsedF32> {
    let expr: Expr = input.parse()?;
    let span = expr.span();
    match &expr {
        Expr::Lit(ExprLit {
            lit: Lit::Float(lit),
            ..
        }) => {
            let value: f32 = lit.base10_parse()?;
            if !value.is_finite() || (positive_only && value <= 0.0) {
                let msg = if positive_only {
                    "scale must be a finite positive f32 literal"
                } else {
                    "offset must be a finite f32 literal"
                };
                return Err(syn::Error::new(span, msg));
            }
            let typed = Literal::f32_suffixed(value);
            Ok(ParsedF32 {
                tokens: quote!(#typed),
                needs_const_check: false,
            })
        }
        Expr::Lit(ExprLit {
            lit: Lit::Int(lit), ..
        }) => {
            let value_u64: u64 = lit.base10_parse()?;
            if positive_only && value_u64 == 0 {
                return Err(syn::Error::new(span, "scale must be positive"));
            }
            #[allow(clippy::cast_precision_loss)]
            let value = value_u64 as f32;
            let typed = Literal::f32_suffixed(value);
            Ok(ParsedF32 {
                tokens: quote!(#typed),
                needs_const_check: false,
            })
        }
        Expr::Unary(syn::ExprUnary {
            op: syn::UnOp::Neg(_),
            expr,
            ..
        }) => match expr.as_ref() {
            Expr::Lit(ExprLit {
                lit: Lit::Float(lit),
                ..
            }) => {
                if positive_only {
                    return Err(syn::Error::new(span, "scale must be positive"));
                }
                let value: f32 = lit.base10_parse()?;
                if !value.is_finite() {
                    return Err(syn::Error::new(span, "offset must be a finite f32 literal"));
                }
                let typed = Literal::f32_suffixed(-value);
                Ok(ParsedF32 {
                    tokens: quote!(#typed),
                    needs_const_check: false,
                })
            }
            Expr::Lit(ExprLit {
                lit: Lit::Int(lit), ..
            }) => {
                if positive_only {
                    return Err(syn::Error::new(span, "scale must be positive"));
                }
                let value_u64: u64 = lit.base10_parse()?;
                #[allow(clippy::cast_precision_loss)]
                let value = -(value_u64 as f32);
                let typed = Literal::f32_suffixed(value);
                Ok(ParsedF32 {
                    tokens: quote!(#typed),
                    needs_const_check: false,
                })
            }
            _ => Ok(ParsedF32 {
                tokens: quote!(#expr),
                needs_const_check: true,
            }),
        },
        _ => Ok(ParsedF32 {
            tokens: quote!(#expr),
            needs_const_check: true,
        }),
    }
}

pub(crate) fn parse_byte_array_expr(input: ParseStream<'_>) -> Result<Vec<Expr>> {
    let arr: ExprArray = input.parse()?;
    Ok(arr.elems.into_iter().collect())
}

pub(crate) fn parse_wire_prim_after_eq(input: ParseStream<'_>) -> Result<WirePrim> {
    let _eq: Token![=] = input.parse()?;
    let ident: Ident = input.parse()?;
    WirePrim::from_ident(&ident).ok_or_else(|| {
        syn::Error::new(
            ident.span(),
            format!(
                "unsupported wire type `{ident}`; expected bool, u8, i8, u16, i16, u32, i32, or f32"
            ),
        )
    })
}

pub(crate) fn upper_field_const_ident(field: &Ident) -> Ident {
    let raw = field.to_string();
    let stripped = raw.strip_prefix("r#").unwrap_or(&raw);
    let upper = format!("{}_FIELD", stripped.to_ascii_uppercase());
    Ident::new(&upper, field.span())
}

pub(crate) fn literal_usize(expr: &Expr) -> Option<usize> {
    if let Expr::Lit(ExprLit {
        lit: Lit::Int(lit), ..
    }) = expr
    {
        lit.base10_parse::<usize>().ok()
    } else {
        None
    }
}

#[cfg(test)]
mod tests {
    use syn::parse::Parser;

    use super::parse_f32_expr;

    #[test]
    fn overflowing_negative_offset_returns_error_instead_of_panicking() {
        let res =
            (|input: syn::parse::ParseStream<'_>| parse_f32_expr(input, false)).parse_str("-1e100");
        assert!(res.is_err());
    }

    #[test]
    fn finite_negative_offset_and_const_scale_parse_as_expected() {
        let neg = (|input: syn::parse::ParseStream<'_>| parse_f32_expr(input, false))
            .parse_str("-12.5")
            .expect("finite negative offset");
        assert!(!neg.needs_const_check);
        assert_eq!(neg.tokens.to_string().replace(' ', ""), "-12.5f32");

        let const_scale = (|input: syn::parse::ParseStream<'_>| parse_f32_expr(input, true))
            .parse_str("TEN")
            .expect("const scale expression");
        assert!(const_scale.needs_const_check);
        assert_eq!(const_scale.tokens.to_string(), "TEN");

        assert!(
            (|input: syn::parse::ParseStream<'_>| parse_f32_expr(input, true))
                .parse_str("0.0")
                .is_err()
        );
        assert!(
            (|input: syn::parse::ParseStream<'_>| parse_f32_expr(input, true))
                .parse_str("-5.0")
                .is_err()
        );
    }
}
