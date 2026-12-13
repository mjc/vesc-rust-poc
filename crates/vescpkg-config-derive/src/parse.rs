use super::{Field, Kind};
use syn::{Error, Expr, ExprLit, Lit, Result, Type, UnOp, spanned::Spanned};

fn number(expr: &Expr) -> Result<String> {
    let (sign, literal) = match expr {
        Expr::Unary(unary) if matches!(unary.op, UnOp::Neg(_)) => ("-", &*unary.expr),
        _ => ("", expr),
    };
    if let Expr::Lit(ExprLit { lit, .. }) = literal {
        let digits = match lit {
            Lit::Int(n) if n.suffix().is_empty() => n.base10_digits(),
            Lit::Float(n) if n.suffix().is_empty() => n.base10_digits(),
            _ => return Err(Error::new_spanned(expr, "expected an unsuffixed number")),
        };
        return Ok(format!("{sign}{digits}"));
    }
    Err(Error::new_spanned(expr, "expected a numeric literal"))
}

fn bounded<T: std::str::FromStr + PartialOrd + ToString>(
    [default, min, max]: [&Expr; 3],
    valid: impl Fn(&T) -> bool,
) -> Result<[String; 3]> {
    let parse = |expr: &Expr| {
        number(expr)?
            .parse::<T>()
            .ok()
            .filter(&valid)
            .ok_or_else(|| {
                Error::new_spanned(expr, "value cannot be represented by this VESC field")
            })
    };
    let lower = parse(min)?;
    let upper = parse(max)?;
    let value = parse(default)?;
    if lower > upper {
        return Err(Error::new_spanned(max, "max must be at least min"));
    }
    if value < lower || value > upper {
        return Err(Error::new_spanned(
            default,
            "default must be within min and max",
        ));
    }
    Ok([value.to_string(), lower.to_string(), upper.to_string()])
}

impl Field {
    pub(super) fn parse(field: &syn::Field) -> Result<Self> {
        let ident = field
            .ident
            .as_ref()
            .ok_or_else(|| Error::new(field.span(), "expected a named field"))?;
        let name = ident.to_string();
        if !name.starts_with(|c: char| c.is_ascii_alphabetic() || c == '_')
            || !name.chars().all(|c| c.is_ascii_alphanumeric() || c == '_')
        {
            return Err(Error::new(
                ident.span(),
                "use an ASCII identifier for the VESC parameter name",
            ));
        }
        let kind = match &field.ty {
            Type::Path(t) if t.path.is_ident("bool") => Kind::Bool,
            Type::Path(t) if t.path.is_ident("u8") => Kind::U8,
            Type::Path(t) if t.path.is_ident("u16") => Kind::U16,
            Type::Path(t) if t.path.is_ident("i32") => Kind::I32,
            Type::Path(t) if t.path.is_ident("f32") => Kind::F32,
            ty => return Err(Error::new_spanned(ty, "expected bool, u8, u16, i32 or f32")),
        };
        let (mut default, mut min, mut max) = (None, None, None);
        let (mut label, mut unit) = (None, None);
        for attr in field.attrs.iter().filter(|a| a.path().is_ident("vesc")) {
            attr.parse_nested_meta(|meta| {
                if meta.path.is_ident("label") || meta.path.is_ident("unit") {
                    let slot = if meta.path.is_ident("label") {
                        &mut label
                    } else {
                        &mut unit
                    };
                    let text = meta.value()?.parse::<syn::LitStr>()?.value();
                    if text.chars().any(char::is_control) {
                        return Err(
                            meta.error("control characters are not allowed in XML labels or units")
                        );
                    }
                    if slot.replace(text).is_some() {
                        return Err(meta.error("duplicate setting attribute"));
                    }
                } else {
                    let slot = if meta.path.is_ident("default") {
                        &mut default
                    } else if meta.path.is_ident("min") {
                        &mut min
                    } else if meta.path.is_ident("max") {
                        &mut max
                    } else {
                        return Err(meta.error("expected default, min, max, label or unit"));
                    };
                    if slot.replace(meta.value()?.parse::<Expr>()?).is_some() {
                        return Err(meta.error("duplicate setting attribute"));
                    }
                }
                Ok(())
            })?;
        }
        let default =
            default.ok_or_else(|| Error::new(ident.span(), "missing #[vesc(default = ...)]"))?;
        let [default, min, max] = if kind == Kind::Bool {
            if min.is_some() || max.is_some() {
                return Err(Error::new(ident.span(), "bool has no min or max"));
            }
            let Expr::Lit(ExprLit {
                lit: Lit::Bool(value),
                ..
            }) = default
            else {
                return Err(Error::new_spanned(default, "expected true or false"));
            };
            [u8::from(value.value).to_string(), "0".into(), "1".into()]
        } else {
            let missing = || Error::new(ident.span(), "numeric settings require min and max");
            let values = [
                &default,
                min.as_ref().ok_or_else(missing)?,
                max.as_ref().ok_or_else(missing)?,
            ];
            match kind {
                Kind::U8 => bounded::<u8>(values, |_| true)?,
                Kind::U16 => bounded::<u16>(values, |_| true)?,
                Kind::I32 => bounded::<i32>(values, |_| true)?,
                Kind::F32 => bounded::<f32>(values, |v| {
                    v.is_finite() && (v.to_bits() == 0 || v.abs() >= 1.5e-38)
                })?,
                Kind::Bool => unreachable!(),
            }
        };
        Ok(Self {
            label: label.unwrap_or_else(|| name.replace('_', " ")),
            name,
            kind,
            default,
            min,
            max,
            unit: unit.unwrap_or_default(),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use syn::parse_quote;

    #[test]
    fn invalid_declarations_have_field_specific_diagnostics() {
        let cases: [(syn::Field, &str); 9] = [
            (parse_quote!(a: u16), "missing"),
            (
                parse_quote!(#[vesc(default = -0.0, min = -1, max = 1)] a: f32),
                "represented",
            ),
            (parse_quote!(#[vesc(default = 3)] a: bool), "true or false"),
            (
                parse_quote!(#[vesc(default = 2, min = 1)] a: u8),
                "min and max",
            ),
            (
                parse_quote!(#[vesc(default = 2, min = 1, max = 1)] a: u8),
                "within",
            ),
            (
                parse_quote!(#[vesc(default = 0, min = -1, max = 2)] a: u16),
                "represented",
            ),
            (
                parse_quote!(#[vesc(default = 1, min = 2, max = 1)] a: i32),
                "at least",
            ),
            (
                parse_quote!(#[vesc(default = 2, min = 1, max = 1e60)] a: f32),
                "represented",
            ),
            (
                parse_quote!(#[vesc(default = true, default = false)] a: bool),
                "duplicate",
            ),
        ];
        for (field, expected) in cases {
            assert!(
                Field::parse(&field)
                    .err()
                    .unwrap()
                    .to_string()
                    .contains(expected)
            );
        }
    }
}
