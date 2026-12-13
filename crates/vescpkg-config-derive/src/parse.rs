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
    #[allow(
        clippy::too_many_lines,
        reason = "keeps typed and numeric field validation in one ordered diagnostic path"
    )]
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
        let attrs = parse_attributes(field)?;
        let unit_type = unit_mapping(&field.ty);
        let kind = if attrs.typed_choice {
            if attrs.choices.is_none() {
                return Err(Error::new(
                    ident.span(),
                    "typed choices require a choices mapping",
                ));
            }
            if attrs.min.is_some() || attrs.max.is_some() {
                return Err(Error::new(
                    ident.span(),
                    "typed choices derive bounds from the choice mapping",
                ));
            }
            if !matches!(&field.ty, Type::Path(path) if path.qself.is_none() && !path.path.is_ident("u8"))
            {
                return Err(Error::new_spanned(
                    &field.ty,
                    "#[vesc(choice)] requires a named Rust enum type",
                ));
            }
            Kind::U8
        } else if unit_type.is_some() {
            Kind::F32
        } else {
            parse_kind(&field.ty)?
        };
        if attrs.step.is_some() && !matches!(kind, Kind::U8 | Kind::U16 | Kind::I32 | Kind::F32) {
            return Err(Error::new(ident.span(), "step requires a numeric field"));
        }
        if attrs.decimals.is_some() && kind != Kind::F32 {
            return Err(Error::new(ident.span(), "decimals requires a float field"));
        }
        let default_expr = attrs
            .default
            .ok_or_else(|| Error::new(ident.span(), "missing #[vesc(default = ...)]"))?;
        let choices = attrs
            .choices
            .as_deref()
            .map(|choices| parse_choices(choices, ident.span()))
            .transpose()?
            .unwrap_or_default();
        let (min_expr, max_expr) = if attrs.typed_choice {
            let max = syn::parse_str::<Expr>(&choices.len().saturating_sub(1).to_string())?;
            (Some(syn::parse_quote!(0)), Some(max))
        } else {
            (attrs.min.clone(), attrs.max.clone())
        };
        let [default, min, max] = parse_bounds(
            kind,
            &default_expr,
            min_expr.as_ref(),
            max_expr.as_ref(),
            ident.span(),
        )?;
        let scaled_f32 = kind == Kind::F32 && attrs.scale.is_some();
        let scale = attrs.scale.unwrap_or_else(|| "1".to_owned());
        let scale_value = scale
            .parse::<f32>()
            .ok()
            .filter(|value| value.is_finite() && *value > 0.0)
            .ok_or_else(|| Error::new(ident.span(), "scale must be a positive finite number"))?;
        if scaled_f32 {
            validate_scaled_f32(&[&default, &min, &max], scale_value, ident.span())?;
        }
        if !choices.is_empty() && kind != Kind::U8 {
            return Err(Error::new(ident.span(), "enum choices require a u8 field"));
        }
        if attrs.typed_choice && choices.is_empty() {
            return Err(Error::new(
                ident.span(),
                "typed choice mappings cannot be empty",
            ));
        }
        validate_choices(&choices, &min, &max, ident.span())?;
        if !choices.is_empty()
            && !choices
                .iter()
                .any(|(value, _)| value.to_string() == default)
        {
            return Err(Error::new(
                ident.span(),
                "default must be one of the declared choices",
            ));
        }
        Ok(Self {
            label: attrs.label.unwrap_or_else(|| name.replace('_', " ")),
            name,
            kind,
            default,
            min,
            max,
            unit: attrs.unit.unwrap_or_else(|| {
                unit_type
                    .as_ref()
                    .map_or_else(String::new, |unit| unit.2.clone())
            }),
            group: attrs.group.unwrap_or_else(|| "General".to_owned()),
            subgroup: attrs.subgroup.unwrap_or_else(|| "Settings".to_owned()),
            description: attrs.description.unwrap_or_default(),
            tooltip: attrs.tooltip.unwrap_or_default(),
            scale: scale_value.to_string(),
            scaled_f32,
            step: attrs.step,
            decimals: attrs.decimals,
            visible_if: attrs.visible_if,
            choices,
            typed_choice: attrs.typed_choice,
        })
    }
}

pub(super) fn unit_mapping(ty: &Type) -> Option<(String, String, String)> {
    let Type::Path(path) = ty else {
        return None;
    };
    let name = path.path.segments.last()?.ident.to_string();
    let (getter, constructor, suffix) = match name.as_str() {
        "Voltage" => ("as_volts", "from_volts", "V"),
        "Current" => ("as_amps", "from_amps", "A"),
        "Speed" => ("as_meters_per_second", "from_meters_per_second", "m/s"),
        "Temperature" => ("as_degrees_celsius", "from_degrees_celsius", "C"),
        "Angle" => ("as_radians", "from_radians", "rad"),
        "Distance" => ("as_meters", "from_meters", "m"),
        "Power" => ("as_watts", "from_watts", "W"),
        "Energy" => ("as_watt_hours", "from_watt_hours", "Wh"),
        "Charge" => ("as_amp_hours", "from_amp_hours", "Ah"),
        "Rpm" => (
            "as_revolutions_per_minute",
            "from_revolutions_per_minute",
            "RPM",
        ),
        _ => return None,
    };
    Some((getter.to_owned(), constructor.to_owned(), suffix.to_owned()))
}

#[derive(Default)]
struct FieldAttributes {
    default: Option<Expr>,
    min: Option<Expr>,
    max: Option<Expr>,
    label: Option<String>,
    unit: Option<String>,
    group: Option<String>,
    subgroup: Option<String>,
    description: Option<String>,
    tooltip: Option<String>,
    scale: Option<String>,
    visible_if: Option<String>,
    choices: Option<String>,
    typed_choice: bool,
    step: Option<String>,
    decimals: Option<u8>,
}

fn parse_kind(ty: &Type) -> Result<Kind> {
    match ty {
        Type::Path(path) if path.path.is_ident("bool") => Ok(Kind::Bool),
        Type::Path(path) if path.path.is_ident("u8") => Ok(Kind::U8),
        Type::Path(path) if path.path.is_ident("u16") => Ok(Kind::U16),
        Type::Path(path) if path.path.is_ident("i32") => Ok(Kind::I32),
        Type::Path(path) if path.path.is_ident("f32") => Ok(Kind::F32),
        other => Err(Error::new_spanned(
            other,
            "expected bool, u8, u16, i32 or f32",
        )),
    }
}

fn parse_attributes(field: &syn::Field) -> Result<FieldAttributes> {
    let mut attrs = FieldAttributes::default();
    for attr in field.attrs.iter().filter(|a| a.path().is_ident("vesc")) {
        attr.parse_nested_meta(|meta| {
            if let Some(slot) = text_slot(&mut attrs, &meta.path) {
                let text = meta.value()?.parse::<syn::LitStr>()?.value();
                if text.chars().any(char::is_control) {
                    return Err(
                        meta.error("control characters are not allowed in setting metadata")
                    );
                }
                if slot.replace(text).is_some() {
                    return Err(meta.error("duplicate setting attribute"));
                }
                return Ok(());
            }
            if meta.path.is_ident("choice") {
                if attrs.typed_choice {
                    return Err(meta.error("duplicate choice marker"));
                }
                attrs.typed_choice = true;
                return Ok(());
            }
            let slot = if meta.path.is_ident("default") {
                &mut attrs.default
            } else if meta.path.is_ident("min") {
                &mut attrs.min
            } else if meta.path.is_ident("max") {
                &mut attrs.max
            } else if meta.path.is_ident("step") {
                let expr = meta.value()?.parse::<Expr>()?;
                let text = number(&expr)?;
                let value = text
                    .parse::<f64>()
                    .ok()
                    .filter(|value| value.is_finite() && *value > 0.0)
                    .ok_or_else(|| {
                        Error::new_spanned(expr, "step must be a positive finite number")
                    })?;
                if attrs.step.replace(value.to_string()).is_some() {
                    return Err(meta.error("duplicate step"));
                }
                return Ok(());
            } else if meta.path.is_ident("decimals") {
                let value = meta.value()?.parse::<syn::LitInt>()?.base10_parse::<u8>()?;
                if value > 6 {
                    return Err(meta.error("decimals must be between 0 and 6"));
                }
                if attrs.decimals.replace(value).is_some() {
                    return Err(meta.error("duplicate decimals"));
                }
                return Ok(());
            } else {
                return Err(
                    meta.error("expected default, min, max, step, decimals or setting metadata")
                );
            };
            if slot.replace(meta.value()?.parse::<Expr>()?).is_some() {
                return Err(meta.error("duplicate setting attribute"));
            }
            Ok(())
        })?;
    }
    Ok(attrs)
}

fn text_slot<'a>(
    attrs: &'a mut FieldAttributes,
    path: &syn::Path,
) -> Option<&'a mut Option<String>> {
    Some(if path.is_ident("label") {
        &mut attrs.label
    } else if path.is_ident("unit") {
        &mut attrs.unit
    } else if path.is_ident("group") {
        &mut attrs.group
    } else if path.is_ident("subgroup") {
        &mut attrs.subgroup
    } else if path.is_ident("description") {
        &mut attrs.description
    } else if path.is_ident("tooltip") {
        &mut attrs.tooltip
    } else if path.is_ident("visible_if") {
        &mut attrs.visible_if
    } else if path.is_ident("scale") {
        &mut attrs.scale
    } else if path.is_ident("choices") {
        &mut attrs.choices
    } else {
        return None;
    })
}

fn parse_bounds(
    kind: Kind,
    default: &Expr,
    min: Option<&Expr>,
    max: Option<&Expr>,
    span: proc_macro2::Span,
) -> Result<[String; 3]> {
    if kind == Kind::Bool {
        if min.is_some() || max.is_some() {
            return Err(Error::new(span, "bool has no min or max"));
        }
        let Expr::Lit(ExprLit {
            lit: Lit::Bool(value),
            ..
        }) = default
        else {
            return Err(Error::new_spanned(default, "expected true or false"));
        };
        return Ok([u8::from(value.value).to_string(), "0".into(), "1".into()]);
    }
    let missing = || Error::new(span, "numeric settings require min and max");
    let values = [default, min.ok_or_else(missing)?, max.ok_or_else(missing)?];
    match kind {
        Kind::U8 => bounded::<u8>(values, |_| true),
        Kind::U16 => bounded::<u16>(values, |_| true),
        Kind::I32 => bounded::<i32>(values, |_| true),
        Kind::F32 => bounded::<f32>(values, |value| {
            value.is_finite() && (value.to_bits() == 0 || value.abs() >= 1.5e-38)
        }),
        Kind::Bool => Err(Error::new(span, "bool has no numeric bounds")),
    }
}

fn parse_choices(input: &str, span: proc_macro2::Span) -> Result<Vec<(i64, String)>> {
    input
        .split(',')
        .map(|choice| {
            let (label, value) = choice
                .split_once(':')
                .ok_or_else(|| Error::new(span, "choices must use `Label:value` pairs"))?;
            let value = value
                .parse::<i64>()
                .map_err(|_| Error::new(span, "choice values must be signed integers"))?;
            if label.trim().is_empty() {
                return Err(Error::new(span, "choice labels cannot be empty"));
            }
            Ok((value, label.trim().to_owned()))
        })
        .collect()
}

fn validate_choices(
    choices: &[(i64, String)],
    min: &str,
    max: &str,
    span: proc_macro2::Span,
) -> Result<()> {
    if choices.is_empty() {
        return Ok(());
    }
    if choices
        .iter()
        .enumerate()
        .any(|(index, (value, _))| usize::try_from(*value).ok() != Some(index))
    {
        return Err(Error::new(
            span,
            "enum choices must be ordered and numbered from zero",
        ));
    }
    if min != "0" || max != (choices.len() - 1).to_string() {
        return Err(Error::new(span, "enum bounds must span all choice indexes"));
    }
    Ok(())
}

fn validate_scaled_f32(values: &[&str; 3], scale: f32, span: proc_macro2::Span) -> Result<()> {
    for value in values {
        let scaled = value
            .parse::<f32>()
            .map_err(|_| Error::new(span, "scaled f32 value is not representable"))?
            * scale;
        let rounded = scaled.round();
        if !rounded.is_finite() || rounded < f32::from(i16::MIN) || rounded > f32::from(i16::MAX) {
            return Err(Error::new(
                span,
                "scaled f32 value exceeds the signed 16-bit range",
            ));
        }
    }
    Ok(())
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

    #[test]
    fn parses_steps_and_float_editor_decimals_with_field_specific_rules() {
        let integer = Field::parse(
            &parse_quote!(#[vesc(default = 2, min = 0, max = 10, step = 2)] count: u8),
        )
        .unwrap();
        assert_eq!(integer.step.as_deref(), Some("2"));
        let float = Field::parse(&parse_quote!(#[vesc(default = 1.5, min = 0.0, max = 3.0, step = 0.25, decimals = 2)] gain: f32)).unwrap();
        assert_eq!(float.step.as_deref(), Some("0.25"));
        assert_eq!(float.decimals, Some(2));
        for declaration in [
            parse_quote!(#[vesc(default = 1, min = 0, max = 3, step = 0)] count: u8),
            parse_quote!(#[vesc(default = 1, min = 0, max = 3, decimals = 2)] count: u8),
            parse_quote!(#[vesc(default = 1.0, min = 0.0, max = 3.0, decimals = 7)] gain: f32),
        ] {
            assert!(Field::parse(&declaration).is_err());
        }
    }
}
