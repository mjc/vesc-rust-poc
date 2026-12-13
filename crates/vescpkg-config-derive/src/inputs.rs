//! Derive typed input requirements and selective sampling.

use proc_macro2::TokenStream;
use quote::quote;
use syn::{Data, DeriveInput, Error, Fields, GenericArgument, PathArguments, Result, Type};
use vescpkg_schema::contract::{ContractRecordKind, InputFieldContract, InputsContract};

/// Expand `VescInputs` for a named struct of `Reading<T>` fields.
pub(crate) fn expand(input: &DeriveInput) -> Result<TokenStream> {
    let name = &input.ident;
    let Data::Struct(data) = &input.data else {
        return Err(Error::new_spanned(name, "VescInputs requires a struct"));
    };
    let Fields::Named(fields) = &data.fields else {
        return Err(Error::new_spanned(name, "VescInputs requires named fields"));
    };
    if fields.named.is_empty() || !input.generics.params.is_empty() {
        return Err(Error::new_spanned(
            name,
            "VescInputs requires a nonempty struct without generics",
        ));
    }

    let mut requirements = Vec::new();
    let mut required_abi = Vec::new();
    let mut samples = Vec::new();
    let mut contract_fields = Vec::new();
    for field in &fields.named {
        let field_name = field.ident.as_ref().expect("named field");
        let required = requiredness(field)?;
        let inner = reading_inner(&field.ty)?;
        let signal = signal_for(inner)?;
        let field_label = field_name.to_string();
        let signal_name = signal.variant.to_string();
        let variant = signal.variant;
        let sample_method = signal.sample_method;
        contract_fields.push(InputFieldContract {
            field: field_label.clone(),
            signal: signal_name,
            required,
        });
        requirements.push(quote! {
            ::vescpkg_rs::typed_inputs::InputRequirement {
                field: #field_label,
                signal: ::vescpkg_rs::typed_inputs::InputSignal::#variant,
                required: #required,
            }
        });
        if required {
            required_abi.push(quote! {
                ::vescpkg_rs::typed_inputs::InputSignal::#variant.required_abi()
            });
        }
        let sample_expr = match inner {
            Type::Path(path)
                if path
                    .path
                    .segments
                    .last()
                    .is_some_and(|segment| segment.ident == "Voltage") =>
            {
                quote!(source.#sample_method().map(|sample| ::vescpkg_rs::Sample::new(sample.value.voltage(), sample.sampled_at)))
            }
            Type::Path(path)
                if path
                    .path
                    .segments
                    .last()
                    .is_some_and(|segment| segment.ident == "Current") =>
            {
                quote!(source.#sample_method().map(|sample| ::vescpkg_rs::Sample::new(sample.value.current(), sample.sampled_at)))
            }
            _ => quote!(source.#sample_method()),
        };
        samples.push(quote!(#field_name: #sample_expr,));
    }
    let abi = if required_abi.is_empty() {
        quote!(::vescpkg_rs::typed_inputs::RequiredAbi::empty())
    } else {
        quote!(#(#required_abi)|*)
    };
    let contract = crate::contract_record(
        ContractRecordKind::Inputs,
        &InputsContract {
            type_name: name.to_string(),
            fields: contract_fields,
        },
    );
    Ok(quote! {
        #contract
        impl ::vescpkg_rs::typed_inputs::TypedInputs for #name {
            const REQUIREMENTS: &'static [::vescpkg_rs::typed_inputs::InputRequirement] = &[#(#requirements),*];

            fn required_abi() -> ::vescpkg_rs::typed_inputs::RequiredAbi {
                #abi
            }

            fn sample_from<S: ::vescpkg_rs::typed_inputs::InputSource + ?Sized>(source: &S) -> Self {
                Self { #(#samples)* }
            }
        }
    })
}

fn requiredness(field: &syn::Field) -> Result<bool> {
    let mut required = false;
    let mut optional = false;
    for attr in &field.attrs {
        if attr.path().is_ident("required") {
            if !matches!(attr.meta, syn::Meta::Path(_)) {
                return Err(Error::new_spanned(attr, "#[required] takes no arguments"));
            }
            required = true;
        } else if attr.path().is_ident("optional") {
            if !matches!(attr.meta, syn::Meta::Path(_)) {
                return Err(Error::new_spanned(attr, "#[optional] takes no arguments"));
            }
            optional = true;
        }
    }
    if required && optional {
        return Err(Error::new_spanned(
            field,
            "field cannot be both #[required] and #[optional]",
        ));
    }
    Ok(required)
}

fn reading_inner(ty: &Type) -> Result<&Type> {
    let Type::Path(path) = ty else {
        return Err(Error::new_spanned(ty, "expected Reading<T>"));
    };
    let Some(segment) = path.path.segments.last() else {
        return Err(Error::new_spanned(ty, "expected Reading<T>"));
    };
    let valid_path = match path.path.segments.len() {
        1 => segment.ident == "Reading",
        2 => {
            path.path
                .segments
                .first()
                .is_some_and(|prefix| prefix.ident == "vescpkg_rs")
                && segment.ident == "Reading"
        }
        _ => false,
    };
    if !valid_path {
        return Err(Error::new_spanned(ty, "expected Reading<T>"));
    }
    let PathArguments::AngleBracketed(arguments) = &segment.arguments else {
        return Err(Error::new_spanned(ty, "expected Reading<T>"));
    };
    if arguments.args.len() != 1 {
        return Err(Error::new_spanned(
            ty,
            "expected Reading<T> with one inner type",
        ));
    }
    match arguments.args.first() {
        Some(GenericArgument::Type(inner)) => Ok(inner),
        _ => Err(Error::new_spanned(
            ty,
            "expected Reading<T> with a type argument",
        )),
    }
}

struct Signal {
    variant: syn::Ident,
    sample_method: syn::Ident,
}

fn signal_for(ty: &Type) -> Result<Signal> {
    let Type::Path(path) = ty else {
        return Err(Error::new_spanned(ty, "unsupported typed input inner type"));
    };
    let Some(segment) = path.path.segments.last() else {
        return Err(Error::new_spanned(ty, "unsupported typed input inner type"));
    };
    let (variant, method) = match segment.ident.to_string().as_str() {
        "ElectricalSpeed" => ("ElectricalSpeed", "electrical_speed"),
        "MechanicalSpeed" => ("MechanicalSpeed", "mechanical_speed"),
        "TotalMotorCurrent" | "Current" => ("MotorCurrent", "motor_current"),
        "InputVoltage" | "Voltage" => ("BatteryVoltage", "battery_voltage"),
        "InputCurrent" => ("BatteryCurrent", "battery_current"),
        "DutyCycle" => ("DutyCycle", "duty_cycle"),
        "MosfetTemperature" => ("MosfetTemperature", "mosfet_temperature"),
        "MotorTemperature" => ("MotorTemperature", "motor_temperature"),
        "BatteryLevel" => ("BatteryLevel", "battery_level"),
        "FirmwareFault" => ("FirmwareFault", "firmware_fault"),
        "ImuOrientation" => ("ImuOrientation", "imu_orientation"),
        "ImuAcceleration" => ("ImuAcceleration", "imu_acceleration"),
        "ImuAngularRate" => ("ImuGyro", "imu_gyro"),
        _ => return Err(Error::new_spanned(ty, "unsupported typed input inner type")),
    };
    Ok(Signal {
        variant: syn::Ident::new(variant, segment.ident.span()),
        sample_method: syn::Ident::new(&format!("sample_{method}"), segment.ident.span()),
    })
}

#[cfg(test)]
mod tests {
    use super::expand;
    use quote::quote;
    use syn::DeriveInput;

    fn parse(input: proc_macro2::TokenStream) -> DeriveInput {
        syn::parse2(input).unwrap()
    }

    #[test]
    fn expansion_maps_fields_and_samples_only_declared_inputs() {
        let input = parse(quote! {
            struct Inputs {
                #[required]
                speed: Reading<ElectricalSpeed>,
                voltage: ::vescpkg_rs::Reading<::vescpkg_rs::Voltage>,
            }
        });
        let expanded = expand(&input).unwrap().to_string();
        assert!(
            expanded.contains(
                "signal : :: vescpkg_rs :: typed_inputs :: InputSignal :: ElectricalSpeed"
            )
        );
        assert!(
            expanded.contains(
                "signal : :: vescpkg_rs :: typed_inputs :: InputSignal :: BatteryVoltage"
            )
        );
        assert!(expanded.contains("sample_electrical_speed"));
        assert!(expanded.contains("sample_battery_voltage"));
        assert!(!expanded.contains("sample_motor_current"));
        assert!(expanded.contains("InputSignal :: ElectricalSpeed . required_abi"));
        assert!(!expanded.contains("BatteryVoltage . required_abi"));
    }

    #[test]
    fn conflicting_requiredness_is_rejected() {
        let input = parse(quote! {
            struct Inputs { #[required] #[optional] speed: Reading<ElectricalSpeed> }
        });
        assert!(
            expand(&input)
                .unwrap_err()
                .to_string()
                .contains("both #[required] and #[optional]")
        );
    }

    #[test]
    fn unsupported_inner_types_are_rejected() {
        let input = parse(quote! {
            struct Inputs { value: Reading<UnsupportedSignal> }
        });
        assert!(
            expand(&input)
                .unwrap_err()
                .to_string()
                .contains("unsupported typed input inner type")
        );
    }
}
