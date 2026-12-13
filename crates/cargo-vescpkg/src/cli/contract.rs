use std::fs;
use std::path::PathBuf;
use std::process::ExitCode;

use super::{ContractArgs, ContractSubcommand};

pub(super) fn run(args: ContractArgs) -> ExitCode {
    let ContractSubcommand::Show { elf, json } = args.command;
    match show(elf, json) {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("{error}");
            ExitCode::FAILURE
        }
    }
}

fn show(elf: PathBuf, json: bool) -> Result<(), String> {
    let bytes = fs::read(&elf)
        .map_err(|error| format!("failed to read ELF `{}`: {error}", elf.display()))?;
    let contract = crate::elf_audit::extract_contract_section(&bytes)
        .map_err(|error| error.to_string())?
        .ok_or_else(|| {
            format!(
                "ELF `{}` has no {} section",
                elf.display(),
                vescpkg_schema::contract::CONTRACT_SECTION_NAME
            )
        })?;
    if json {
        println!(
            "{}",
            serde_json::to_string_pretty(&contract).map_err(|error| error.to_string())?
        );
    } else {
        println!(
            "Package: {}\nFormat version: {}\nDigest: {}",
            contract.package_name.as_deref().unwrap_or("(unknown)"),
            contract.format_version,
            contract.digest
        );
        println!(
            "Settings ({}): {}",
            contract.settings.len(),
            names(contract.settings.iter().map(|item| item.type_name.as_str()))
        );
        println!(
            "Messages ({}): {}",
            contract.messages.len(),
            names(contract.messages.iter().map(|item| item.type_name.as_str()))
        );
        println!(
            "Telemetry ({}): {}",
            contract.telemetry.len(),
            names(
                contract
                    .telemetry
                    .iter()
                    .map(|item| item.type_name.as_str())
            )
        );
        println!(
            "Events ({}): {}",
            contract.events.len(),
            names(contract.events.iter().map(|item| item.type_name.as_str()))
        );
        println!(
            "Inputs ({}): {}",
            contract.inputs.len(),
            names(contract.inputs.iter().map(|item| item.type_name.as_str()))
        );
    }
    Ok(())
}

fn names<'a>(names: impl Iterator<Item = &'a str>) -> String {
    let joined = names.collect::<Vec<_>>().join(", ");
    if joined.is_empty() {
        "(none)".to_owned()
    } else {
        joined
    }
}
