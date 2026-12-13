use std::path::Path;
use std::process::{Command, ExitCode};

use super::CheckArgs;
use crate::{build, package_format::PackageCompression};

pub(super) fn run(args: &CheckArgs) -> ExitCode {
    match check(args) {
        Ok(report) => {
            println!("cargo vescpkg check: ok");
            println!("host tests: {}", report.host_tests);
            println!("ARM target/profile: {}/{}", args.target, args.profile);
            println!("ELF: {}", report.elf.display());
            println!("ELF audit: passed");
            if args.size {
                match print_size_report(&report.elf) {
                    Ok(()) => {}
                    Err(error) => {
                        eprintln!("ELF size report failed: {error}");
                        return ExitCode::FAILURE;
                    }
                }
            }
            ExitCode::SUCCESS
        }
        Err(error) => {
            eprintln!("cargo vescpkg check failed: {error}");
            ExitCode::from(1)
        }
    }
}

fn print_size_report(path: &Path) -> Result<(), String> {
    let bytes = std::fs::read(path)
        .map_err(|error| format!("cannot read audited ELF {}: {error}", path.display()))?;
    let inventory = crate::elf_audit::inspect_elf_sizes(&bytes)?;
    let mut flash = 0u64;
    let mut ram = 0u64;
    println!("ELF section sizes:");
    for name in [".text", ".rodata", ".data", ".bss"] {
        let size = inventory
            .alloc_sections
            .iter()
            .filter(|section| section.name == name)
            .map(|section| section.size as u64)
            .sum::<u64>();
        println!("  {name}: {size} bytes");
        if matches!(name, ".text" | ".rodata" | ".data") {
            flash += size;
        }
        if matches!(name, ".data" | ".bss") {
            ram += size;
        }
    }
    println!("  total flash: {flash} bytes");
    println!("  total RAM: {ram} bytes");
    let mut symbols = inventory.symbols;
    symbols.sort_by_key(|symbol| std::cmp::Reverse(symbol.size));
    println!("Top loaded symbols:");
    for symbol in symbols.iter().take(5) {
        println!("  {:>7} bytes  {}", symbol.size, symbol.demangled_name);
    }
    Ok(())
}

#[derive(Debug)]
struct CheckReport {
    host_tests: &'static str,
    elf: std::path::PathBuf,
}

fn check(args: &CheckArgs) -> Result<CheckReport, String> {
    let root = std::env::current_dir()
        .map_err(|error| format!("failed to resolve current directory: {error}"))?;
    let options = build::BuildOptions {
        package: args.package.clone(),
        manifest_path: args.manifest_path.clone(),
        target: args.target.clone(),
        profile: args.profile.clone(),
        features: args.features.clone(),
        compression: PackageCompression::Fast,
    };
    let paths = build::resolve_package_artifacts(&root, &options, false)
        .map_err(|error| error.to_string())?;

    let host_tests = if args.skip_host_tests {
        "skipped"
    } else {
        run_cargo(
            host_test_command(&root, args, &paths.package_name),
            "host tests",
        )?;
        "passed"
    };

    let elf = build::check_package_elf(&root, &options).map_err(|error| {
        format!("{error}; run `cargo vescpkg setup` to check the ARM target and tools")
    })?;

    Ok(CheckReport { host_tests, elf })
}

pub(super) fn host_test_command(root: &Path, args: &CheckArgs, package_name: &str) -> Command {
    let mut command = Command::new("cargo");
    command.current_dir(root).args(["test"]);
    if let Some(manifest) = &args.manifest_path {
        command.arg("--manifest-path").arg(manifest);
    }
    command.args(["--package", package_name]);
    if let Some(features) = &args.features {
        command.args(["--features", features]);
    }
    command
}

fn run_cargo(mut command: Command, step: &str) -> Result<(), String> {
    let output = command.output().map_err(|error| {
        format!("could not start Cargo for {step}: {error}; run `cargo vescpkg setup`")
    })?;
    if output.status.success() {
        return Ok(());
    }
    let detail = String::from_utf8_lossy(&output.stderr);
    let guidance = if detail.contains("target may not be installed")
        || detail.contains("can't find crate for `core`")
        || detail.contains("linker")
        || detail.contains("arm-none-eabi")
    {
        "; run `cargo vescpkg setup` to check the ARM target and tools"
    } else {
        ""
    };
    Err(format!(
        "{step} exited with {}{guidance}\n{detail}",
        output.status
    ))
}
