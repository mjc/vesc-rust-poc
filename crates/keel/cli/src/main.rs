//! Keel companion CLI (`vescpkg-keel`).

#![deny(warnings, clippy::pedantic)]
#![cfg_attr(
    not(test),
    deny(
        clippy::expect_used,
        clippy::panic,
        clippy::todo,
        clippy::unimplemented,
        clippy::unreachable,
        clippy::unwrap_used
    )
)]

use std::io;
use std::process::ExitCode;

use vescpkg_keel::cli::{Command, DeviceArgs, parse_args};
use vescpkg_keel::commands::{KeelCliError, run_trace_align, run_trace_rundown};
use vescpkg_keel::{SessionTransport, execute_on_session};

fn run_device_command(
    command: &Command,
    device: &DeviceArgs,
    stdout: &mut impl io::Write,
    stderr: &mut impl io::Write,
) -> Result<(), KeelCliError> {
    let transport = SessionTransport::open(device)?;
    execute_on_session(command, transport, stdout, stderr)
}

fn main() -> ExitCode {
    let command = match parse_args(std::env::args_os().map(|s| s.to_string_lossy().into_owned())) {
        Ok(command) => command,
        Err(error) => {
            let exit_code = u8::try_from(error.exit_code()).unwrap_or(2);
            let _ = error.print();
            return ExitCode::from(exit_code);
        }
    };

    let mut stdout = io::stdout().lock();
    let mut stderr = io::stderr().lock();
    let result = match &command {
        Command::TraceAlign(args) => run_trace_align(args, &mut stdout),
        Command::TraceRundown(args) => run_trace_rundown(args, &mut stdout),
        Command::Status(args) => {
            run_device_command(&command, &args.device, &mut stdout, &mut stderr)
        }
        Command::Config(args) => {
            run_device_command(&command, &args.device, &mut stdout, &mut stderr)
        }
        Command::Trace(args) => {
            run_device_command(&command, &args.device, &mut stdout, &mut stderr)
        }
        Command::Timing(args) => {
            run_device_command(&command, &args.device, &mut stdout, &mut stderr)
        }
    };
    match result {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("vescpkg-keel failed: {error}");
            ExitCode::FAILURE
        }
    }
}
