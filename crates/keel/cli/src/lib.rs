//! Keel companion CLI (`vescpkg-keel`) protocol codecs, trace export, and command handlers.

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

pub mod cli;
pub mod commands;
pub mod protocol;
pub mod rundown;
pub mod trace;
pub mod transport;

#[cfg(test)]
mod tests;

pub use cli::{
    Cli, CliEquilibriumMode, Command, ConfigArgs, DeviceArgs, StatusArgs, TimingArgs, TraceArgs,
    TraceRundownArgs, parse_args,
};
pub use commands::execute_command;
pub use protocol::KeelExchange;
pub use transport::{DEFAULT_EXCHANGE_TIMEOUT, SessionTransport, execute_on_session};
