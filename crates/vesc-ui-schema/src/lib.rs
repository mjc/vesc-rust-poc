//! Declarative package screens and their VESC wire bindings.
//! Validate a [`UiPackage`] before passing it to a generator.
#![deny(clippy::pedantic)]
#![warn(missing_docs)]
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

mod error;
mod model;
mod validate;

pub use error::{SchemaError, SchemaLoadError};
pub use model::*;
pub use validate::ValidatedUiPackage;

#[cfg(test)]
mod tests;
