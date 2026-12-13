#![cfg_attr(target_arch = "arm", no_std)]
#![cfg_attr(target_arch = "arm", no_main)]
#![forbid(unsafe_code)]

mod app;

#[cfg(target_arch = "arm")]
mod firmware;

#[cfg(not(target_arch = "arm"))]
fn main() -> std::process::ExitCode {
    const MAX_REPLY_LEN: usize = 511;

    let message = std::env::args().nth(1).unwrap_or_else(|| "ping".to_owned());
    if let Some(response) = app::handle_message(message.as_bytes()) {
        if response.len() > MAX_REPLY_LEN {
            eprintln!("reply exceeds the VESC 511-byte app-data limit");
            return std::process::ExitCode::FAILURE;
        }
        println!("{}", String::from_utf8_lossy(response));
    }
    std::process::ExitCode::SUCCESS
}
