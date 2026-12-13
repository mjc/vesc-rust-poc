#![cfg_attr(target_arch = "arm", no_std)]
#![cfg_attr(target_arch = "arm", no_main)]
#![forbid(unsafe_code)]

mod app;

#[cfg(target_arch = "arm")]
mod firmware;

#[cfg(not(target_arch = "arm"))]
fn main() {
    use vescpkg_rs::{AppInputs, AppSimulator};

    let mut samples = Vec::new();
    for value in std::env::args().skip(1) {
        match value.parse::<f32>() {
            Ok(erpm) => samples.push(erpm),
            Err(_) => {
                eprintln!("Invalid ERPM sample {value:?}. Try 1200 0 900.");
                std::process::exit(2);
            }
        }
    }
    if samples.is_empty() {
        samples = vec![1200.0, 0.0, 900.0];
    }
    let mut simulator = AppSimulator::<app::Monitor>::new();
    for erpm in samples {
        simulator.step(AppInputs {
            erpm: Some(erpm),
            ..Default::default()
        });
        let response = simulator.message(b"status").unwrap_or(b"no reply");
        println!("Motor status: {}", String::from_utf8_lossy(response));
    }
}
