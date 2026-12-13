#![cfg_attr(target_arch = "arm", no_std)]
#![cfg_attr(target_arch = "arm", no_main)]
#![forbid(unsafe_code)]

mod app;

#[cfg(all(not(target_arch = "arm"), not(test)))]
fn main() {
    use vescpkg_rs::{AppInputs, AppSimulator};

    match app::run_tooling_cli() {
        Ok(true) => return,
        Ok(false) => {}
        Err(error) => {
            eprintln!("{error}");
            std::process::exit(2);
        }
    }

    let mut arguments = std::env::args().skip(1);
    let mut preferences = app::Preferences::default();
    let mut samples = Vec::new();
    while let Some(value) = arguments.next() {
        if value == "--threshold" {
            let Some(value) = arguments.next() else {
                eprintln!("--threshold needs an ERPM value from 0 to 60000");
                std::process::exit(2);
            };
            match value.parse::<u16>() {
                Ok(value) => preferences.threshold = value,
                _ => {
                    eprintln!("Invalid threshold {value:?}. Use a whole number from 0 to 60000.");
                    std::process::exit(2);
                }
            }
        } else {
            match value.parse::<f32>() {
                Ok(erpm) => samples.push(erpm),
                Err(_) => {
                    eprintln!("Invalid ERPM sample {value:?}. Try 1200 0 900.");
                    std::process::exit(2);
                }
            }
        }
    }
    if samples.is_empty() {
        samples = vec![1200.0, 0.0, 900.0];
    }
    let mut simulator = AppSimulator::<app::App>::new();
    if let Err(error) = simulator.configure(preferences) {
        eprintln!("{error}. Use a threshold from 0 to 60000 ERPM.");
        std::process::exit(2);
    }
    for erpm in samples {
        simulator.step(AppInputs {
            erpm: Some(erpm),
            ..Default::default()
        });
        let response = simulator.message(b"status").unwrap_or(b"no reply");
        println!("ERPM magnitude: {}", String::from_utf8_lossy(response));
    }
}
