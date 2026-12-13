#![cfg_attr(target_arch = "arm", no_std)]
#![cfg_attr(target_arch = "arm", no_main)]
#![forbid(unsafe_code)]

mod app;
mod firmware;

#[cfg(not(target_arch = "arm"))]
fn main() {
    use vescpkg_rs::{
        AppInputs, AppSimulator, VescMessage, run_message_bundle_cli, run_settings_preview_cli,
        run_simulation_cli_with_config,
    };

    match run_settings_preview_cli::<app::Preferences>() {
        Ok(true) => return,
        Ok(false) => {}
        Err(error) => {
            eprintln!("{error}");
            std::process::exit(2);
        }
    }
    match run_message_bundle_cli(&[
        app::GetStatus::QML_JS,
        app::StatusReply::QML_JS,
        app::SetAlert::QML_JS,
        app::SetAlertReply::QML_JS,
    ]) {
        Ok(true) => return,
        Ok(false) => {}
        Err(error) => {
            eprintln!("{error}");
            std::process::exit(2);
        }
    }
    match run_simulation_cli_with_config::<app::Dashboard>() {
        Ok(true) => return,
        Ok(false) => {}
        Err(error) => {
            eprintln!("{error}");
            std::process::exit(2);
        }
    }

    let mut simulator = AppSimulator::<app::Dashboard>::new();
    for erpm in [1200.0, 18_000.0, 900.0] {
        simulator.step(AppInputs {
            erpm: Some(erpm),
            input_voltage: Some(48.0),
            ..Default::default()
        });
        println!(
            "tick={} erpm={erpm:.0} events={} telemetry={}",
            simulator.snapshots().len(),
            simulator.outputs().events().len(),
            simulator.outputs().telemetry().len(),
        );
    }
}
