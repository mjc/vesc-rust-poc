use crate::{Panel, Sample, Session, Worker, bms_guard, config_store};
use vescpkg_rs::{Firmware, PackageStart, PackageStartError, StatefulPackageStart};

#[cfg_attr(target_arch = "arm", inline(never))]
fn install_session_state(
    start: PackageStart<'_>,
) -> Result<StatefulPackageStart<'_, Session>, PackageStartError> {
    let mut runtime = start.install_runtime_state_in_place(Session::boot_in_place())?;
    let recorder = runtime.take_data_recorder_buffer();
    let sem = vescpkg_rs::FirmwareSemaphore::new()
        .and_then(|sem| vescpkg_rs::FallibleArc::try_new(sem).ok());
    runtime.with_runtime_state_mut(|state| -> Result<(), PackageStartError> {
        state.trace.attach_recorder(recorder)?;
        state.imu_signal = sem;
        Ok(())
    })?;
    Ok(runtime)
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn check_capabilities(fw: Firmware) -> Result<(), PackageStartError> {
    let capabilities = fw.capabilities();
    capabilities
        .motor()
        .map_err(|_| PackageStartError::LoaderUnavailable)?;
    capabilities
        .motor_telemetry()
        .map_err(|_| PackageStartError::LoaderUnavailable)?;
    capabilities
        .imu()
        .map_err(|_| PackageStartError::LoaderUnavailable)?;
    capabilities
        .settings()
        .map_err(|_| PackageStartError::LoaderUnavailable)?;
    Ok(())
}

pub(crate) fn start_package(
    start: PackageStart<'_>,
) -> Result<StatefulPackageStart<'_, Session>, PackageStartError> {
    check_capabilities(start.firmware())?;
    let mut runtime = install_session_state(start)?;
    runtime.spawn_threads([vescpkg_rs::ThreadSpec::stateful::<
        vescpkg_rs::WorkerThread<Worker>,
        3072,
    >(vescpkg_rs::thread_name!("Keel"))])?;
    runtime.register_imu_read_callback::<Sample>()?;
    runtime.register_callbacks::<
        config_store::KeelCustomConfig,
        Panel,
        { config_store::VESC_TOOL_CONFIG_LEN },
    >()?;
    runtime.register_extensions([bms_guard::bms_extension_descriptor()])?;
    Ok(runtime)
}
