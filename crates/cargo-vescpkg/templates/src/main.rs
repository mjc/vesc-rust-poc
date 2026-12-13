#![cfg_attr(target_arch = "arm", no_std)]
#![cfg_attr(target_arch = "arm", no_main)]
#![forbid(unsafe_code)]

mod app;

#[cfg(all(not(target_arch = "arm"), not(test)))]
fn main() -> std::process::ExitCode {
    app::host_main()
}
