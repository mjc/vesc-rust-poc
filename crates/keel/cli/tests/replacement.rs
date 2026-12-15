//! Exercise the real archive builder and installer against host-only flash.
#![deny(warnings, clippy::pedantic)]

use cargo_vescpkg::package::{Package, sha256_hex};
use cargo_vescpkg::package_install::{
    PackageCompression, PackageInstallError as Error, PackageInstallOptions,
    PackageInstallTransport, install_package_with_options, qml_uncompress,
};
use std::cell::{Cell, RefCell};
use std::fs;
use std::path::Path;
use std::process::Command;

struct Archive {
    bytes: Vec<u8>,
    sha256: String,
    name: &'static str,
}

impl Archive {
    fn build(crate_name: &str, name: &'static str) -> Self {
        let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../..");
        let output = Command::new(env!("CARGO"))
            .current_dir(&root)
            .args([
                "run",
                "--locked",
                "-q",
                "-p",
                "cargo-vescpkg",
                "--",
                "size-report",
                "--build",
                "--json",
                "-p",
                crate_name,
            ])
            .output()
            .expect("run package builder");
        assert!(
            output.status.success(),
            "{}",
            String::from_utf8_lossy(&output.stderr)
        );
        let report: serde_json::Value = serde_json::from_slice(&output.stdout).unwrap();
        let archive = &report["package"];
        assert_eq!(archive["package_name"], name);
        assert!(archive["native_import_bytes"].as_u64().unwrap() > 0);
        let bytes = fs::read(root.join(archive["path"].as_str().unwrap())).unwrap();
        let sha256 = archive["vescpkg_sha256"].as_str().unwrap().to_owned();
        println!("{name} SHA-256 {sha256}");
        Self {
            bytes,
            sha256,
            name,
        }
    }

    fn install(&self, flash: &Flash, expected_uuid: [u8; 12]) -> Result<(), Error> {
        if flash.uuid != expected_uuid {
            return Err(Error::Device("controller UUID mismatch".into()));
        }
        if sha256_hex(&self.bytes) != self.sha256 {
            return Err(Error::InvalidPackage("archive digest mismatch"));
        }
        let package = Package::from_bytes(&self.bytes)?;
        if package.name != self.name {
            return Err(Error::InvalidPackage("wrong package"));
        }
        let options = PackageInstallOptions {
            compression: PackageCompression::Fast,
            ..PackageInstallOptions::default()
        };
        install_package_with_options(&package, flash, options)?;
        if !flash.matches(&package) {
            return Err(Error::Device("payload readback mismatch".into()));
        }
        Ok(())
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Interrupt {
    Qml,
    Lisp,
}

#[derive(Default)]
struct Flash {
    uuid: [u8; 12],
    qml: RefCell<Vec<u8>>,
    fullscreen: Cell<bool>,
    lisp: RefCell<Vec<u8>>,
    running: Cell<bool>,
    reloads: Cell<usize>,
    interrupt: Cell<Option<Interrupt>>,
}

impl Flash {
    fn matches(&self, package: &Package) -> bool {
        let ui = package.qml_app_ui.as_ref().expect("both archives carry UI");
        let expected = format!(
            "import Vedder.vesc.vescinterface 1.0;import \"qrc:/mobile\";{}",
            ui.source()
        );
        self.running.get()
            && *self.lisp.borrow() == package.lisp_data
            && self.fullscreen.get() == ui.is_fullscreen()
            && qml_uncompress(&self.qml.borrow()).is_ok_and(|source| source == expected)
    }

    fn transfer(&self, part: Interrupt, dest: &RefCell<Vec<u8>>, data: &[u8]) -> Result<(), Error> {
        assert!(dest.borrow().is_empty(), "upload without erase");
        if self.interrupt.get() == Some(part) {
            self.interrupt.set(None);
            dest.borrow_mut().extend_from_slice(&data[..data.len() / 2]);
            return Err(Error::Io("interrupted halfway".into()));
        }
        dest.borrow_mut().extend_from_slice(data);
        Ok(())
    }
}

impl PackageInstallTransport for Flash {
    fn has_qml_app(&self) -> Result<bool, Error> {
        Ok(!self.qml.borrow().is_empty())
    }

    fn erase_qml(&self, _: usize) -> Result<(), Error> {
        self.qml.borrow_mut().clear();
        Ok(())
    }

    fn upload_qml(&self, qml: &[u8], fullscreen: bool) -> Result<(), Error> {
        self.fullscreen.set(fullscreen);
        self.transfer(Interrupt::Qml, &self.qml, qml)
    }

    fn erase_lisp(&self, _: usize) -> Result<(), Error> {
        self.running.set(false);
        self.lisp.borrow_mut().clear();
        Ok(())
    }

    fn upload_lisp(&self, lisp: &[u8]) -> Result<(), Error> {
        self.transfer(Interrupt::Lisp, &self.lisp, lisp)
    }

    fn set_running(&self, running: bool) -> Result<(), Error> {
        self.running.set(running);
        Ok(())
    }

    fn reload_firmware(&self) -> Result<(), Error> {
        self.reloads.set(self.reloads.get() + 1);
        Ok(())
    }
}

#[test]
fn restore_float_out_boy_after_partial_and_complete_keel_installs() {
    let original = Archive::build("vesc-example-float-out-boy", "Float Out Boy");
    let mut candidate = Archive::build("keel", "Keel");
    let before = Package::from_bytes(&original.bytes).unwrap();
    let after = Package::from_bytes(&candidate.bytes).unwrap();
    assert_ne!(original.sha256, candidate.sha256);
    let uuid = [0x42; 12];
    let flash = Flash {
        uuid,
        ..Flash::default()
    };
    original.install(&flash, uuid).unwrap();
    assert!(matches!(
        candidate.install(&flash, [0; 12]),
        Err(Error::Device(message)) if message == "controller UUID mismatch"
    ));
    candidate.bytes[0] ^= 1;
    assert!(matches!(
        candidate.install(&flash, uuid),
        Err(Error::InvalidPackage("archive digest mismatch"))
    ));
    candidate.bytes[0] ^= 1;
    assert_eq!(flash.reloads.get(), 1);
    assert!(flash.matches(&before));

    for part in [Interrupt::Qml, Interrupt::Lisp] {
        let reloads = flash.reloads.get();
        flash.interrupt.set(Some(part));
        let err = candidate.install(&flash, uuid).unwrap_err();
        assert!(err.to_string().contains("interrupted halfway"), "{err}");
        assert_eq!(flash.reloads.get(), reloads + 1);
        assert!(!flash.matches(&after));
        assert!(!flash.matches(&before));
        original.install(&flash, uuid).unwrap();
    }

    candidate.install(&flash, uuid).unwrap();
    assert!(!flash.matches(&before));
    flash.qml.borrow_mut()[0] ^= 1;
    assert!(!flash.matches(&after));
    flash.qml.borrow_mut()[0] ^= 1;
    flash.lisp.borrow_mut()[0] ^= 1;
    assert!(!flash.matches(&after));
    flash.lisp.borrow_mut()[0] ^= 1;
    assert!(flash.matches(&after));
    original.install(&flash, uuid).unwrap();
    assert!(!flash.matches(&after));
    assert!(flash.matches(&before));
}
