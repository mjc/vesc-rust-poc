//! Exercise the descriptor packer and archive reader on generated assets.
use cargo_vescpkg::package::Package;
use std::{fs, process::ExitCode};
use vesc_ui_codegen::{
    ConfigUi, GeneratedUiBundle, RealtimeUi, UiMetadata, stage_generated_bundle, vesc_ui,
};

#[allow(dead_code, reason = "Only the derived schema is needed for assembly.")]
#[derive(ConfigUi)]
#[vesc_ui(read_id = 10, write_id = 11)]
struct Settings {
    enabled: bool,
    #[vesc_ui(unit = "A", min = 0, max = 100, step = 1)]
    limit: u16,
    #[vesc_ui(enum_variants = "Eco,Sport")]
    mode: u8,
}

#[allow(dead_code, reason = "Only the derived schema is needed for assembly.")]
#[derive(RealtimeUi)]
#[vesc_ui(id = 12, poll_ms = 100)]
struct Sample {
    #[vesc_ui(unit = "V", decimals = 2)]
    voltage: f32,
}

#[test]
fn generated_assets_round_trip() -> Result<(), Box<dyn std::error::Error>> {
    let layout = vesc_ui! {
        metadata: UiMetadata {
            package_id: "drive".into(),
            title: "Drive".into(),
            version: "1.2".into(),
            fullscreen: true,
            description: Some("Configure the drive.".into()),
        },
        config: Settings,
        realtime: Sample,
        app_magic: &[0x55],
        screen settings("Settings") {
            section drive("Drive") {
                toggle power(enabled)
                slider current(limit, 0.0, 100.0, 1.0)
                choice profile(mode)
            }
        }
        screen live("Live") {
            section battery("Battery") {
                readout volts(voltage)
                bar_gauge level(voltage, 0.0, 60.0, 52.0)
                status_banner hint("Check battery voltage")
            }
        }
    }?;
    let bundle = GeneratedUiBundle::generate(&layout)?;
    assert_eq!(
        bundle.files(),
        GeneratedUiBundle::generate(&layout)?.files()
    );
    assert_eq!(bundle.components.len(), 7);
    let dir = std::env::temp_dir().join(format!(
        "vesc-ui-{}-{}",
        std::process::id(),
        std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)?
            .as_nanos()
    ));
    fs::create_dir(&dir)?;
    let paths = stage_generated_bundle(&bundle, &dir)?;
    assert_eq!(paths.len(), bundle.files().len());
    for file in bundle.files() {
        assert_eq!(
            fs::read_to_string(dir.join(file.relative_path))?,
            file.contents
        );
    }
    let descriptor = dir.join("pkgdesc.qml");
    fs::write(dir.join("code.lisp"), "(print 1)\n")?;
    fs::write(
        &descriptor,
        r#"import QtQuick 2.15
Item {
    property string pkgName: "Drive"
    property string pkgDescriptionMd: "README.md"
    property string pkgLisp: "code.lisp"
    property string pkgQml: "ui.qml"
    property bool pkgQmlIsFullscreen: true
    property string pkgOutput: "drive.vescpkg"
}
"#,
    )?;
    assert_eq!(
        cargo_vescpkg::run_args([
            "cargo-vescpkg",
            "package-pack",
            descriptor.to_str().unwrap()
        ]),
        ExitCode::SUCCESS
    );
    let package = Package::from_bytes(&fs::read(dir.join("drive.vescpkg"))?)?;
    assert_eq!(package.name, layout.package().metadata.title);
    assert_eq!(package.description_md, bundle.readme_md);
    let app = package.qml_app_ui.unwrap();
    assert_eq!(app.source(), bundle.ui_qml);
    assert_eq!(app.is_fullscreen(), layout.package().metadata.fullscreen);
    fs::remove_dir_all(dir)?;
    Ok(())
}
