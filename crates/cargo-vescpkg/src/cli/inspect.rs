use std::{path::Path, process::ExitCode};

use serde_json::{Value, json};

use super::InspectArgs;

pub(super) fn run(args: &InspectArgs) -> ExitCode {
    match inspect(&args.path) {
        Ok(report) => {
            if args.json {
                println!(
                    "{}",
                    serde_json::to_string_pretty(&report).expect("JSON value serializes")
                );
            } else {
                println!("{}", format_text(&report));
            }
            ExitCode::SUCCESS
        }
        Err(error) => {
            eprintln!("package inspection failed: {error}");
            ExitCode::FAILURE
        }
    }
}

fn inspect(path: &Path) -> Result<Value, String> {
    let package = crate::package_install::read_package_from_path(path)
        .map_err(|error| format!("cannot read {}: {error}", path.display()))?;
    let archive_bytes = std::fs::metadata(path)
        .map_err(|error| format!("cannot stat {}: {error}", path.display()))?
        .len();
    let (native_embedded, native_import_bytes) = native_import_summary(&package.lisp_data);
    let qml = package.qml_app_ui.as_ref();
    Ok(json!({
        "archive_path": path.display().to_string(),
        "archive_bytes": archive_bytes,
        "name": package.name,
        "description_bytes": package.description.len(),
        "description_non_empty": !package.description.is_empty(),
        "lisp_bytes": package.lisp_data.len(),
        "native_binary_embedded": native_embedded,
        "native_import_bytes": native_import_bytes,
        "has_qml": qml.is_some(),
        "qml_bytes": qml.map_or(0, |qml| qml.source.len()),
        "qml_fullscreen": qml.is_some_and(|qml| qml.mode.is_fullscreen()),
    }))
}

fn format_text(report: &Value) -> String {
    let fields = [
        ("Archive path", "archive_path"),
        ("Archive bytes", "archive_bytes"),
        ("Package name", "name"),
        ("Description bytes", "description_bytes"),
        ("Description non-empty", "description_non_empty"),
        ("Lisp bytes", "lisp_bytes"),
        ("Native binary embedded", "native_binary_embedded"),
        ("Native import bytes", "native_import_bytes"),
        ("Has QML", "has_qml"),
        ("QML bytes", "qml_bytes"),
        ("QML fullscreen", "qml_fullscreen"),
    ];
    fields
        .into_iter()
        .map(|(label, key)| {
            let value = report
                .get(key)
                .map_or("null".to_owned(), |value| match value {
                    Value::String(value) => value.clone(),
                    Value::Null => "unavailable".to_owned(),
                    value => value.to_string(),
                });
            format!("{label}: {value}")
        })
        .collect::<Vec<_>>()
        .join("\n")
}

// VESC stores Lisp source followed by an import table. Keep this summary tolerant of
// packages whose Lisp data is raw or malformed; report native import bytes only when
// the table can be decoded unambiguously.
fn native_import_summary(data: &[u8]) -> (bool, Option<usize>) {
    if data.len() < 6 || data[..2] != [0, 0] {
        return (false, None);
    }
    let Some(source_end) = data[2..].iter().position(|byte| *byte == 0).map(|i| i + 2) else {
        return (false, None);
    };
    let Ok(source) = std::str::from_utf8(&data[2..source_end]) else {
        return (false, None);
    };
    let mut cursor = source_end + 1;
    let Some(count_bytes) = data.get(cursor..cursor + 2) else {
        return (false, None);
    };
    let count = usize::from(u16::from_be_bytes([count_bytes[0], count_bytes[1]]));
    cursor += 2;
    let mut entries = Vec::with_capacity(count);
    for _ in 0..count {
        let Some(tag_end) = data
            .get(cursor..)
            .and_then(|tail| tail.iter().position(|byte| *byte == 0))
            .map(|i| cursor + i)
        else {
            return (false, None);
        };
        let Ok(tag) = std::str::from_utf8(&data[cursor..tag_end]) else {
            return (false, None);
        };
        cursor = tag_end + 1;
        let Some(raw) = data.get(cursor..cursor + 8) else {
            return (false, None);
        };
        let offset = i32::from_be_bytes(raw[..4].try_into().unwrap());
        let len = i32::from_be_bytes(raw[4..].try_into().unwrap());
        if offset < 0 || len < 0 {
            return (false, None);
        }
        let Ok(offset) = usize::try_from(offset) else {
            return (false, None);
        };
        let Ok(len) = usize::try_from(len) else {
            return (false, None);
        };
        entries.push((tag.to_owned(), offset, len));
        cursor += 8;
    }
    let native_tags = source
        .split("(load-native-lib")
        .skip(1)
        .filter_map(|rest| {
            rest.split(|ch: char| ch == ')' || ch.is_whitespace())
                .find(|part| !part.is_empty())
        })
        .map(|tag| tag.trim_matches('\''))
        .collect::<Vec<_>>();
    let native = entries
        .iter()
        .filter(|(tag, _, _)| native_tags.contains(&tag.as_str()))
        .collect::<Vec<_>>();
    let total = native
        .iter()
        .try_fold(0usize, |sum, (_, _, len)| sum.checked_add(*len));
    (!native.is_empty(), total)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::package_format::{
        PackageCompression, VescPackageBuildOptions, VescPackageInput,
        build_vesc_package_with_options,
    };

    fn packed_archive() -> (tempfile::TempDir, std::path::PathBuf) {
        let dir = tempfile::tempdir().unwrap();
        let bytes = build_vesc_package_with_options(
            &VescPackageInput {
                name: "inspect-test",
                description_md: "A description",
                lisp_source: "(define test 1)",
                lisp_editor_path: dir.path(),
                qml_file: "Item {}",
                pkg_desc_qml: "",
                qml_is_fullscreen: true,
            },
            VescPackageBuildOptions {
                reduce_lisp: false,
                compression: PackageCompression::Fast,
            },
        )
        .unwrap();
        let path = dir.path().join("test.vescpkg");
        std::fs::write(&path, bytes).unwrap();
        (dir, path)
    }

    #[test]
    fn reports_text_and_json_from_packed_archive() {
        let (_dir, path) = packed_archive();
        let report = inspect(&path).unwrap();
        let text = format_text(&report);
        assert!(text.contains("Package name: inspect-test"));
        assert!(text.contains("Archive bytes:"));
        assert_eq!(report["has_qml"], true);
        assert_eq!(report["qml_fullscreen"], true);
        let json = serde_json::to_string(&report).unwrap();
        let decoded: Value = serde_json::from_str(&json).unwrap();
        assert_eq!(decoded["name"], "inspect-test");
        assert!(decoded["description_bytes"].as_u64().is_some());
    }
}
