use std::path::Path;
use std::process::ExitCode;

use super::QmlReadArgs;
use crate::package_format::PackageCompression;
use crate::{deploy, package_install};

fn first_byte_mismatch(actual: &[u8], expected: &[u8]) -> Option<(usize, Option<u8>, Option<u8>)> {
    let common = actual.len().min(expected.len());
    for index in 0..common {
        if actual[index] != expected[index] {
            return Some((index, Some(actual[index]), Some(expected[index])));
        }
    }
    if actual.len() != expected.len() {
        return Some((
            common,
            actual.get(common).copied(),
            expected.get(common).copied(),
        ));
    }
    None
}

fn paths_refer_to_same_file(first: &Path, second: &Path) -> bool {
    if first == second {
        return true;
    }
    let (Ok(first_meta), Ok(second_meta)) = (std::fs::metadata(first), std::fs::metadata(second))
    else {
        return false;
    };
    #[cfg(unix)]
    {
        use std::os::unix::fs::MetadataExt;
        if first_meta.dev() == second_meta.dev() && first_meta.ino() == second_meta.ino() {
            return true;
        }
    }
    if let (Ok(first_canon), Ok(second_canon)) =
        (std::fs::canonicalize(first), std::fs::canonicalize(second))
    {
        return first_canon == second_canon;
    }
    false
}

fn validate_qml_read_paths(output: Option<&Path>, package: Option<&Path>) -> Result<(), String> {
    if let (Some(output_path), Some(package_path)) = (output, package)
        && paths_refer_to_same_file(output_path, package_path)
    {
        return Err(format!(
            "qml-read: output path {} refers to the same file as --vescpkg {}",
            output_path.display(),
            package_path.display()
        ));
    }
    Ok(())
}

fn write_file_atomically(output_path: &Path, contents: &[u8]) -> std::io::Result<()> {
    use std::fs::OpenOptions;
    use std::io::Write;
    use std::sync::atomic::{AtomicU64, Ordering};

    static TEMP_COUNTER: AtomicU64 = AtomicU64::new(0);

    let parent = output_path
        .parent()
        .filter(|path| !path.as_os_str().is_empty())
        .unwrap_or_else(|| Path::new("."));
    let pid = std::process::id();

    let (temp_path, mut file) = loop {
        let seq = TEMP_COUNTER.fetch_add(1, Ordering::Relaxed);
        let candidate = parent.join(format!(".cargo-vescpkg-tmp-{pid}-{seq}"));
        match OpenOptions::new()
            .write(true)
            .create_new(true)
            .open(&candidate)
        {
            Ok(file) => break (candidate, file),
            Err(error) if error.kind() == std::io::ErrorKind::AlreadyExists => continue,
            Err(error) => return Err(error),
        }
    };

    let write_result = file.write_all(contents).and_then(|()| file.flush());
    drop(file);
    if let Err(error) = write_result {
        let _ = std::fs::remove_file(&temp_path);
        return Err(error);
    }
    if let Err(error) = std::fs::rename(&temp_path, output_path) {
        let _ = std::fs::remove_file(&temp_path);
        return Err(error);
    }
    Ok(())
}

pub(super) fn run_qml_read(command: &QmlReadArgs) -> ExitCode {
    if let Err(error) =
        validate_qml_read_paths(command.output.as_deref(), command.vescpkg.as_deref())
    {
        eprintln!("{error}");
        return ExitCode::from(1);
    }
    let target = match command.device.clone().try_into_loopback_target() {
        Ok(target) => target,
        Err(error) => {
            eprintln!("qml-read failed: {error}");
            return ExitCode::FAILURE;
        }
    };
    let report = match deploy::run_qml_read_probe(target) {
        Ok(report) => report,
        Err(error) => {
            eprintln!("qml-read failed: {error}");
            return ExitCode::from(1);
        }
    };

    let meta = report.metadata();
    let version = meta.version();
    let hw_crc = meta
        .hw_conf_crc()
        .map_or_else(|| "none".to_owned(), |crc| format!("0x{crc:08x}"));
    let (decompressed_len, tab_title, decoded_source, decompress_error) = match report.payload() {
        deploy::QmlAppPayload::Empty => (0, "<none>", None, None),
        deploy::QmlAppPayload::Decoded { source, tab_title } => (
            source.len(),
            tab_title.as_deref().unwrap_or("<none>"),
            Some(source.as_str()),
            None,
        ),
        deploy::QmlAppPayload::DecompressFailed(error) => (0, "<none>", None, Some(error)),
    };
    println!(
        "qml-read: firmware={}.{} custom_configs={} qml_app_flags={} hw_conf_crc={} compressed={} decompressed={} tab_title={:?}",
        version.major(),
        version.minor(),
        meta.custom_config_num(),
        meta.qml_app_flags(),
        hw_crc,
        report.compressed().len(),
        decompressed_len,
        tab_title,
    );

    if let Some(error) = decompress_error {
        eprintln!("qml-read decompression failed: {error}");
        return ExitCode::from(1);
    }

    if let Some(output_path) = command.output.as_ref() {
        let Some(qml_text) = decoded_source else {
            eprintln!("qml-read: controller returned no QML App UI to write");
            return ExitCode::from(1);
        };
        if let Err(error) = write_file_atomically(output_path, qml_text.as_bytes()) {
            eprintln!(
                "qml-read failed to write {}: {error}",
                output_path.display()
            );
            return ExitCode::from(1);
        }
        println!("wrote {}", output_path.display());
    }

    if let Some(package_path) = command.vescpkg.as_ref() {
        let package = match package_install::read_package_from_path(package_path) {
            Ok(package) => package,
            Err(error) => {
                eprintln!(
                    "qml-read failed to read {}: {error}",
                    package_path.display()
                );
                return ExitCode::from(1);
            }
        };
        let Some(app_ui) = package.qml_app_ui.as_ref() else {
            eprintln!(
                "qml-read: {} has no embedded QML App UI",
                package_path.display()
            );
            return ExitCode::from(1);
        };
        let expected_compressed =
            match package_install::qml_compress(&app_ui.source, PackageCompression::default()) {
                Ok(bytes) => bytes,
                Err(error) => {
                    eprintln!("qml-read failed to compress expected QML: {error}");
                    return ExitCode::from(1);
                }
            };
        let expected_qml = package_install::qml_with_vesc_imports(&app_ui.source);
        let compressed_match = first_byte_mismatch(report.compressed(), &expected_compressed);
        let source_match = decoded_source.is_some_and(|actual| actual == expected_qml);
        if source_match {
            if let Some(mismatch) = compressed_match {
                println!(
                    "matches_vescpkg=true ({}) compressed_mismatch={mismatch:?}",
                    package_path.display()
                );
            } else {
                println!("matches_vescpkg=true ({})", package_path.display());
            }
        } else {
            eprintln!(
                "matches_vescpkg=false ({}) source_match={} compressed_mismatch={:?}",
                package_path.display(),
                source_match,
                compressed_match,
            );
            return ExitCode::from(1);
        }
    }

    ExitCode::SUCCESS
}

#[cfg(test)]
mod tests;
