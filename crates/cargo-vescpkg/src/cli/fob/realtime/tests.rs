use std::time::Duration;

use super::write_fob_log_output;
use crate::deploy;

#[test]
fn write_fob_log_output_writes_csv_to_stdout_when_no_path_given() {
    let samples = vec![deploy::FobLogSample::new_for_test(
        Duration::from_millis(42),
        vec![0x65, 0x1f, 0x04],
    )];
    let mut stdout = Vec::new();

    write_fob_log_output(None, (7, 0), &samples, &mut stdout).expect("write CSV to stdout");

    assert_eq!(
        String::from_utf8(stdout).expect("UTF-8 CSV"),
        "host_elapsed_ms,response_len,response_hex\n42,3,651f04\n"
    );
}

#[test]
fn write_fob_log_output_writes_file_and_summary_when_path_given() {
    let dir = tempfile::tempdir().expect("tempdir");
    let path = dir.path().join("ride.csv");
    let samples = vec![deploy::FobLogSample::new_for_test(
        Duration::from_millis(42),
        vec![0x65, 0x1f, 0x04],
    )];
    let mut stdout = Vec::new();

    write_fob_log_output(Some(&path), (7, 0), &samples, &mut stdout).expect("write CSV file");

    assert_eq!(
        std::fs::read_to_string(&path).expect("read CSV file"),
        "host_elapsed_ms,response_len,response_hex\n42,3,651f04\n"
    );
    assert_eq!(
        String::from_utf8(stdout).expect("UTF-8 summary"),
        format!(
            "FOB log: firmware=7.0 samples=1 output={}\n",
            path.display()
        )
    );
}
