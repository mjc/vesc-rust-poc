//! Download a disarmed Keel Balance capture over BLE.
//! `cargo run -q -p cargo-vescpkg --example keel_trace -- "VESC BLE UART" > capture.csv`
//! No arm or motor commands. Handtest snapshots survive repeated downloads.
//! Each row pairs a sensor acquisition with the preceding command. Blank age
//! means no drive, 65534 means the command timestamp is outside the window.
#![deny(clippy::pedantic)]

use cargo_vescpkg::{loopback::LoopbackTarget, package_transport::BtlePackageInstallTransport};
use std::{
    error::Error,
    io::{self, Write},
    time::Duration,
};
type Result<T> = std::result::Result<T, Box<dyn Error>>;
type Page = [u8; 64];

fn export(mut exchange: impl FnMut(&[u8]) -> Result<Page>, mut output: impl Write) -> Result<()> {
    let first = exchange(b"KEEL\x02\x06")?;
    if &first[..6] != b"KEEL\x02\x06" || first[6] > 1 || first[14..16] != [0, 0] {
        return Err("invalid trace header".into());
    }
    let count = u16::from_le_bytes([first[12], first[13]]);
    if !(1..=448).contains(&count) {
        return Err("empty or invalid capture".into());
    }
    let mut csv = Vec::new();
    writeln!(
        csv,
        "capture,handtest,stop_stage,acquired_ticks,elapsed_ticks,dt_us,previous_command_age_ticks,pitch_rad,gyro_rad_s,speed_m_s,erpm,iq_a,previous_command_a,adc1_v,adc2_v"
    )?;
    let id = u32::from_le_bytes(first[8..12].try_into()?);
    let mut start = None;
    for index in (0..count).step_by(2) {
        let page = if index == 0 {
            first
        } else {
            let mut req = *b"KEEL\x02\x07\0\0\0\0\0\0";
            req[6..10].copy_from_slice(&first[8..12]);
            req[10..].copy_from_slice(&index.to_le_bytes());
            exchange(&req)?
        };
        if page[..14] != first[..14] || page[14..16] != index.to_le_bytes() {
            return Err("stale or out-of-order trace page".into());
        }
        for row in page[16..].chunks_exact(24).take(usize::from(count - index)) {
            let ticks = u32::from_le_bytes(row[..4].try_into()?);
            let elapsed = ticks.wrapping_sub(*start.get_or_insert(ticks));
            let age_ticks = u16::from_le_bytes([row[6], row[7]]);
            let signed = |i: usize| i16::from_le_bytes([row[i], row[i + 1]]);
            write!(
                csv,
                "{id},{},{},{ticks},{elapsed},{},",
                first[6],
                first[7],
                signed(4)
            )?;
            if age_ticks != u16::MAX {
                write!(csv, "{age_ticks}")?;
            }
            for (i, scale) in [100_000., 10_000., 10_000., 10., 1000., 1000., 1000., 1000.]
                .into_iter()
                .enumerate()
            {
                write!(csv, ",{}", f64::from(signed(8 + 2 * i)) / scale)?;
            }
            writeln!(csv)?;
        }
    }
    output.write_all(&csv)?;
    output.flush()?;
    if first[6] == 0 {
        let mut resume = *b"KEEL\x02\x08\0\0\0\0";
        resume[6..].copy_from_slice(&first[8..12]);
        let ack = exchange(&resume)?;
        if ack[..6] != resume[..6] || ack[8..12] != first[8..12] {
            return Err("saved capture but failed to resume passive recording".into());
        }
    }
    Ok(())
}

fn main() -> Result<()> {
    let device = std::env::args()
        .nth(1)
        .ok_or("expected a BLE device name")?;
    let link = BtlePackageInstallTransport::new()?;
    link.open(LoopbackTarget::named(&device))?;
    let result = export(
        |op| {
            let bytes = link.custom_app_data(op, Duration::from_secs(2))?;
            bytes
                .try_into()
                .map_err(|_| "invalid trace reply length".into())
        },
        io::stdout().lock(),
    );
    link.close();
    result
}

#[cfg(test)]
mod tests {
    use super::*;

    fn fixture(handtest: u8, offset: u16) -> Page {
        let mut b = [0; 64];
        b[..6].copy_from_slice(b"KEEL\x02\x06");
        b[6] = handtest;
        b[7] = handtest * 8;
        b[8] = 42;
        b[12] = 3;
        b[14..16].copy_from_slice(&offset.to_le_bytes());
        for (row, time) in b[16..].chunks_exact_mut(24).zip([u32::MAX - 19, 0u32]) {
            row[..4].copy_from_slice(&time.wrapping_add(20 * u32::from(offset)).to_le_bytes());
            for (dst, v) in row[4..]
                .chunks_exact_mut(2)
                .zip([2000i16, -1, -500, 10, -2500, 340, -1000, 2300, 3, 3200])
            {
                dst.copy_from_slice(&v.to_le_bytes());
            }
        }
        b
    }

    #[test]
    fn handtest_download_keeps_original_stop_and_skips_padding() {
        let mut out = Vec::new();
        export(
            |op| match op {
                b"KEEL\x02\x06" => Ok(fixture(1, 0)),
                b"KEEL\x02\x07\x2a\0\0\0\x02\0" => Ok(fixture(1, 2)),
                _ => Err("unexpected request".into()),
            },
            &mut out,
        )
        .unwrap();
        let csv = String::from_utf8(out).unwrap();
        assert_eq!(csv.lines().count(), 4);
        assert_eq!(
            csv.lines().last().unwrap(),
            "42,1,8,20,40,2000,,-0.005,0.001,-0.25,34,-1,2.3,0.003,3.2"
        );
    }

    #[test]
    fn passive_capture_resumes_only_after_the_last_page() {
        for disconnect in [true, false] {
            let mut out = Vec::new();
            let mut ops = Vec::new();
            let result = export(
                |op| {
                    ops.push(op[5]);
                    match op {
                        b"KEEL\x02\x06" => Ok(fixture(0, 0)),
                        b"KEEL\x02\x07\x2a\0\0\0\x02\0" if !disconnect => Ok(fixture(0, 2)),
                        b"KEEL\x02\x08\x2a\0\0\0" => {
                            let mut ack = [0; 64];
                            ack[..6].copy_from_slice(&op[..6]);
                            ack[8..12].copy_from_slice(&op[6..]);
                            Ok(ack)
                        }
                        _ => Err("interrupted".into()),
                    }
                },
                &mut out,
            );
            if disconnect {
                assert!(result.is_err() && out.is_empty());
                assert_eq!(ops, [6, 7]);
            } else {
                result.unwrap();
                assert_eq!(ops, [6, 7, 8]);
                assert_eq!(String::from_utf8(out).unwrap().lines().count(), 4);
            }
        }
    }

    #[test]
    fn mixed_or_incomplete_passive_download_never_resumes_or_outputs_rows() {
        for change in [6, 7, 8, 12, 14] {
            let mut out = Vec::new();
            let mut ops = Vec::new();
            let result = export(
                |op| {
                    ops.push(op[5]);
                    if op[5] == 6 {
                        return Ok(fixture(0, 0));
                    }
                    let mut page = fixture(0, 2);
                    page[change] ^= 1;
                    Ok(page)
                },
                &mut out,
            );
            assert!(result.is_err());
            assert_eq!(ops, [6, 7]);
            assert!(out.is_empty());
        }
    }
}
