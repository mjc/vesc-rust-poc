use super::*;

fn packets(id: u8) -> [Vec<u8>; 2] {
    let mut attitude = vec![65, 0xf1, 0xff];
    for value in [0.25_f32, -0.5, 1., 0., 0., 1., 0., 0., -90., 1., 0., 0., 0.] {
        attitude.extend(value.to_be_bytes());
    }
    attitude.push(id);
    let mut setup = vec![51, 0, 0x37, 0, 0xfc];
    setup.extend(1234_i32.to_be_bytes());
    setup.extend((-123_i32).to_be_bytes());
    setup.extend((-125_i16).to_be_bytes());
    setup.extend((-900_i32).to_be_bytes());
    setup.extend((-3030_i32).to_be_bytes());
    setup.extend(524_i16.to_be_bytes());
    setup.extend([3, id, 1]);
    setup.extend(123456_u32.to_be_bytes());
    setup.extend(765432_u32.to_be_bytes());
    [attitude, setup]
}

#[test]
fn two_read_requests_record_signed_units_and_preserve_faults() {
    let mut out = Vec::new();
    let mut replies = packets(19).into_iter();
    let mut commands = Vec::new();
    capture(&mut out, "7.0", NonZeroU16::MIN, |cmd, mask| {
        commands.push((cmd, mask.to_vec()));
        Ok(replies.next().unwrap())
    })
    .unwrap();
    assert_eq!(
        commands,
        [(65, vec![0xf1, 0xff]), (51, vec![0, 0x37, 0, 0xfc])]
    );
    let text = String::from_utf8(out).unwrap();
    let row = text.lines().nth(1).unwrap().split(',').collect::<Vec<_>>();
    assert_eq!(row.len(), HEADER.split(',').count());
    assert_eq!(&row[..2], ["0", "7.0"]);
    assert!(
        row[2..6]
            .iter()
            .map(|s| s.parse::<u64>().unwrap())
            .is_sorted()
    );
    assert_eq!(
        row[6..].join(","),
        "0.25,-0.5,1,0,0,1,0,0,-90,1,0,0,0,12.34,-1.23,-0.125,-900,-3.03,52.4,3,19,1,123456,765432"
    );
}

#[test]
fn reject_every_truncation_wrong_command_mask_extra_bytes_and_nonfinite_imu() {
    for (i, mut packet) in packets(19).into_iter().enumerate() {
        let bad = |p: &[u8]| {
            if i == 0 {
                imu(p).is_err()
            } else {
                wheel(p).is_err()
            }
        };
        for n in 0..packet.len() {
            assert!(bad(&packet[..n]));
        }
        for k in 0..2 {
            packet[k] ^= 1;
            assert!(bad(&packet));
            packet[k] ^= 1;
        }
        packet.push(0);
        assert!(bad(&packet));
    }
    for k in 0..13 {
        let [mut p, _] = packets(19);
        p[3 + 4 * k..7 + 4 * k].copy_from_slice(&f32::NAN.to_be_bytes());
        assert!(imu(&p).is_err());
    }
}

#[test]
fn disconnect_or_controller_change_keeps_only_complete_pairs() {
    for tail in [
        vec![packets(19)[0].clone()],
        packets(20).to_vec(),
        vec![packets(19)[0].clone(), packets(20)[1].clone()],
    ] {
        let mut out = Vec::new();
        let mut replies = packets(19).into_iter().chain(tail);
        assert!(
            capture(&mut out, "7.0", NonZeroU16::new(2).unwrap(), |_, _| {
                replies.next().ok_or_else(|| malformed_reply("disconnect"))
            })
            .is_err()
        );
        assert_eq!(String::from_utf8(out).unwrap().lines().count(), 2);
    }
}

#[cfg(unix)]
#[test]
fn serial_peer_observes_only_version_and_motion_queries() {
    use crate::vesc_uart::encode_packet;
    use std::io::Read;
    use std::os::unix::net::UnixStream;

    let (host, mut device) = UnixStream::pair().unwrap();
    host.set_read_timeout(Some(Duration::from_millis(20)))
        .unwrap();
    device.set_read_timeout(Some(TIMEOUT)).unwrap();
    let peer = std::thread::spawn(move || {
        let mut answer = |query: &[u8], response: &[u8]| {
            let request = encode_packet(query);
            let mut actual = vec![0; request.len()];
            device.read_exact(&mut actual).unwrap();
            assert_eq!(actual, request);
            for fragment in encode_packet(response).chunks(7) {
                device.write_all(fragment).unwrap();
            }
        };
        let mut version = b"\x00\x07\x00VESC\0".to_vec();
        version.extend([0; 12]);
        version.extend([0, 0, 1, 0, 0, 0, 1]);
        answer(&[0], &version);
        for _ in 0..3 {
            let [a, b] = packets(11);
            answer(&[65, 0xf1, 0xff], &a);
            answer(&[51, 0, 0x37, 0, 0xfc], &b);
        }
        assert_eq!(device.read(&mut [0]).unwrap(), 0);
    });
    let link = BtlePackageInstallTransport::new().unwrap();
    link.open_serial_stream_for_test(Box::new(host.try_clone().unwrap()), Box::new(host), true)
        .unwrap();
    let mut out = Vec::new();
    record(&link, &mut out, NonZeroU16::new(3).unwrap()).unwrap();
    link.close();
    peer.join().unwrap();
    let csv = String::from_utf8(out).unwrap();
    assert_eq!(csv.lines().count(), 4);
    assert!(csv.lines().last().unwrap().starts_with("2,7.0,"));
}

#[test]
fn device_monitor_formats_table_jsonl_and_csv_and_detects_controller_change() {
    for format in [
        MonitorFormat::Table,
        MonitorFormat::Jsonl,
        MonitorFormat::Csv,
    ] {
        let mut out = Vec::new();
        let mut replies = [packets(19)[1].clone(), packets(19)[1].clone()].into_iter();
        let count = stream_monitor(
            &mut out,
            "7.0",
            format,
            Duration::ZERO,
            Some(NonZeroU16::new(2).unwrap()),
            |cmd, payload| {
                assert_eq!(cmd, COMM_GET_VALUES_SETUP_SELECTIVE);
                assert_eq!(payload, SETUP_MASK.to_be_bytes());
                Ok(replies.next().unwrap())
            },
        )
        .expect("stream monitor");
        assert_eq!(count, 2);
        let text = String::from_utf8(out).expect("UTF-8 output");
        match format {
            MonitorFormat::Table => {
                let lines: Vec<_> = text.lines().collect();
                assert_eq!(lines.len(), 3);
                assert!(lines[0].contains("BUS_V"));
                assert!(lines[1].contains("52.4"));
            }
            MonitorFormat::Csv => {
                let lines: Vec<_> = text.lines().collect();
                assert_eq!(lines.len(), 3);
                assert_eq!(lines[0], MONITOR_CSV_HEADER);
                assert!(
                    lines[1].contains(",52.4,12.34,-1.23,-0.125,-900,-3.03,3,19,1,123456,765432")
                );
            }
            MonitorFormat::Jsonl => {
                let lines: Vec<_> = text.lines().collect();
                assert_eq!(lines.len(), 2);
                let row: serde_json::Value = serde_json::from_str(lines[0]).expect("JSONL row");
                assert_eq!(row["firmware"], "7.0");
                assert_eq!(row["bus_v"], 52.4);
                assert_eq!(row["fault"], 3);
                assert_eq!(row["controller_id"], 19);
                assert_eq!(row["odometer_m"], 123456);
            }
        }
    }

    let mut out = Vec::new();
    let mut switched = [packets(19)[1].clone(), packets(20)[1].clone()].into_iter();
    let error = stream_monitor(
        &mut out,
        "7.0",
        MonitorFormat::Jsonl,
        Duration::ZERO,
        Some(NonZeroU16::new(2).unwrap()),
        |_, _| Ok(switched.next().unwrap()),
    )
    .expect_err("controller change must fail");
    assert!(error.to_string().contains("controller changed"));
}

#[cfg(unix)]
#[test]
fn device_monitor_serial_peer_observes_only_version_and_selective_setup_reads() {
    use crate::vesc_uart::encode_packet;
    use std::io::Read;
    use std::os::unix::net::UnixStream;

    let (host, mut device) = UnixStream::pair().unwrap();
    host.set_read_timeout(Some(Duration::from_millis(20)))
        .unwrap();
    device.set_read_timeout(Some(TIMEOUT)).unwrap();
    let peer = std::thread::spawn(move || {
        let mut answer = |query: &[u8], response: &[u8]| {
            let request = encode_packet(query);
            let mut actual = vec![0; request.len()];
            device.read_exact(&mut actual).unwrap();
            assert_eq!(actual, request);
            device.write_all(&encode_packet(response)).unwrap();
        };
        let mut version = b"\x00\x07\x00VESC\0".to_vec();
        version.extend([0; 12]);
        version.extend([0, 0, 1, 0, 0, 0, 1]);
        answer(&[0], &version);
        for _ in 0..2 {
            let [_, setup] = packets(7);
            answer(&[51, 0, 0x37, 0, 0xfc], &setup);
        }
        assert_eq!(device.read(&mut [0]).unwrap(), 0);
    });
    let link = BtlePackageInstallTransport::new().unwrap();
    link.open_serial_stream_for_test(Box::new(host.try_clone().unwrap()), Box::new(host), true)
        .unwrap();
    let mut out = Vec::new();
    let count = record_monitor(
        &link,
        &mut out,
        MonitorFormat::Jsonl,
        Duration::ZERO,
        Some(NonZeroU16::new(2).unwrap()),
    )
    .unwrap();
    link.close();
    peer.join().unwrap();
    assert_eq!(count, 2);
    let output = String::from_utf8(out).unwrap();
    assert_eq!(output.lines().count(), 2);
}
