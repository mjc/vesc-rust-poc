//! Property-based tests for `vescpkg-client` framing, CRC-16, and profile store invariants.

use std::collections::BTreeMap;

use proptest::collection::vec;
use proptest::prelude::{
    ProptestConfig, Strategy, any, prop_assert, prop_assert_eq, prop_oneof, proptest,
};
use vesc_protocol::can::CanNodeId;
use vescpkg_client::{
    BleSelector, DeviceTarget, DiscoveredDevice, DiscoveryTransport, PacketDecoder,
    PacketEncodeError, ProfileError, ProfileId, ProfileName, ProfileRoute, ProfileStore,
    build_command_packet, crc16, encode_packet, format_controller_uuid, parse_controller_uuid,
};

fn reference_crc16(bytes: &[u8]) -> u16 {
    let mut crc = 0_u16;
    for &byte in bytes {
        crc ^= u16::from(byte) << 8;
        for _ in 0..8 {
            crc = if (crc & 0x8000) != 0 {
                (crc << 1) ^ 0x1021
            } else {
                crc << 1
            };
        }
    }
    crc
}

fn decode_in_chunks(stream: &[u8], chunk_sizes: &[usize]) -> Vec<Vec<u8>> {
    let mut decoder = PacketDecoder::default();
    let mut frames = Vec::new();
    let mut offset = 0_usize;
    let mut size_idx = 0_usize;

    while offset < stream.len() {
        let step = chunk_sizes
            .get(size_idx % chunk_sizes.len().max(1))
            .copied()
            .unwrap_or(1)
            .max(1);
        let end = offset.saturating_add(step).min(stream.len());
        let mut packets = decoder.push(&stream[offset..end]).expect("decoder push");
        frames.append(&mut packets);
        offset = end;
        size_idx += 1;
    }

    frames
}

fn contains_crc_terminated_frame(stream: &[u8], payload: &[u8]) -> bool {
    let mut tail = Vec::with_capacity(payload.len() + 3);
    tail.extend_from_slice(payload);
    tail.extend_from_slice(&crc16(payload).to_be_bytes());
    tail.push(3);
    tail.len() <= stream.len() && stream.windows(tail.len()).any(|window| window == tail)
}

#[derive(Debug, Clone)]
enum StoreOp {
    Add {
        name_slot: usize,
        uppercase: bool,
        route_kind: u8,
        has_uuid: bool,
        hw_present: bool,
    },
    Rename {
        target_slot: usize,
        new_name_slot: usize,
        uppercase: bool,
        by_id: bool,
    },
    SetDefault {
        target_slot: Option<usize>,
        by_id: bool,
    },
    Remove {
        target_slot: usize,
        by_id: bool,
    },
    RoundTripJson,
}

fn store_op_strategy() -> impl Strategy<Value = StoreOp> {
    prop_oneof![
        (
            0_usize..10,
            any::<bool>(),
            0_u8..5,
            any::<bool>(),
            any::<bool>(),
        )
            .prop_map(|(name_slot, uppercase, route_kind, has_uuid, hw_present)| {
                StoreOp::Add {
                    name_slot,
                    uppercase,
                    route_kind,
                    has_uuid,
                    hw_present,
                }
            },),
        (0_usize..10, 0_usize..10, any::<bool>(), any::<bool>()).prop_map(
            |(target_slot, new_name_slot, uppercase, by_id)| StoreOp::Rename {
                target_slot,
                new_name_slot,
                uppercase,
                by_id,
            },
        ),
        (proptest::option::of(0_usize..10), any::<bool>())
            .prop_map(|(target_slot, by_id)| StoreOp::SetDefault { target_slot, by_id }),
        (0_usize..10, any::<bool>())
            .prop_map(|(target_slot, by_id)| StoreOp::Remove { target_slot, by_id }),
        proptest::strategy::Just(StoreOp::RoundTripJson),
    ]
}

fn slot_name(slot: usize, uppercase: bool) -> String {
    if uppercase {
        format!("Rig_{slot}.A")
    } else {
        format!("rig_{slot}.a")
    }
}

fn slot_route(route_kind: u8, salt: usize) -> ProfileRoute {
    match route_kind % 5 {
        0 => ProfileRoute::usb(),
        1 => ProfileRoute::serial_port(format!("/dev/cu.usbmodem{salt}")).expect("valid port"),
        2 => ProfileRoute::ble(BleSelector::Name(format!("VESC-{salt}"))).expect("valid ble name"),
        3 => ProfileRoute::ble(BleSelector::Address(format!("AA:BB:CC:DD:EE:{salt:02X}")))
            .expect("valid ble address"),
        _ => ProfileRoute::ble(BleSelector::NameAndAddress {
            name: format!("VESC-{salt}"),
            address: format!("AA:BB:CC:DD:EE:{salt:02X}"),
        })
        .expect("valid ble name and address"),
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
struct ModelProfile {
    id: ProfileId,
    name: String,
    route: ProfileRoute,
}

fn check_store_invariants(
    store: &ProfileStore,
    model: &BTreeMap<String, ModelProfile>,
    model_default: Option<ProfileId>,
) -> Result<(), proptest::test_runner::TestCaseError> {
    let list = store.list();
    prop_assert_eq!(list.len(), model.len());
    prop_assert_eq!(store.default_profile_id(), model_default);

    // Deterministic normalized-name ordering and exact match with model.
    let mut prev_key: Option<String> = None;
    for (actual, expected) in list.iter().zip(model.values()) {
        let key = actual.name().normalized();
        if let Some(prev) = &prev_key {
            prop_assert!(
                prev < &key,
                "profiles must be strictly sorted by normalized name"
            );
        }
        prev_key = Some(key);
        prop_assert_eq!(actual.id(), expected.id);
        prop_assert_eq!(actual.name().as_str(), expected.name.as_str());
        prop_assert_eq!(actual.route(), &expected.route);
    }

    if let Some(default_id) = store.default_profile_id() {
        prop_assert!(list.iter().any(|profile| profile.id() == default_id));
    }

    Ok(())
}

proptest! {
    #![proptest_config(ProptestConfig { cases: 256, failure_persistence: None, ..ProptestConfig::default() })]

    #[test]
    fn crc16_matches_bitwise_ccitt_reference(bytes in vec(any::<u8>(), 0..512)) {
        prop_assert_eq!(crc16(&bytes), reference_crc16(&bytes));
    }

    #[test]
    fn packet_codec_round_trips_split_single_and_back_to_back_frames(
        payloads in vec(
            prop_oneof![
                4 => vec(any::<u8>(), 1..=255),
                1 => vec(any::<u8>(), 256..=300),
            ],
            1..=6,
        ),
        chunk_sizes in vec(1_usize..=64, 1..=16),
    ) {
        let mut stream = Vec::new();
        for payload in &payloads {
            let encoded = encode_packet(payload).expect("encode payload");
            stream.extend_from_slice(&encoded);
        }

        let decoded = decode_in_chunks(&stream, &chunk_sizes);
        prop_assert_eq!(decoded, payloads);
    }

    #[test]
    fn command_packet_prepends_command_byte_and_decodes_cleanly(
        command in any::<u8>(),
        payload in vec(any::<u8>(), 0..=280),
        chunk_sizes in vec(1_usize..=32, 1..=8),
    ) {
        let packet = build_command_packet(command, &payload).expect("build command packet");
        let decoded = decode_in_chunks(&packet, &chunk_sizes);
        let mut expected = Vec::with_capacity(1 + payload.len());
        expected.push(command);
        expected.extend_from_slice(&payload);
        prop_assert_eq!(decoded, vec![expected]);
        prop_assert_eq!(encode_packet(&[]), Err(PacketEncodeError::EmptyPayload));
    }

    #[test]
    fn decoder_resyncs_past_noise_and_corrupted_frame_to_valid_frame(
        noise in vec(5_u8..=255, 0..48),
        corrupted_body in vec(5_u8..=255, 5..=32),
        bad_stop in 5_u8..=255,
        valid_payload in vec(any::<u8>(), 1..=280),
        chunk_sizes in vec(1_usize..=24, 1..=8),
    ) {
        // Noise + corrupted frame without embedded start bytes (2/3/4) cannot swallow the
        // following valid frame, so the decoder must discard the corrupt bytes and recover.
        let mut stream = noise;
        stream.push(2);
        stream.push(u8::try_from(corrupted_body.len()).expect("len <= 32"));
        stream.extend_from_slice(&corrupted_body);
        stream.extend_from_slice(&[0x55, 0xaa, bad_stop]);
        stream.extend_from_slice(&encode_packet(&valid_payload).expect("encode valid"));

        let decoded = decode_in_chunks(&stream, &chunk_sizes);
        prop_assert_eq!(decoded, vec![valid_payload]);
    }

    #[test]
    fn arbitrary_byte_stream_never_panics_and_never_forges_invalid_crc_frames(
        bytes in vec(any::<u8>(), 0..512),
        chunk_sizes in vec(1_usize..=32, 1..=8),
        valid_payload in vec(any::<u8>(), 1..=64),
    ) {
        let mut decoder = PacketDecoder::default();
        let mut offset = 0_usize;
        let mut size_idx = 0_usize;

        while offset < bytes.len() {
            let step = chunk_sizes[size_idx % chunk_sizes.len()].max(1);
            let end = offset.saturating_add(step).min(bytes.len());
            let packets = decoder.push(&bytes[offset..end]).expect("never errors");
            for packet in packets {
                prop_assert!(!packet.is_empty());
                prop_assert!(packet.len() <= 1024 * 1024);
                prop_assert!(
                    contains_crc_terminated_frame(&bytes, &packet),
                    "decoded payload must match a valid CRC-terminated frame in stream"
                );
            }
            offset = end;
            size_idx += 1;
        }

        // Giant 24-bit headers above MAX_FRAME_LENGTH are dropped without buffering, and clear()
        // resets any partial frame so a subsequent valid frame decodes cleanly.
        let _ = decoder.push(&[4, 0xff, 0xff, 0xff]).expect("giant header");
        decoder.clear();
        let recovered = decoder
            .push(&encode_packet(&valid_payload).expect("valid payload"))
            .expect("decode after clear");
        prop_assert_eq!(recovered, vec![valid_payload]);
    }

    #[test]
    fn controller_uuid_hex_round_trips(bytes in any::<[u8; 12]>()) {
        let hex = format_controller_uuid(bytes);
        prop_assert_eq!(hex.len(), 24);
        prop_assert!(hex.bytes().all(|b| b.is_ascii_hexdigit() && !b.is_ascii_uppercase()));
        prop_assert_eq!(parse_controller_uuid(&hex), Ok(bytes));
    }
}

proptest! {
    #![proptest_config(ProptestConfig { cases: 64, failure_persistence: None, ..ProptestConfig::default() })]

    #[test]
    fn profile_store_command_sequence_preserves_id_uniqueness_ordering_and_json_round_trip(
        ops in vec(store_op_strategy(), 0..48),
    ) {
        let mut store = ProfileStore::empty("profiles.json");
        let mut model: BTreeMap<String, ModelProfile> = BTreeMap::new();
        let mut model_default: Option<ProfileId> = None;

        for (step, op) in ops.into_iter().enumerate() {
            match op {
                StoreOp::Add {
                    name_slot,
                    uppercase,
                    route_kind,
                    has_uuid,
                    hw_present,
                } => {
                    let raw_name = slot_name(name_slot, uppercase);
                    let parsed = ProfileName::parse(&raw_name).expect("valid slot name");
                    let key = parsed.normalized();
                    let route = slot_route(route_kind, step);
                    let uuid = has_uuid.then_some([u8::try_from(step % 256).expect("byte"); 12]);
                    let hw = hw_present.then(|| format!("HW-{step}"));

                    let result = store.add(parsed, route.clone(), uuid, hw);
                    match model.entry(key) {
                        std::collections::btree_map::Entry::Occupied(_) => {
                            prop_assert!(
                                matches!(result, Err(ProfileError::DuplicateName { .. })),
                                "expected DuplicateName, got {result:?}"
                            );
                        }
                        std::collections::btree_map::Entry::Vacant(entry) => {
                            let added = result.expect("unique add succeeds");
                            let id = added.id();
                            entry.insert(ModelProfile {
                                id,
                                name: raw_name,
                                route,
                            });
                        }
                    }
                }
                StoreOp::Rename {
                    target_slot,
                    new_name_slot,
                    uppercase,
                    by_id,
                } => {
                    let target_key = slot_name(target_slot, false);
                    let new_raw = slot_name(new_name_slot, uppercase);
                    let new_parsed = ProfileName::parse(&new_raw).expect("valid new name");
                    let new_key = new_parsed.normalized();

                    let selector = if by_id {
                        model
                            .get(&target_key)
                            .map_or_else(|| ProfileId::generate().to_string(), |m| m.id.to_string())
                    } else {
                        slot_name(target_slot, !uppercase)
                    };

                    let result = store.rename(&selector, new_parsed);
                    let Some(existing) = model.get(&target_key).cloned() else {
                        prop_assert!(
                            matches!(result, Err(ProfileError::NotFound { .. })),
                            "expected NotFound, got {result:?}"
                        );
                        check_store_invariants(&store, &model, model_default)?;
                        continue;
                    };
                    if new_key != target_key && model.contains_key(&new_key) {
                        prop_assert!(
                            matches!(result, Err(ProfileError::DuplicateName { .. })),
                            "expected DuplicateName, got {result:?}"
                        );
                    } else {
                        let renamed = result.expect("rename succeeds");
                        prop_assert_eq!(renamed.id(), existing.id);
                        prop_assert_eq!(renamed.name().as_str(), new_raw.as_str());
                        model.remove(&target_key);
                        model.insert(
                            new_key,
                            ModelProfile {
                                id: existing.id,
                                name: new_raw,
                                route: existing.route,
                            },
                        );
                    }
                }
                StoreOp::SetDefault { target_slot, by_id } => match target_slot {
                    None => {
                        store.set_default(None).expect("clear default");
                        model_default = None;
                    }
                    Some(slot) => {
                        let key = slot_name(slot, false);
                        let selector = if by_id {
                            model
                                .get(&key)
                                .map_or_else(|| ProfileId::generate().to_string(), |m| m.id.to_string())
                        } else {
                            slot_name(slot, true)
                        };
                        let result = store.set_default(Some(&selector));
                        if let Some(entry) = model.get(&key) {
                            prop_assert!(result.is_ok());
                            model_default = Some(entry.id);
                        } else {
                            prop_assert!(
                                matches!(result, Err(ProfileError::NotFound { .. })),
                                "expected NotFound, got {result:?}"
                            );
                        }
                    }
                },
                StoreOp::Remove { target_slot, by_id } => {
                    let key = slot_name(target_slot, false);
                    let selector = if by_id {
                        model
                            .get(&key)
                            .map_or_else(|| ProfileId::generate().to_string(), |m| m.id.to_string())
                    } else {
                        slot_name(target_slot, true)
                    };
                    let result = store.remove(&selector);
                    if let Some(removed_model) = model.remove(&key) {
                        let removed = result.expect("remove existing");
                        prop_assert_eq!(removed.id(), removed_model.id);
                        if model_default == Some(removed_model.id) {
                            model_default = None;
                        }
                    } else {
                        prop_assert!(
                            matches!(result, Err(ProfileError::NotFound { .. })),
                            "expected NotFound, got {result:?}"
                        );
                    }
                }
                StoreOp::RoundTripJson => {
                    let raw = store.to_json().to_string();
                    let reloaded =
                        ProfileStore::from_json_str("profiles.json", &raw).expect("valid JSON");
                    prop_assert_eq!(&reloaded, &store);
                    store = reloaded;
                }
            }

            check_store_invariants(&store, &model, model_default)?;
        }
    }

    #[test]
    fn can_profile_json_preserves_unicast_ids_and_rejects_broadcast(
        route_kind in 0_u8..5,
        id in 0_u8..=254,
    ) {
        let node = CanNodeId::try_new(id).expect("unicast id");
        let bridge = slot_route(route_kind, usize::from(id));
        let target = DeviceTarget::Can {bridge: Box::new(bridge.to_device_target()), node};
        let mut store = ProfileStore::empty("profiles.json");
        store.add(ProfileName::parse("board").expect("name"), bridge.with_can_node(node), None, None)
            .expect("add CAN profile");
        let mut json = store.to_json();
        prop_assert_eq!(json["schema_version"].as_u64(), Some(1));
        prop_assert_eq!(json["profiles"][0]["route"]["can_id"].as_u64(), Some(u64::from(id)));
        let loaded = ProfileStore::from_json_str("profiles.json", &json.to_string()).expect("CAN profile");
        prop_assert_eq!(loaded.resolve_target("board"), Ok(target));
        prop_assert_eq!(loaded, store);
        json["profiles"][0]["route"]["can_id"] = 255.into();
        let result = ProfileStore::from_json_str("profiles.json", &json.to_string());
        prop_assert!(matches!(result, Err(ProfileError::InvalidRoute(_))));
    }

    #[test]
    fn profile_discovery_resolution_distinguishes_zero_one_and_multiple_matches(
        route_kind in 0_u8..5,
        match_count in 0_usize..=4,
        distractor_count in 0_usize..=3,
    ) {
        let mut store = ProfileStore::empty("profiles.json");
        let name = ProfileName::parse("Primary").expect("name");
        let route = match route_kind {
            0 => ProfileRoute::usb(),
            1 => ProfileRoute::serial_port("/dev/cu.usbmodem101").expect("serial"),
            2 => ProfileRoute::ble(BleSelector::Name("Floatwheel".to_owned())).expect("ble name"),
            3 => ProfileRoute::ble(BleSelector::Address("11:22:33:44:55:66".to_owned()))
                .expect("ble addr"),
            _ => ProfileRoute::ble(BleSelector::NameAndAddress {
                name: "Floatwheel".to_owned(),
                address: "11:22:33:44:55:66".to_owned(),
            })
            .expect("ble both"),
        };
        store
            .add(name, route, None, None)
            .expect("add profile");

        let mut discovered = Vec::new();
        for idx in 0..match_count {
            let dev = match route_kind {
                0 => DiscoveredDevice::new(
                    DiscoveryTransport::UsbSerial,
                    Some(format!("/dev/cu.usbmodem{idx}")),
                    format!("/dev/cu.usbmodem{idx}"),
                    None,
                    true,
                ),
                1 => DiscoveredDevice::new(
                    DiscoveryTransport::UsbSerial,
                    Some("/dev/cu.usbmodem101".to_owned()),
                    "/dev/cu.usbmodem101".to_owned(),
                    None,
                    true,
                ),
                2 => DiscoveredDevice::new(
                    DiscoveryTransport::Ble,
                    Some("floatwheel".to_owned()),
                    format!("AA:00:00:00:00:{idx:02X}"),
                    Some(-55),
                    true,
                ),
                3 => DiscoveredDevice::new(
                    DiscoveryTransport::Ble,
                    Some(format!("Device-{idx}")),
                    "11:22:33:44:55:66".to_owned(),
                    Some(-60),
                    true,
                ),
                _ => DiscoveredDevice::new(
                    DiscoveryTransport::Ble,
                    Some("FLOATWHEEL".to_owned()),
                    "11:22:33:44:55:66".to_owned(),
                    Some(-50),
                    true,
                ),
            };
            discovered.push(dev);
        }

        for idx in 0..distractor_count {
            discovered.push(DiscoveredDevice::new(
                DiscoveryTransport::UsbSerial,
                Some(format!("/dev/cu.other{idx}")),
                format!("/dev/cu.other{idx}"),
                None,
                false,
            ));
            discovered.push(DiscoveredDevice::new(
                DiscoveryTransport::Ble,
                Some(format!("OtherBle-{idx}")),
                format!("FF:EE:DD:CC:BB:{idx:02X}"),
                Some(-70),
                true,
            ));
        }

        let resolved = store.resolve_against_discovered("primary", &discovered);
        match match_count {
            0 => prop_assert!(
                matches!(resolved, Err(ProfileError::StaleProfile { .. })),
                "expected StaleProfile, got {resolved:?}"
            ),
            1 => {
                let target = resolved.expect("unique match resolves");
                match route_kind {
                    0 => prop_assert_eq!(
                        target,
                        DeviceTarget::SerialPort("/dev/cu.usbmodem0".to_owned())
                    ),
                    1 => prop_assert_eq!(
                        target,
                        DeviceTarget::SerialPort("/dev/cu.usbmodem101".to_owned())
                    ),
                    2 => prop_assert_eq!(
                        target,
                        DeviceTarget::Ble(BleSelector::NameAndAddress {
                            name: "floatwheel".to_owned(),
                            address: "AA:00:00:00:00:00".to_owned(),
                        })
                    ),
                    3 => prop_assert_eq!(
                        target,
                        DeviceTarget::Ble(BleSelector::Address("11:22:33:44:55:66".to_owned()))
                    ),
                    _ => prop_assert_eq!(
                        target,
                        DeviceTarget::Ble(BleSelector::NameAndAddress {
                            name: "FLOATWHEEL".to_owned(),
                            address: "11:22:33:44:55:66".to_owned(),
                        })
                    ),
                }
            }
            n => match resolved {
                Err(ProfileError::AmbiguousProfile { candidates, .. }) => {
                    prop_assert_eq!(candidates.len(), n);
                }
                other => {
                    return Err(proptest::test_runner::TestCaseError::fail(format!(
                        "expected AmbiguousProfile, got {other:?}"
                    )));
                }
            },
        }
    }
}
