use std::path::PathBuf;

use vesc_protocol::can::{CanNodeId, CanRoute};

use super::{
    PROFILE_SCHEMA_VERSION, ProfileError, ProfileId, ProfileName, ProfileRoute, ProfileStore,
    format_controller_uuid, parse_controller_uuid,
};
use crate::discovery::{DiscoveredDevice, DiscoveryTransport};
use crate::target::{BleSelector, DeviceTarget};

fn unique_temp_store_path(label: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!(
        "vescpkg-client-profile-{label}-{}-{}",
        std::process::id(),
        ProfileId::generate()
    ));
    dir.join("profiles.json")
}

#[test]
fn profile_name_validates_bounds_characters_and_case_normalization() {
    let ok = ProfileName::parse("PintV_1.0-dev").expect("valid profile name");
    assert_eq!(ok.as_str(), "PintV_1.0-dev");
    assert_eq!(ok.normalized(), "pintv_1.0-dev");

    assert!(matches!(
        ProfileName::parse(""),
        Err(ProfileError::InvalidName { .. })
    ));
    assert!(matches!(
        ProfileName::parse("-leading-dash"),
        Err(ProfileError::InvalidName { .. })
    ));
    assert!(matches!(
        ProfileName::parse("has space"),
        Err(ProfileError::InvalidName { .. })
    ));
    assert!(matches!(
        ProfileName::parse(&"a".repeat(65)),
        Err(ProfileError::InvalidName { .. })
    ));
    assert!(matches!(
        ProfileName::parse("11111111-1111-4111-8111-111111111111"),
        Err(ProfileError::InvalidName { .. })
    ));
    assert!(matches!(
        ProfileName::parse("11111111111141118111111111111111"),
        Err(ProfileError::InvalidName { .. })
    ));
}

#[test]
fn profile_route_rejects_auto_and_empty_selectors() {
    assert!(matches!(
        ProfileRoute::try_from_target(DeviceTarget::Auto),
        Err(ProfileError::InvalidRoute(_))
    ));
    assert!(matches!(
        ProfileRoute::try_from_target(DeviceTarget::SerialPort("   ".to_owned())),
        Err(ProfileError::InvalidRoute(_))
    ));
    assert!(matches!(
        ProfileRoute::try_from_target(DeviceTarget::Ble(BleSelector::Name(String::new()))),
        Err(ProfileError::InvalidRoute(_))
    ));
    assert!(matches!(
        ProfileRoute::try_from_target(DeviceTarget::Ble(BleSelector::NameAndAddress {
            name: "VESC".to_owned(),
            address: " ".to_owned(),
        })),
        Err(ProfileError::InvalidRoute(_))
    ));
    assert!(matches!(
        ProfileRoute::serial_port("   "),
        Err(ProfileError::InvalidRoute(_))
    ));
    assert!(matches!(
        ProfileRoute::ble(BleSelector::Name(String::new())),
        Err(ProfileError::InvalidRoute(_))
    ));
}

#[test]
fn can_profiles_require_one_explicit_bridge() {
    for bridge in [
        DeviceTarget::Auto,
        DeviceTarget::SerialPort("  ".into()),
        DeviceTarget::Usb
            .with_can_node(CanNodeId::MIN)
            .expect("first hop"),
    ] {
        assert!(matches!(
            ProfileRoute::try_from_target(DeviceTarget::Can {
                bridge: Box::new(bridge),
                node: CanNodeId::MAX,
            }),
            Err(ProfileError::InvalidRoute(_))
        ));
    }
}

#[test]
fn profile_json_distinguishes_local_routes_from_can_node_zero() {
    let local = serde_json::json!({"kind": "usb"});
    let route = ProfileRoute::from_json(&local).expect("legacy USB profile");
    assert_eq!(route.can_route(), CanRoute::Local);
    assert_eq!(route.can_node(), None);
    assert_eq!(route.to_json(), local);
    let forwarded = route.with_can_node(CanNodeId::MIN);
    let json = serde_json::json!({"kind": "usb", "can_id": 0});
    assert_eq!(forwarded.to_json(), json);
    assert_eq!(ProfileRoute::from_json(&json), Ok(forwarded));

    for invalid in [
        "255", "256", "-1", "1.0", "true", "null", r#""7""#, "[]", "{}",
    ] {
        let value = serde_json::from_str(&format!(r#"{{"kind":"usb","can_id":{invalid}}}"#))
            .expect("valid JSON");
        assert!(
            matches!(
                ProfileRoute::from_json(&value),
                Err(ProfileError::InvalidRoute(_))
            ),
            "{invalid}"
        );
    }
}

#[test]
fn discovery_pins_the_bridge_and_preserves_the_saved_can_node() {
    let discovered = [
        DiscoveredDevice::new(
            DiscoveryTransport::UsbSerial,
            None,
            "/dev/tty0".into(),
            None,
            true,
        ),
        DiscoveredDevice::new(
            DiscoveryTransport::Ble,
            Some("Board".into()),
            "AA:BB".into(),
            None,
            true,
        ),
    ];
    for (bridge, pinned) in [
        (
            DeviceTarget::Usb,
            DeviceTarget::SerialPort("/dev/tty0".into()),
        ),
        (
            DeviceTarget::Ble(BleSelector::Name("Board".into())),
            DeviceTarget::Ble(BleSelector::NameAndAddress {
                name: "Board".into(),
                address: "AA:BB".into(),
            }),
        ),
    ] {
        let target = bridge.with_can_node(CanNodeId::MAX).expect("one hop");
        let route = ProfileRoute::try_from_target(target.clone()).expect("explicit bridge");
        let mut store = ProfileStore::empty("profiles.json");
        store
            .add(
                ProfileName::parse("board").expect("name"),
                route,
                None,
                None,
            )
            .expect("profile");
        assert_eq!(store.resolve_target("board"), Ok(target));
        assert_eq!(
            store.resolve_against_discovered("board", &discovered),
            Ok(DeviceTarget::Can {
                bridge: Box::new(pinned),
                node: CanNodeId::MAX
            })
        );
    }
}

#[test]
fn store_persists_round_trip_and_preserves_stable_id_across_rename() {
    let path = unique_temp_store_path("roundtrip");
    let mut store = ProfileStore::load(&path).expect("missing file yields empty store");
    assert!(store.list().is_empty());

    let uuid = parse_controller_uuid("00112233445566778899aabb").expect("valid 12-byte uuid");
    assert_eq!(format_controller_uuid(uuid), "00112233445566778899aabb");

    let added_id = store
        .add(
            ProfileName::parse("PintV").expect("name"),
            ProfileRoute::ble(BleSelector::NameAndAddress {
                name: "VESC BLE UART".to_owned(),
                address: "AA:BB:CC:DD:EE:FF".to_owned(),
            })
            .expect("valid ble route"),
            Some(uuid),
            Some("ADV200".to_owned()),
        )
        .expect("add PintV")
        .id();

    // Case-insensitive duplicate name must be rejected.
    assert!(matches!(
        store.add(
            ProfileName::parse("pintv").expect("name"),
            ProfileRoute::usb(),
            None,
            None,
        ),
        Err(ProfileError::DuplicateName { .. })
    ));

    store.set_default(Some("pintv")).expect("set default");
    assert_eq!(store.default_profile_id(), Some(added_id));

    // Rename keeps stable ProfileId and default assignment intact.
    let renamed = store
        .rename(
            "PINTV",
            ProfileName::parse("bench-adv200").expect("new name"),
        )
        .expect("rename");
    assert_eq!(renamed.id(), added_id);
    assert_eq!(renamed.name().as_str(), "bench-adv200");
    assert_eq!(store.default_profile_id(), Some(added_id));

    store.save().expect("atomic save");
    let reloaded = ProfileStore::load(&path).expect("reload");
    assert_eq!(reloaded.list().len(), 1);
    assert_eq!(reloaded.default_profile_id(), Some(added_id));

    // Look up by both renamed name and stable ProfileId.
    let by_name = reloaded.get("BENCH-ADV200").expect("lookup by name");
    let by_id = reloaded
        .get(&added_id.to_string())
        .expect("lookup by stable id");
    assert_eq!(by_name, by_id);
    assert_eq!(by_name.controller_uuid(), Some(uuid));
    assert_eq!(by_name.hw_name(), Some("ADV200"));
    assert_eq!(
        reloaded.resolve_target("bench-adv200"),
        Ok(DeviceTarget::Ble(BleSelector::NameAndAddress {
            name: "VESC BLE UART".to_owned(),
            address: "AA:BB:CC:DD:EE:FF".to_owned(),
        }))
    );

    // Removing the default profile clears default_profile cleanly.
    let mut mutable = reloaded;
    let removed = mutable.remove(&added_id.to_string()).expect("remove by id");
    assert_eq!(removed.id(), added_id);
    assert_eq!(mutable.default_profile_id(), None);
    assert!(mutable.list().is_empty());

    let _ = std::fs::remove_dir_all(path.parent().expect("parent dir"));
}

#[test]
fn store_rejects_unknown_keys_bad_version_and_ambiguous_duplicates() {
    let path = PathBuf::from("in-memory.json");

    let bad_ver = format!(
        r#"{{"schema_version": {}, "default_profile": null, "profiles": []}}"#,
        PROFILE_SCHEMA_VERSION + 1
    );
    assert!(matches!(
        ProfileStore::from_json_str(&path, &bad_ver),
        Err(ProfileError::UnsupportedSchemaVersion(2))
    ));

    let unknown_key =
        r#"{"schema_version": 1, "default_profile": null, "profiles": [], "extra": 1}"#;
    assert!(matches!(
        ProfileStore::from_json_str(&path, unknown_key),
        Err(ProfileError::InvalidSchema(_))
    ));

    let dup_names = r#"{
      "schema_version": 1,
      "default_profile": null,
      "profiles": [
        {"id": "11111111-1111-4111-8111-111111111111", "name": "Board", "route": {"kind": "usb"}},
        {"id": "22222222-2222-4222-8222-222222222222", "name": "board", "route": {"kind": "usb"}}
      ]
    }"#;
    assert!(matches!(
        ProfileStore::from_json_str(&path, dup_names),
        Err(ProfileError::AmbiguousProfile { .. })
    ));

    let dangling_default = r#"{
      "schema_version": 1,
      "default_profile": "11111111-1111-4111-8111-111111111111",
      "profiles": []
    }"#;
    assert!(matches!(
        ProfileStore::from_json_str(&path, dangling_default),
        Err(ProfileError::InvalidSchema(_))
    ));
}

#[test]
fn resolution_detects_stale_and_ambiguous_profiles_before_session_opening() {
    let mut store = ProfileStore::empty("memory.json");
    store
        .add(
            ProfileName::parse("ble-generic").expect("name"),
            ProfileRoute::ble(BleSelector::Name("VESC BLE UART".to_owned())).expect("ble route"),
            None,
            None,
        )
        .expect("add ble-generic");
    store
        .add(
            ProfileName::parse("missing-port").expect("name"),
            ProfileRoute::serial_port("/vescpkg-nonexistent-serial-port-test")
                .expect("serial route"),
            None,
            None,
        )
        .expect("add missing-port");

    // Stale serial port check fails before session opening.
    assert!(matches!(
        store.resolve_target_checked("missing-port"),
        Err(ProfileError::StaleProfile { .. })
    ));

    // Zero matching discovered devices -> StaleProfile.
    assert!(matches!(
        store.resolve_against_discovered("ble-generic", &[]),
        Err(ProfileError::StaleProfile { .. })
    ));

    // Multiple matching discovered BLE boards -> AmbiguousProfile listing both addresses.
    let two_boards = vec![
        DiscoveredDevice::new(
            DiscoveryTransport::Ble,
            Some("VESC BLE UART".to_owned()),
            "AA:BB:CC:DD:EE:01".to_owned(),
            Some(-52),
            true,
        ),
        DiscoveredDevice::new(
            DiscoveryTransport::Ble,
            Some("VESC BLE UART".to_owned()),
            "AA:BB:CC:DD:EE:02".to_owned(),
            Some(-64),
            true,
        ),
    ];
    match store.resolve_against_discovered("ble-generic", &two_boards) {
        Err(ProfileError::AmbiguousProfile { candidates, .. }) => {
            assert_eq!(candidates.len(), 2);
            assert!(candidates[0].contains("AA:BB:CC:DD:EE:01"));
            assert!(candidates[1].contains("AA:BB:CC:DD:EE:02"));
        }
        other => panic!("expected AmbiguousProfile, got {other:?}"),
    }

    // Unique discovered BLE board pins Name -> NameAndAddress.
    let unique = store
        .resolve_against_discovered("ble-generic", &two_boards[..1])
        .expect("single match pins address");
    assert_eq!(
        unique,
        DeviceTarget::Ble(BleSelector::NameAndAddress {
            name: "VESC BLE UART".to_owned(),
            address: "AA:BB:CC:DD:EE:01".to_owned(),
        })
    );
}

#[cfg(feature = "cli")]
#[test]
fn device_args_resolves_profile_and_rejects_route_conflicts() {
    use clap::Parser;

    #[derive(Debug, Parser)]
    struct TestCli {
        #[command(flatten)]
        device: crate::target::DeviceArgs,
    }

    let mut store = ProfileStore::empty("memory.json");
    store
        .add(
            ProfileName::parse("shop-usb").expect("name"),
            ProfileRoute::serial_port("/dev/cu.usbmodem303").expect("serial route"),
            None,
            None,
        )
        .expect("add shop-usb");

    let parsed =
        TestCli::try_parse_from(["app", "--device-profile", "shop-usb"]).expect("parse profile");
    assert_eq!(
        parsed.device.try_into_target_with_store(&store),
        Ok(DeviceTarget::SerialPort("/dev/cu.usbmodem303".to_owned()))
    );

    let args = TestCli::try_parse_from(["app", "--device-profile", "shop-usb", "--can-id", "0"])
        .expect("profile bridge")
        .device;
    assert_eq!(
        args.try_into_target_with_store(&store),
        Ok(DeviceTarget::Can {
            bridge: Box::new(DeviceTarget::SerialPort("/dev/cu.usbmodem303".to_owned())),
            node: CanNodeId::MIN,
        })
    );
    store
        .add(
            ProfileName::parse("remote").expect("name"),
            ProfileRoute::usb().with_can_node(CanNodeId::MAX),
            None,
            None,
        )
        .expect("add remote");
    let saved = TestCli::try_parse_from(["app", "--device-profile", "remote"])
        .expect("saved CAN destination")
        .device;
    assert_eq!(
        saved.try_into_target_with_store(&store),
        DeviceTarget::Usb.with_can_node(CanNodeId::MAX)
    );
    let args = TestCli::try_parse_from(["app", "--device-profile", "remote", "--can-id", "0"])
        .expect("parse flags")
        .device;
    assert!(args.try_into_target_with_store(&store).is_err());

    // Conflicting route flags with --device-profile are rejected at CLI parse time.
    assert!(TestCli::try_parse_from(["app", "--device-profile", "shop-usb", "--usb"]).is_err());
    assert!(
        TestCli::try_parse_from(["app", "--device-profile", "shop-usb", "--device", "VESC"])
            .is_err()
    );
    assert!(
        TestCli::try_parse_from(["app", "--device-profile", "shop-usb", "--port", "/dev/tty0"])
            .is_err()
    );
}

#[test]
fn profile_io_error_preserves_underlying_source() {
    use std::error::Error as _;

    let dir = unique_temp_store_path("io-source");
    std::fs::create_dir_all(&dir).expect("create directory at store path");
    let err = ProfileStore::load(&dir).expect_err("reading directory as file should fail");
    assert!(matches!(err, ProfileError::Io { .. }));
    assert!(err.source().is_some());
    let _ = std::fs::remove_dir_all(dir.parent().expect("parent dir"));
}
