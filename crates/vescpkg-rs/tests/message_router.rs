//! Chained typed app-data routing and host message bundles.
#![cfg(feature = "config-derive")]

use vescpkg_rs::{
    AppDataPacket, AppDataReply, AppInputs, AppSimulator, MessageRouter, VescApp, VescMessage,
    render_qml_message_bundle,
};

#[derive(Debug, PartialEq, VescMessage)]
#[vesc_message(id = 0x1001)]
struct Ping {
    value: u16,
}

#[derive(Debug, PartialEq, VescMessage)]
#[vesc_message(id = 0x1002)]
struct Set {
    value: u16,
}

#[derive(Debug, PartialEq, VescMessage)]
#[vesc_message(id = 0x2001)]
struct Ack {
    accepted: bool,
}

#[derive(Debug, PartialEq, VescMessage)]
#[vesc_message(id = 0x3001)]
struct ByteRecord {
    prefix: u8,
    payload: [u8; 4],
}

#[derive(Debug, PartialEq, VescMessage)]
#[vesc_message(id = 0x3002)]
enum ByteEvent {
    #[vesc_message(tag = 1)]
    Data { payload: [u8; 3] },
    #[vesc_message(tag = 2)]
    Other { reserved: [u8; 3] },
}

struct RouterApp;

impl VescApp for RouterApp {
    fn start() -> Self {
        Self
    }

    fn update(&mut self, _: AppInputs) {}

    fn on_message(&mut self, bytes: &[u8], reply: &mut AppDataReply<'_>) {
        let packet = AppDataPacket::from_bytes(bytes);
        let _ = MessageRouter::new(packet, reply)
            .on::<Set, Ack>(|request| {
                Some(Ack {
                    accepted: request.value == 42,
                })
            })
            .on_silent::<Ping>(|_| {})
            .finish();
    }
}

#[test]
fn router_falls_through_and_stages_only_the_matching_reply() {
    let mut app = AppSimulator::<RouterApp>::new();
    let set = Set { value: 42 };
    assert_eq!(
        app.send_message::<_, Ack>(&set).unwrap(),
        Some(Ack { accepted: true })
    );
    assert_eq!(
        app.send_message::<_, Ack>(&Ping { value: 1 }).unwrap(),
        None
    );
}

#[test]
fn bundle_joins_nonempty_qml_codecs_under_one_header() {
    let bundle = render_qml_message_bundle(&[Ping::QML_JS, "", Set::QML_JS]);
    assert!(bundle.starts_with("// Generated VESC message codecs."));
    assert!(bundle.contains("encodePing"));
    assert!(bundle.contains("encodeSet"));
}

#[test]
fn byte_array_struct_field_has_fixed_wire_layout_and_roundtrips() {
    let message = ByteRecord {
        prefix: 7,
        payload: [0, 1, 127, 255],
    };
    let mut encoded = [0; ByteRecord::LEN];
    message.encode(&mut encoded).unwrap();
    assert_eq!(ByteRecord::decode(&encoded).unwrap(), message);
    assert_eq!(ByteRecord::FIELDS[1].wire_type, "bytes");
    assert_eq!(ByteRecord::FIELDS[1].length, 4);
    assert_eq!(
        ByteRecord::SCHEMA,
        r#"{"id":12289,"length":7,"fields":[{"name":"prefix","type":"u8","offset":2,"length":1},{"name":"payload","type":"bytes","offset":3,"length":4}]}"#
    );
    assert_qml_roundtrip(
        ByteRecord::QML_JS,
        "const value = { prefix: 7, payload: new Uint8Array([0, 1, 127, 255]) }; const decoded = decodeByteRecord(encodeByteRecord(value)); if (decoded.prefix !== 7 || decoded.payload.join(',') !== '0,1,127,255') throw new Error('struct byte roundtrip failed');",
        &[
            "bytes.slice(3, 7)",
            "bytes.set(value.payload, 3)",
            "Number.isInteger(byte)",
        ],
    );
}

#[test]
fn byte_array_enum_field_has_fixed_wire_layout_and_roundtrips() {
    let message = ByteEvent::Data {
        payload: [10, 20, 250],
    };
    let mut encoded = [0; ByteEvent::LEN];
    message.encode(&mut encoded).unwrap();
    assert_eq!(ByteEvent::decode(&encoded).unwrap(), message);
    assert_eq!(ByteEvent::FIELDS[0].wire_type, "bytes");
    assert_eq!(ByteEvent::FIELDS[0].length, 3);
    assert_eq!(
        ByteEvent::SCHEMA,
        r#"{"id":12290,"length":6,"tag_offset":2,"variants":[{"name":"Data","tag":1,"fields":[{"name":"payload","type":"bytes","offset":3,"length":3}]},{"name":"Other","tag":2,"fields":[{"name":"reserved","type":"bytes","offset":3,"length":3}]}]}"#
    );
    assert_qml_roundtrip(
        ByteEvent::QML_JS,
        "const value = { kind: 'Data', payload: new Uint8Array([10, 20, 250]) }; const decoded = decodeByteEvent(encodeByteEvent(value)); if (decoded.kind !== 'Data' || decoded.payload.join(',') !== '10,20,250') throw new Error('enum byte roundtrip failed');",
        &[
            "bytes.slice(3, 6)",
            "bytes.set(value.payload, 3)",
            "Number.isInteger(byte)",
        ],
    );
}

fn assert_qml_roundtrip(codec: &str, scenario: &str, fallback_fragments: &[&str]) {
    if let Ok(output) = std::process::Command::new("node")
        .args(["--input-type=module", "-e"])
        .arg(format!("{codec}\n{scenario}"))
        .output()
    {
        assert!(
            output.status.success(),
            "node failed: {}",
            String::from_utf8_lossy(&output.stderr)
        );
    } else {
        for fragment in fallback_fragments {
            assert!(codec.contains(fragment), "missing generated JS: {fragment}");
        }
    }
}
