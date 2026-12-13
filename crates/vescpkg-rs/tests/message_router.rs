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
