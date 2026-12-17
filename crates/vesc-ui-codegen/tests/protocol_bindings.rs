//! Compare generated JavaScript with real firmware message encodings.
use std::{
    io::Write,
    process::{Command, Stdio},
};
use vesc_ui_codegen::{ConfigUi, GeneratedUiBundle, RealtimeUi, UiMetadata, vesc_ui};

// Scaled fields hold raw wire integers. The UI schema supplies their display scale.
macro_rules! message {
    ($name:ident, $endian:tt, $cmd:tt, $derive:ident, $($attr:tt)*) => {
        #[derive(Debug, Clone, Copy, PartialEq, vesc_protocol::VescMessage, $derive)]
        #[vesc_message(id = $cmd, endian = $endian)]
        #[vesc_ui($($attr)*, endian = $endian)]
        struct $name {
            flag: bool,
            byte: u8,
            signed: i8,
            count: u16,
            delta: i16,
            bits: u32,
            total: i32,
            ratio: f32,
            #[vesc_ui(scale = 10.0)]
            voltage: i16,
            #[vesc_ui(scale = 100.0)]
            position: i32,
            #[vesc_ui(enum_variants = "Off,On,Auto")]
            mode: u8,
        }

        impl $name {
            fn packet() -> Vec<u8> {
                let message = Self {
                    flag: true, byte: 250, signed: -7, count: 0x1234, delta: -1234,
                    bits: 0xdead_beef, total: -98765, ratio: 3.25,
                    voltage: -123, position: 123456, mode: 2,
                };
                let mut bytes = vec![0; Self::WIRE_LEN];
                assert_eq!(message.encode(&mut bytes), Some(Self::WIRE_LEN));
                assert_eq!(Self::decode(&bytes), Some(message));
                bytes
            }
        }
    };
}

macro_rules! parity {
    ($test:ident, $endian:tt) => {
        #[test]
        fn $test() {
            message!(Config, $endian, 2, ConfigUi, read_id = 1, write_id = 2);
            message!(Sample, $endian, 3, RealtimeUi, id = 3, poll_ms = 50);
            let layout = vesc_ui! {
                metadata: UiMetadata {
                    package_id: "wire".into(), title: "Wire".into(),
                    version: "1".into(), fullscreen: false, description: None,
                },
                config: Config,
                realtime: Sample,
                app_magic: &[0x56, 0x80],
                screen main("Drive") {
                    section live("Live") {
                        toggle power(flag)
                        readout speed(ratio)
                    }
                }
            }
            .unwrap();
            check_layout(&layout, &Config::packet(), &Sample::packet());
        }
    };
}

fn check_layout(layout: &vesc_ui_codegen::ValidatedUiPackage, config: &[u8], sample: &[u8]) {
    let protocol = &layout.package().protocol;
    let c = protocol.config.as_ref().unwrap();
    let r = protocol.realtime.as_ref().unwrap();
    assert_eq!(config.len(), 1 + c.payload_len);
    assert_eq!(sample.len(), 1 + r.payload_len);
    assert_eq!(config[0], 2);
    assert_eq!(sample[0], 3);
    assert_eq!(config[1..], sample[1..]);
    let offsets = [
        (0, 1),
        (1, 1),
        (2, 1),
        (3, 2),
        (5, 2),
        (7, 4),
        (11, 4),
        (15, 4),
        (19, 2),
        (21, 4),
        (25, 1),
    ];
    assert_eq!(
        c.fields
            .iter()
            .map(|f| (f.offset, f.wire_type.byte_len()))
            .collect::<Vec<_>>(),
        offsets
    );
    assert_eq!(
        r.fields
            .iter()
            .map(|f| (f.offset, f.wire_type.byte_len()))
            .collect::<Vec<_>>(),
        offsets
    );
    let bundle = GeneratedUiBundle::generate(layout).unwrap();
    run_node(&bundle.protocol_js, config, sample);
}

parity!(big_endian, "be");
parity!(little_endian, "le");

fn run_node(js: &str, config: &[u8], sample: &[u8]) {
    let mut child = Command::new("node")
        .arg("-")
        .stdin(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .expect("Node.js is required for protocol parity");
    let mut stdin = child.stdin.take().unwrap();
    writeln!(stdin, "{}", js.strip_prefix(".pragma library\n").unwrap()).unwrap();
    writeln!(stdin, "var config = {config:?}, sample = {sample:?};").unwrap();
    stdin
        .write_all(
            br"
var assert = require('node:assert/strict');
var api = module.exports;
var magic = [86,128];
assert.deepEqual(Array.from(api.encodeConfigRead()), magic.concat(1));
assert.deepEqual(Array.from(api.encodeRealtimeRequest()), magic.concat(3));
var expected = {flag:true,byte:250,signed:-7,count:4660,delta:-1234,bits:3735928559,
                total:-98765,ratio:3.25,voltage:-12.3,position:1234.56,mode:2};
function check(decode, bytes) {
    var packet = Uint8Array.from([99].concat(bytes)).subarray(1);
    var data = decode(packet);
    assert.deepEqual(Object.assign({}, data), expected);
    assert.equal(decode(packet.subarray(1)), null);
    assert.equal(decode(bytes.concat(0)), null);
    [0,1,2,3,bytes.length-1].forEach(function(i) {
        var bad = packet.slice();
        bad[i] = 255;
        assert.equal(decode(bad), null);
    });
    return data;
}
var decoded = check(api.decodeConfigReply, magic.concat(1,config.slice(1)));
check(api.decodeRealtimeReply, magic.concat(sample));
assert.deepEqual(Array.from(api.encodeConfigWrite(decoded)),magic.concat(config));
decoded.voltage = -1e10;
decoded.position = 1e10;
var saturated = api.encodeConfigWrite(decoded);
saturated[2] = 1;
assert.equal(api.decodeConfigReply(saturated).voltage, -3276.8);
assert.equal(api.decodeConfigReply(saturated).position, 21474836.47);
[-1,1.5,3,NaN].forEach(function(invalid) {
    decoded.mode = invalid;
    assert.throws(function() { api.encodeConfigWrite(decoded); }, RangeError);
});
",
        )
        .unwrap();
    drop(stdin);
    let result = child.wait_with_output().unwrap();
    assert!(
        result.status.success(),
        "{}",
        String::from_utf8_lossy(&result.stderr)
    );
}
