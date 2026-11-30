use vesc_protocol::ble_loopback::handle_loopback_frame;
use vescpkg_rs::prelude::*;

struct LoopbackAppData;

fn write_reply(reply: &mut AppDataReply<'_>, bytes: &[u8], len: usize) {
    if let Some(bytes) = bytes.get(..len) {
        let _ = reply.write(bytes);
    }
}

impl AppDataHandler for LoopbackAppData {
    type State = crate::LoopbackState;

    fn handle(
        context: &mut StatefulCallbackContext<'_, Self::State>,
        packet: AppDataPacket<'_>,
        reply: &mut AppDataReply<'_>,
    ) {
        let firmware = context.firmware();
        let mut audio_response = [0_u8; vesc_protocol::audio_smoke::BEEP_RESPONSE_BYTES];
        match crate::audio::handle_audio_smoke_command(
            firmware.audio(),
            packet.as_bytes(),
            &mut audio_response,
        ) {
            Ok(Some(response_len)) => {
                write_reply(reply, &audio_response, response_len);
                return;
            }
            Ok(None) => {}
            Err(_) => return,
        }
        let now_ms =
            u64::from(SystemTicks::from_ticks(firmware.clock().now().as_ticks()).as_millis());
        if let Ok((bytes, response_len)) = handle_loopback_frame(packet.as_bytes(), now_ms) {
            write_reply(reply, &bytes, response_len);
        }
    }
}

vescpkg_rs::firmware_stateful_app_data_callback!(LoopbackAppData);

/// Register the package-local callback that VESC stores in
/// `third_party/vesc/comm/commands.c:1820-1828`.
pub(crate) fn register(start: &mut PackageStart) -> Result<(), PackageStartError> {
    start.register_app_data::<LoopbackAppData>()
}
