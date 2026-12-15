use vesc_protocol::ble_loopback::handle_loopback_frame;
use vescpkg_rs::prelude::*;

struct LoopbackAppData;

impl AppDataHandler for LoopbackAppData {
    type State = ();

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
                let _ = reply.write_prefix(&audio_response, response_len);
                return;
            }
            Ok(None) => {}
            Err(_) => return,
        }
        let now_ms = u64::from(firmware.clock().now().since_wrap().as_millis());
        if let Ok((bytes, response_len)) = handle_loopback_frame(packet.as_bytes(), now_ms) {
            let _ = reply.write_prefix(&bytes, response_len);
        }
    }
}

vescpkg_rs::firmware_stateful_app_data_callback!(LoopbackAppData);

/// Register the package-local callback that VESC stores in
/// `third_party/vesc/comm/commands.c:1820-1828`.
pub(crate) fn register(start: &mut StatefulPackageStart<'_, ()>) -> Result<(), PackageStartError> {
    start.register_app_data::<LoopbackAppData>()
}
