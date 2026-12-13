use vescpkg_rs::{
    AppDataHandler, AppDataPacket, AppDataReply, PackageStart, PackageStartError,
    StatefulCallbackContext, StatefulPackageStart, VescPackage,
};

struct MessageHandler;

impl AppDataHandler for MessageHandler {
    type State = ();

    fn handle(
        _: &mut StatefulCallbackContext<'_, Self::State>,
        packet: AppDataPacket<'_>,
        reply: &mut AppDataReply<'_>,
    ) {
        if let Some(response) = crate::app::handle_message(packet.as_bytes()) {
            let _ = reply.write(response);
        }
    }
}

struct Package;

impl VescPackage for Package {
    type State = ();

    fn start(
        start: PackageStart<'_>,
    ) -> Result<StatefulPackageStart<'_, Self::State>, PackageStartError> {
        let mut started = start.install_stateless()?;
        started.register_app_data::<MessageHandler>()?;
        Ok(started)
    }
}

vescpkg_rs::vesc_package!(Package, app_data = MessageHandler, library);
