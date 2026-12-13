use super::state::FloatOutBoyPackageState;
use crate::balance::BalanceFilter;
use crate::config::{FloatOutBoyConfigEditor, FloatOutBoyConfigImage};
use crate::protocol::*;
use vescpkg_rs::test_support::{FirmwareTest, TestCallbackContext};
use vescpkg_rs::*;

pub(crate) fn sample_all_data_payloads() -> FloatOutBoyAllDataPayloads {
    sample_all_data_payloads_with_ride_state(FloatOutBoyRunState::Running, FloatOutBoyMode::Normal)
}

pub(super) fn sample_all_data_payloads_with_ride_state(
    run_state: FloatOutBoyRunState,
    mode: FloatOutBoyMode,
) -> FloatOutBoyAllDataPayloads {
    let ride_state = FloatOutBoyRideState::new(
        run_state,
        mode,
        FloatOutBoySetpointAdjustment::None,
        FloatOutBoyStopCondition::None,
    );
    let footpad = FloatOutBoyFootpadSample::new(
        Voltage::from_volts(0.60),
        Voltage::from_volts(0.40),
        FloatOutBoyFootpadState::Both,
    );
    let setpoints = FloatOutBoyRealtimeRuntimeSetpoints::new(
        Angle::from_degrees(1.0),
        Angle::from_degrees(0.0),
        Angle::from_degrees(-1.0),
        Angle::from_degrees(2.0),
        Angle::from_degrees(-2.0),
        Angle::from_degrees(3.0),
    );

    FloatOutBoyAllDataPayloads::new(
        MotorCurrent::new(Current::from_amps(9.0)),
        Angle::from_radians(1.2),
        Angle::from_radians(-0.5),
        Angle::from_radians(2.3),
        ride_state,
        FloatOutBoyBeepReason::LowVoltage,
        footpad,
        setpoints,
        crate::motor_torque::MotorTorque::from_newton_meters(4.0),
        BatteryVoltage::new(Voltage::from_volts(72.0)),
        ElectricalSpeed::new(Rpm::from_revolutions_per_minute(1200.0)),
        VehicleSpeed::new(Speed::from_meters_per_second(3.0)),
        FloatOutBoyRealtimeMotorCurrents::new(
            MotorCurrent::new(Current::from_amps(5.0)),
            DirectionalMotorCurrent::new(Current::from_amps(5.0)),
            DirectionalMotorCurrent::new(Current::from_amps(5.0)),
            BatteryCurrent::new(Current::from_amps(-2.0)),
        ),
        DutyCycle::new(SignedRatio::from_ratio_const(-0.25)),
        Some(MotorCurrent::new(Current::from_amps(2.0))),
        TripDistance::new(Distance::from_meters(64.0)),
        FloatOutBoyRealtimeMotorTemperatures::new(
            MosfetTemperature::new(Temperature::from_degrees_celsius(44.0)),
            MotorTemperature::new(Temperature::from_degrees_celsius(51.5)),
        ),
        None,
        OdometerMeters::from_meters(123_456),
        AmpHoursDischarged::new(Charge::from_amp_hours(3.2)),
        AmpHoursCharged::new(Charge::from_amp_hours(0.8)),
        WattHoursDischarged::new(Energy::from_watt_hours(170.0)),
        WattHoursCharged::new(Energy::from_watt_hours(18.5)),
        BatteryLevel::from_fraction(0.72),
        BatteryCurrent::new(Current::from_amps(1.2)),
        BatteryVoltage::new(Voltage::from_volts(82.4)),
    )
}

pub(super) fn balance_filter_with_pitch(pitch: Angle) -> BalanceFilter {
    let pitch_radians = pitch.as_radians();
    // Float Out Boy reads pitch from quaternion with
    // `balance_filter_get_pitch` at `third_party/float-out-boy/src/balance_filter.c:145-154`.
    BalanceFilter::from_orientation(ImuOrientation::from_quaternion(
        ImuQuaternion::from_components(
            ImuQuaternionW::new(cos(pitch_radians * 0.5)),
            ImuQuaternionX::new(0.0),
            ImuQuaternionY::new(sin(pitch_radians * 0.5)),
            ImuQuaternionZ::new(0.0),
        ),
    ))
}

pub(super) fn default_float_out_boy_config_bytes() -> [u8; crate::config::FLOAT_OUT_BOY_CONFIG_LEN]
{
    crate::config::FLOAT_OUT_BOY_DEFAULT_CONFIG
}

pub(super) fn editable_config_from_bytes(bytes: &[u8]) -> FloatOutBoyConfigImage {
    FloatOutBoyConfigImage::from_serialized(bytes).expect("valid Float Out Boy config")
}

pub(super) fn editable_config_from_state(
    state: &FloatOutBoyPackageState,
) -> FloatOutBoyConfigImage {
    editable_config_from_bytes(state.serialized_config())
}

pub(super) fn store_config(state: &mut FloatOutBoyPackageState, config: &FloatOutBoyConfigImage) {
    assert!(state.store_serialized_config(config.as_bytes()));
}

pub(super) trait FloatOutBoyConfigTestBytes {
    fn edit_float_out_boy_config(&mut self, edit: impl FnOnce(&mut FloatOutBoyConfigEditor<'_>));
}

impl FloatOutBoyConfigTestBytes for [u8; crate::config::FLOAT_OUT_BOY_CONFIG_LEN] {
    fn edit_float_out_boy_config(&mut self, edit: impl FnOnce(&mut FloatOutBoyConfigEditor<'_>)) {
        let mut config =
            FloatOutBoyConfigImage::from_serialized(self).expect("valid Float Out Boy config");
        edit(&mut config.editor());
        *self = *config.as_bytes();
    }
}

pub(super) fn tick_float_out_boy_state_and_handle_packet(
    state: &mut FloatOutBoyPackageState,
    now: TimestampTicks,
    telemetry: &impl vescpkg_rs::MotorTelemetry,
    imu: &impl vescpkg_rs::Imu,
    bytes: &[u8],
) -> bool {
    state.refresh_runtime_state(telemetry, imu, now);
    let mut now = || now;
    let mut discard = |_bytes: &[u8]| true;
    dispatch_app_data_with_telemetry(state, telemetry, &mut now, &mut discard, bytes)
}

pub(super) fn edit_config(
    state: &mut FloatOutBoyPackageState,
    edit: impl FnOnce(&mut FloatOutBoyConfigEditor<'_>),
) {
    let mut config = editable_config_from_state(state);
    edit(&mut config.editor());
    store_config(state, &config);
}

pub(super) fn configure_startup_click(state: &mut FloatOutBoyPackageState, current: WireByte) {
    edit_config(state, |config| {
        assert!(config.set(
            crate::config::FloatOutBoyStartupConfig::CLICK_CURRENT_FIELD,
            current
        ));
    });
}

pub(super) fn stationary_imu_sample(pitch: Angle) -> vescpkg_rs::ImuReadSample {
    let pitch_radians = pitch.as_radians();
    vescpkg_rs::ImuReadSample::from_parts(
        vescpkg_rs::ImuAcceleration::from_axes(
            vescpkg_rs::ImuAccelerationX::new(vescpkg_rs::AccelerationG::from_g(-vescpkg_rs::sin(
                pitch_radians,
            ))),
            vescpkg_rs::ImuAccelerationY::new(vescpkg_rs::AccelerationG::ZERO),
            vescpkg_rs::ImuAccelerationZ::new(vescpkg_rs::AccelerationG::from_g(vescpkg_rs::cos(
                pitch_radians,
            ))),
        ),
        vescpkg_rs::ImuAngularRate::from_axes(
            vescpkg_rs::ImuAngularRateRoll::new(AngularVelocity::ZERO),
            vescpkg_rs::ImuAngularRatePitch::new(AngularVelocity::ZERO),
            vescpkg_rs::ImuAngularRateYaw::new(AngularVelocity::ZERO),
        ),
        vescpkg_rs::ImuMagneticField::from_axes(
            vescpkg_rs::ImuMagneticFieldX::new(vescpkg_rs::MagneticFluxDensity::from_microteslas(
                0.0,
            )),
            vescpkg_rs::ImuMagneticFieldY::new(vescpkg_rs::MagneticFluxDensity::from_microteslas(
                0.0,
            )),
            vescpkg_rs::ImuMagneticFieldZ::new(vescpkg_rs::MagneticFluxDensity::from_microteslas(
                0.0,
            )),
        ),
        crate::config::FLOAT_OUT_BOY_MAIN_THREAD_PERIOD,
    )
}

pub(super) fn run_stationary_imu_tick(state: &mut FloatOutBoyPackageState, pitch: Angle) {
    super::imu_callback::float_out_boy_imu_callback_with_state(state, stationary_imu_sample(pitch));
}

pub(super) fn output_alpha() -> f32 {
    vescpkg_rs::ema_alpha(
        vescpkg_rs::Frequency::from_hertz(25.0),
        crate::config::FLOAT_OUT_BOY_MAIN_THREAD_SAMPLE_RATE,
    )
}

pub(super) fn collect_beeper_ticks(
    state: &mut FloatOutBoyPackageState,
    ticks: impl IntoIterator<Item = usize>,
) -> std::vec::Vec<(usize, crate::beeper::FloatOutBoyBeeperLevel)> {
    ticks
        .into_iter()
        .filter_map(|tick| state.tick_beeper().map(|level| (tick, level)))
        .collect()
}

pub(super) fn send_app_data_reply(
    state: &mut FloatOutBoyPackageState,
    telemetry: &impl vescpkg_rs::MotorTelemetry,
    now: TimestampTicks,
    packet: &[u8],
) -> (bool, std::vec::Vec<u8>) {
    let mut reply = std::vec::Vec::new();
    let handled = dispatch_app_data_with_telemetry(
        state,
        telemetry,
        &mut || now,
        &mut |bytes| {
            reply.extend_from_slice(bytes);
            true
        },
        packet,
    );
    (handled, reply)
}

pub(super) fn dispatch_app_data_with_telemetry(
    state: &mut FloatOutBoyPackageState,
    telemetry: &impl vescpkg_rs::MotorTelemetry,
    now: &mut impl FnMut() -> TimestampTicks,
    on_reply: &mut impl FnMut(&[u8]) -> bool,
    packet: &[u8],
) -> bool {
    let mut context = TestCallbackContext::new(state);
    let (handled, reply) = context.with_reply(|context, reply| {
        crate::package::callbacks::dispatch_app_data(context, telemetry, reply, packet, now)
    });
    if let Some(bytes) = reply.as_bytes() {
        let _ = on_reply(bytes);
    }
    handled
}

/// Compatibility adapter for state tests; all packet behavior runs through the
/// production phased callback dispatcher.
pub(crate) trait FloatOutBoyAppDataTestExt {
    fn dispatch_app_data_packet(
        &mut self,
        telemetry: &impl vescpkg_rs::MotorTelemetry,
        now: &mut impl FnMut() -> TimestampTicks,
        reply: &mut impl FnMut(&[u8]) -> bool,
        bytes: &[u8],
    ) -> bool;
    fn dispatch_app_data_command(
        &mut self,
        telemetry: &impl vescpkg_rs::MotorTelemetry,
        now: &mut impl FnMut() -> TimestampTicks,
        reply: &mut impl FnMut(&[u8]) -> bool,
        command: FloatOutBoyAppDataCommand,
        payload: &[u8],
    ) -> bool;
    fn dispatch_app_data_packet_with_runtime(
        &mut self,
        telemetry: &impl vescpkg_rs::MotorTelemetry,
        _imu: &impl vescpkg_rs::Imu,
        now: &mut impl FnMut() -> TimestampTicks,
        reply: &mut impl FnMut(&[u8]) -> bool,
        bytes: &[u8],
    ) -> bool;
}

impl FloatOutBoyAppDataTestExt for FloatOutBoyPackageState {
    fn dispatch_app_data_packet(
        &mut self,
        telemetry: &impl vescpkg_rs::MotorTelemetry,
        now: &mut impl FnMut() -> TimestampTicks,
        reply: &mut impl FnMut(&[u8]) -> bool,
        bytes: &[u8],
    ) -> bool {
        dispatch_app_data_with_telemetry(self, telemetry, now, reply, bytes)
    }

    fn dispatch_app_data_command(
        &mut self,
        telemetry: &impl vescpkg_rs::MotorTelemetry,
        now: &mut impl FnMut() -> TimestampTicks,
        reply: &mut impl FnMut(&[u8]) -> bool,
        command: FloatOutBoyAppDataCommand,
        payload: &[u8],
    ) -> bool {
        let mut packet = std::vec::Vec::with_capacity(payload.len() + 2);
        packet.push(FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID);
        packet.push(command.id());
        packet.extend_from_slice(payload);
        dispatch_app_data_with_telemetry(self, telemetry, now, reply, &packet)
    }

    fn dispatch_app_data_packet_with_runtime(
        &mut self,
        telemetry: &impl vescpkg_rs::MotorTelemetry,
        _imu: &impl vescpkg_rs::Imu,
        now: &mut impl FnMut() -> TimestampTicks,
        reply: &mut impl FnMut(&[u8]) -> bool,
        bytes: &[u8],
    ) -> bool {
        dispatch_app_data_with_telemetry(self, telemetry, now, reply, bytes)
    }
}

pub(crate) fn set_float_out_boy_custom_config_for_test(
    state: &mut FloatOutBoyPackageState,
    config: &[u8; crate::config::FLOAT_OUT_BOY_CONFIG_LEN],
) -> bool {
    TestCallbackContext::new(state)
        .set_custom_config::<
            super::FloatOutBoyCustomConfig,
            { crate::config::FLOAT_OUT_BOY_CONFIG_LEN },
        >(config)
        .is_ok()
}

pub(crate) trait FloatOutBoyFirmwareTestExt {
    fn with_zero_motor(self) -> Self;
    fn with_motor_erpm(self, erpm: f32) -> Self;
    fn with_motor_erpm_duty(self, erpm: f32, duty: f32) -> Self;
}

impl FloatOutBoyFirmwareTestExt for FirmwareTest {
    fn with_zero_motor(self) -> Self {
        self.with_motor_erpm_duty(0.0, 0.0)
    }

    fn with_motor_erpm(self, erpm: f32) -> Self {
        self.with_motor_erpm_duty(erpm, 0.0)
    }

    fn with_motor_erpm_duty(self, erpm: f32, duty: f32) -> Self {
        self.with_runtime_motor(
            ElectricalSpeed::new(Rpm::from_revolutions_per_minute(erpm)),
            VehicleSpeed::new(Speed::ZERO),
            TotalMotorCurrent::new(Current::ZERO),
            InputCurrent::new(Current::ZERO),
            DutyCycle::new(SignedRatio::from_ratio_const(duty)),
        )
    }
}

pub(crate) fn strip_of(
    order: crate::leds::FloatOutBoyLedStripOrder,
    count: u8,
) -> crate::leds::FloatOutBoyLedStripConfig {
    crate::leds::FloatOutBoyLedStripConfig {
        order,
        count,
        ..Default::default()
    }
}

use vescpkg_rs::{cos, sin};
