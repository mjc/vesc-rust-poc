#![cfg(feature = "test-support")]
#![allow(clippy::redundant_closure_for_method_calls)]

//! Public capability constructors stay independent of raw slot names.

use vescpkg_rs::{VescIfPresence, test_support::firmware_capabilities};
use vescpkg_rs_sys::VescIfAbi;

#[test]
fn package_callers_can_branch_on_subsystem_handles() {
    let words = [1_u32; VescIfAbi::FIELD_COUNT];
    let capabilities = firmware_capabilities(VescIfPresence::from_words(&words));

    assert!(capabilities.can_bus().is_ok());
    assert!(capabilities.nvm().is_ok());
    assert!(capabilities.inputs().is_ok());
    assert!(capabilities.require_inputs().is_ok());
    assert!(capabilities.audio().is_ok());
    assert!(capabilities.uart().is_ok());
    assert!(capabilities.settings().is_ok());
    assert!(capabilities.imu().is_ok());
    assert!(capabilities.advanced_foc().is_ok());
    assert!(capabilities.motor().is_ok());
    assert!(capabilities.motor_telemetry().is_ok());
}

#[test]
fn package_advanced_foc_construction_reports_a_missing_slot() {
    let mut words = vec![1_u32; VescIfAbi::FIELD_COUNT];
    words[VescIfAbi::FOC_SET_OPENLOOP_DUTY.slot_index()] = 0;
    let capabilities = firmware_capabilities(VescIfPresence::from_words(&words));

    assert_eq!(
        capabilities.advanced_foc().err().map(|error| error.slot()),
        Some(VescIfAbi::FOC_SET_OPENLOOP_DUTY)
    );
}

#[test]
fn package_imu_construction_reports_a_missing_required_slot() {
    let mut words = vec![1_u32; VescIfAbi::FIELD_COUNT];
    words[VescIfAbi::IMU_GET_MAG.slot_index()] = 0;
    let capabilities = firmware_capabilities(VescIfPresence::from_words(&words));

    assert_eq!(
        capabilities.imu().err().map(|error| error.slot()),
        Some(VescIfAbi::IMU_GET_MAG)
    );

    words[VescIfAbi::IMU_GET_MAG.slot_index()] = 1;
    words[VescIfAbi::IMU_SET_READ_CALLBACK.slot_index()] = 0;
    let capabilities = firmware_capabilities(VescIfPresence::from_words(&words));
    assert_eq!(
        capabilities.imu().err().map(|error| error.slot()),
        Some(VescIfAbi::IMU_SET_READ_CALLBACK)
    );
}

#[test]
fn package_motor_construction_reports_a_missing_required_slot() {
    let mut words = vec![1_u32; VescIfAbi::FIELD_COUNT];
    words[VescIfAbi::MC_SET_CURRENT.slot_index()] = 0;
    let capabilities = firmware_capabilities(VescIfPresence::from_words(&words));

    assert_eq!(
        capabilities.motor().err().map(|error| error.slot()),
        Some(VescIfAbi::MC_SET_CURRENT)
    );
    assert!(capabilities.motor_telemetry().is_ok());

    words[VescIfAbi::MC_SET_CURRENT.slot_index()] = 1;
    words[VescIfAbi::MC_SELECT_MOTOR_THREAD.slot_index()] = 0;
    let capabilities = firmware_capabilities(VescIfPresence::from_words(&words));
    assert_eq!(
        capabilities.motor().err().map(|error| error.slot()),
        Some(VescIfAbi::MC_SELECT_MOTOR_THREAD)
    );

    words[VescIfAbi::MC_SELECT_MOTOR_THREAD.slot_index()] = 1;
    words[VescIfAbi::MC_MOTOR_NOW.slot_index()] = 0;
    let capabilities = firmware_capabilities(VescIfPresence::from_words(&words));
    assert_eq!(
        capabilities.motor().err().map(|error| error.slot()),
        Some(VescIfAbi::MC_MOTOR_NOW)
    );

    words[VescIfAbi::MC_MOTOR_NOW.slot_index()] = 1;
    words[VescIfAbi::MC_SET_PWM_CALLBACK.slot_index()] = 0;
    let capabilities = firmware_capabilities(VescIfPresence::from_words(&words));
    assert!(capabilities.motor().is_ok());
}

#[test]
fn firmware_and_contexts_expose_live_capabilities_and_effect_handles() {
    use vescpkg_rs::{
        AppDataHandler, AppDataPacket, AppDataReply, EepromWord, EepromWordOffset,
        PackageRuntimeState, PackageStateStore, StatefulCallbackContext,
    };

    const EXPECTED: EepromWord = EepromWord::from_u32(0x1234_5678);
    struct CallbackState {
        saw_nvm_missing: bool,
        saw_expected_eeprom: bool,
    }
    static CALLBACK_STATE: PackageStateStore<CallbackState> = PackageStateStore::new();
    impl PackageRuntimeState for CallbackState {
        fn runtime_store() -> &'static PackageStateStore<Self> {
            &CALLBACK_STATE
        }
    }
    struct Callback;
    impl AppDataHandler for Callback {
        type State = CallbackState;

        fn handle(
            context: &mut StatefulCallbackContext<'_, Self::State>,
            _packet: AppDataPacket<'_>,
            _reply: &mut AppDataReply<'_>,
        ) {
            let missing_nvm = context.firmware().capabilities().nvm().is_err();
            let eeprom_matches = context.with_effects(|effects| {
                let address = EepromWordOffset::from_index(0);
                effects.eeprom().read(address) == Some(EXPECTED)
            });
            context.with_state_mut(|state| {
                state.saw_nvm_missing = missing_nvm;
                state.saw_expected_eeprom = eeprom_matches;
            });
        }
    }

    let firmware = vescpkg_rs::test_support::FirmwareTest::new();
    assert!(firmware.capabilities().can_bus().is_ok());
    assert!(firmware.capabilities().nvm().is_ok());
    assert!(firmware.capabilities().settings().is_ok());

    firmware.set_can_available(false);
    assert_eq!(
        firmware.capabilities().can_bus().unwrap_err().slot(),
        VescIfAbi::CAN_TRANSMIT_SID
    );

    let mut words = [1_u32; VescIfAbi::FIELD_COUNT];
    words[VescIfAbi::READ_NVM.slot_index()] = 0;
    firmware.set_presence(VescIfPresence::from_words(&words));
    assert_eq!(
        firmware.capabilities().nvm().unwrap_err().slot(),
        VescIfAbi::READ_NVM
    );
    assert!(firmware.capabilities().can_bus().is_ok());

    let mut info = vescpkg_rs::test_support::LoaderInfo::new();
    let start = vescpkg_rs::test_support::package_start(&mut info);
    assert_eq!(
        start.firmware().capabilities().nvm().unwrap_err().slot(),
        VescIfAbi::READ_NVM
    );

    let address = EepromWordOffset::from_index(0);
    firmware.with_effects(|effects| {
        assert_eq!(
            effects.firmware().capabilities().nvm().unwrap_err().slot(),
            VescIfAbi::READ_NVM
        );
        assert!(effects.eeprom().write(address, EXPECTED).is_ok());
        assert_eq!(effects.eeprom().read(address), Some(EXPECTED));
        assert!(effects.settings().motor_current_max().current().as_amps() > 0.0);
    });

    let mut state = CallbackState {
        saw_nvm_missing: false,
        saw_expected_eeprom: false,
    };
    let guard =
        vescpkg_rs::test_support::install_state(&CALLBACK_STATE, &mut state).expect("installed");
    assert!(vescpkg_rs::test_support::invoke_stateful_app_data_handler::<Callback>(&[]));
    drop(guard);
    assert!(state.saw_nvm_missing);
    assert!(state.saw_expected_eeprom);

    firmware.set_presence(VescIfPresence::empty());
    assert_eq!(firmware.capabilities().presence(), VescIfPresence::empty());
    assert!(firmware.capabilities().motor().is_err());
}
