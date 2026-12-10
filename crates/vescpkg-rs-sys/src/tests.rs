#![allow(clippy::float_cmp, unused_imports)]

use crate::{
    AbiError, CfgParam, FaultCode, HardwareType, ImageOffset, LbmValue, LibInfo, LibInfoAbi,
    MutablePacket, NativeAddress, NativeImage, OwnedFirmwareAllocation, Stm32AbiRevision,
    VescIfAbi, VescIfCapabilities, VescIfSlot, VescIfSlotFamily, VescIfSlotKind,
    VescIfSlotNullability, VescIfSlotSafety, VescIfSubsystem, VescPin, VescPinMode,
};
use core::ffi::c_char;
use std::vec;

#[test]
fn native_image_rebases_image_data_offsets() {
    let image = NativeImage::new(0x2000);

    assert_eq!(image.rebase_addr(0x61), Some(0x2061));
    assert_eq!(image.base_addr(), NativeAddress(0x2000));
    assert_eq!(image.base_addr().get(), 0x2000);
    assert_eq!(
        image.rebase_offset(ImageOffset::new(0x61)),
        Some(NativeAddress(0x2061))
    );
    assert_eq!(
        image
            .rebase_offset(ImageOffset::new(0x61))
            .map(NativeAddress::get),
        Some(0x2061)
    );
    assert_eq!(
        image
            .rebase_ptr(0x1df as *const c_char)
            .map(|ptr| ptr as usize),
        Some(0x21df)
    );
    assert_eq!(NativeImage::new(1).rebase_addr(usize::MAX), None);
}

#[test]
fn native_image_resolves_relative_and_loaded_code_addresses() {
    let image = NativeImage::new(0x2000);

    assert_eq!(image.resolve_addr(0x61), 0x2061);
    assert_eq!(image.resolve_addr(0x2061), 0x2061);
}

#[test]
fn native_image_from_info_uses_loader_base_addr() {
    let info = LibInfo {
        stop_fun: None,
        arg: core::ptr::null_mut(),
        base_addr: 0x3000,
    };

    assert_eq!(
        NativeImage::from_info(&info).base_addr(),
        NativeAddress(0x3000)
    );
}

#[test]
fn lib_info_abi_constants_match_the_vesc_native_loader_layout() {
    assert_eq!(LibInfoAbi::STOP_FUN_OFFSET, 0);
    assert_eq!(LibInfoAbi::ARG_OFFSET, 4);
    assert_eq!(LibInfoAbi::BASE_ADDR_OFFSET, 8);
    assert_eq!(LibInfoAbi::SIZE, 12);
    assert_eq!(LibInfoAbi::ALIGN, 4);
}

#[test]
fn lib_info_abi_exposes_a_target_layout_assertion() {
    assert_eq!(LibInfoAbi::SIZE, 12);
    assert_eq!(LibInfoAbi::ALIGN, 4);
}

#[test]
fn lib_info_repr_c_layout_scales_with_the_compilation_pointer_width() {
    let pointer_size = core::mem::size_of::<usize>();

    assert_eq!(core::mem::size_of::<LibInfo>(), pointer_size * 3);
    assert_eq!(core::mem::align_of::<LibInfo>(), pointer_size);
    assert_eq!(core::mem::offset_of!(LibInfo, stop_fun), 0);
    assert_eq!(core::mem::offset_of!(LibInfo, arg), pointer_size);
    assert_eq!(core::mem::offset_of!(LibInfo, base_addr), pointer_size * 2);
}

#[test]
fn raw_vesc_if_table_covers_the_current_vesc_firmware_header() {
    let pointer_size = core::mem::size_of::<usize>();
    let table_size = core::mem::size_of::<crate::raw::VescIf>();

    assert_eq!(core::mem::align_of::<crate::raw::VescIf>(), pointer_size);
    assert_eq!(
        core::mem::offset_of!(crate::raw::VescIf, lbm_enc_sym_true),
        core::mem::offset_of!(crate::raw::VescIf, lbm_enc_sym_nil) + 4
    );
    assert_eq!(
        core::mem::offset_of!(crate::raw::VescIf, lbm_is_symbol_nil),
        core::mem::offset_of!(crate::raw::VescIf, lbm_enc_sym_merror) + 8
    );
    assert_eq!(
        table_size,
        core::mem::offset_of!(crate::raw::VescIf, store_eeprom_vars) + pointer_size
    );
}

#[test]
fn raw_vesc_if_mock_function_slots_have_pointer_layout() {
    let pointer_size = core::mem::size_of::<usize>();
    assert_eq!(
        core::mem::size_of::<Option<unsafe extern "C" fn()>>(),
        pointer_size
    );
    assert_eq!(
        core::mem::align_of::<Option<unsafe extern "C" fn()>>(),
        pointer_size
    );
}

#[test]
fn concrete_abi_types_match_the_pinned_stm32_word_layout() {
    let pointer_size = core::mem::size_of::<usize>();
    assert_eq!(core::mem::size_of::<crate::raw::EepromVar>(), 4);
    assert_eq!(
        core::mem::size_of::<crate::raw::LbmFlatValue>(),
        pointer_size + 8
    );
    assert_eq!(
        core::mem::size_of::<crate::raw::LbmArrayHeader>(),
        pointer_size + 8
    );
    assert_eq!(core::mem::size_of::<crate::raw::CanStatusMsg>(), 20);
    assert_eq!(core::mem::size_of::<crate::raw::CanStatusMsg2>(), 16);
    assert_eq!(core::mem::size_of::<crate::raw::CanStatusMsg3>(), 16);
    assert_eq!(core::mem::size_of::<crate::raw::CanStatusMsg4>(), 24);
    assert_eq!(core::mem::size_of::<crate::raw::CanStatusMsg5>(), 16);
    assert_eq!(core::mem::size_of::<crate::raw::CanStatusMsg6>(), 24);
    assert_eq!(core::mem::size_of::<crate::raw::GnssData>(), 40);
    assert_eq!(core::mem::size_of::<crate::raw::AttitudeInfo>(), 52);
    assert_eq!(core::mem::size_of::<crate::raw::RemoteState>(), 16);
    let packet_size = pointer_size * 2 + 12 + (512 + 8) * 2;
    assert_eq!(
        core::mem::size_of::<crate::raw::PacketState>(),
        packet_size.div_ceil(pointer_size) * pointer_size
    );
    assert_eq!(core::mem::offset_of!(crate::raw::GnssData, last_update), 36);
    assert_eq!(
        core::mem::offset_of!(crate::raw::AttitudeInfo, initialUpdateDone),
        32
    );
}

#[test]
fn eeprom_values_preserve_the_generated_union_bits() {
    let unsigned = crate::raw::EepromVar {
        as_u32: 0xfeed_beef,
    };
    assert_eq!(unsafe { unsigned.as_u32 }, 0xfeed_beef);

    let signed = crate::raw::EepromVar { as_i32: -42 };
    assert_eq!(unsafe { signed.as_i32 }, -42);

    let floating = crate::raw::EepromVar { as_float: 12.5 };
    assert_eq!(unsafe { floating.as_float }, 12.5);
}

#[test]
fn vesc_if_slot_constants_name_the_package_header_offsets() {
    assert_eq!(VescIfAbi::BASE_ADDR, NativeAddress(0x1000_f800));
    assert_eq!(VescIfAbi::FIELD_COUNT, VescIfAbi::ALL_SLOTS.len());

    assert!(VescIfAbi::ALL_SLOTS.contains(&VescIfAbi::SLEEP_US));
    assert!(VescIfAbi::ALL_SLOTS.contains(&VescIfAbi::FOC_GET_ID));
    assert!(VescIfAbi::ALL_SLOTS.contains(&VescIfAbi::THREAD_SET_PRIORITY));
    assert_eq!(VescIfAbi::CAN_GET_STATUS_MSG_INDEX.slot_index(), 75);
    assert_eq!(VescIfAbi::SHUTDOWN_DISABLE.slot_index(), 252);
}
#[test]
fn vesc_if_slot_reports_firmware_offsets() {
    let slot = VescIfSlot::new("custom", 64);

    assert_eq!(slot.name(), "custom");
    assert_eq!(slot.vesc32_byte_offset(), 64);
    assert_eq!(slot.slot_index(), 16);
}

#[test]
fn newtypes_wrap_the_expected_scalar_shapes() {
    assert_eq!(
        core::mem::size_of::<MutablePacket<'_>>(),
        core::mem::size_of::<&mut [u8]>()
    );
    assert_eq!(
        core::mem::size_of::<OwnedFirmwareAllocation<u8>>(),
        core::mem::size_of::<*mut u8>()
    );
    assert_eq!(
        core::mem::size_of::<LbmValue>(),
        core::mem::size_of::<u32>()
    );
    assert_eq!(core::mem::size_of::<VescPin>(), core::mem::size_of::<u32>());
    assert_eq!(
        core::mem::size_of::<VescPinMode>(),
        core::mem::size_of::<u32>()
    );
    assert_eq!(
        core::mem::size_of::<HardwareType>(),
        core::mem::size_of::<u32>()
    );
    assert_eq!(
        core::mem::size_of::<CfgParam>(),
        core::mem::size_of::<u32>()
    );
    assert_eq!(
        core::mem::size_of::<FaultCode>(),
        core::mem::size_of::<u32>()
    );
    assert_eq!(
        core::mem::size_of::<ImageOffset>(),
        core::mem::size_of::<usize>()
    );
    assert_eq!(
        core::mem::size_of::<NativeAddress>(),
        core::mem::size_of::<usize>()
    );
}

#[test]
fn transparent_wrappers_expose_raw_tuple_fields() {
    let mut mut_raw = [4_u8, 5, 6];
    {
        let packet = MutablePacket(&mut mut_raw);
        packet.0[0] = 9;
    }
    assert_eq!(mut_raw[0], 9);
    assert_eq!(LbmValue(0x1234).0, 0x1234);
    assert_eq!(HardwareType::VESC.raw(), 0);
    assert_eq!(FaultCode::NONE.raw(), 0);
    assert_eq!(VescPin::COMM_RX.raw(), 0);
    assert_eq!(VescPin::SWDIO.raw(), 2);
    assert_eq!(VescPinMode::INPUT_NOPULL.raw(), 0);
    assert_eq!(VescPinMode::OUTPUT.raw(), 3);
    assert_eq!(CfgParam::L_CURRENT_MAX.raw(), 0);
}

#[test]
fn vesc_if_manifest_matches_generated_header_descriptors() {
    assert_eq!(crate::c_vesc_if::FIELD_COUNT, VescIfAbi::FIELD_COUNT);
    assert_eq!(VescIfAbi::FIELD_COUNT, 255);
    assert_eq!(VescIfAbi::CALLABLE_SLOT_COUNT, 250);
    assert_eq!(VescIfAbi::ALL_SLOTS.len(), VescIfAbi::FIELD_COUNT);
    assert_eq!(VescIfAbi::ALL_ENTRIES.len(), VescIfAbi::FIELD_COUNT);
    assert_eq!(
        VescIfAbi::SOURCE_REPOSITORY,
        "https://github.com/vedderb/bldc"
    );
    assert_eq!(
        VescIfAbi::SOURCE_COMMIT,
        "0fc12dab64f2c06c2801bfdebf61256b0989ee06"
    );
    assert_eq!(VescIfAbi::SOURCE_HEADER, "lispBM/c_libs/vesc_c_if.h");
    assert_eq!(VescIfAbi::ALL_SLOTS[0].name(), "lbm_add_extension");
    assert_eq!(VescIfAbi::ALL_SLOTS[253].name(), "foc_set_fw_override");
    assert_eq!(VescIfAbi::ALL_SLOTS[254].name(), "store_eeprom_vars");
    assert_eq!(
        VescIfAbi::ALL_SLOTS[0].minimum_revision(),
        Stm32AbiRevision::Base
    );
    assert_eq!(
        VescIfAbi::ALL_SLOTS[VescIfAbi::BASE_SLOT_COUNT].minimum_revision(),
        Stm32AbiRevision::Firmware605
    );
    assert_eq!(
        VescIfAbi::ALL_SLOTS[VescIfAbi::FIRMWARE_605_SLOT_COUNT].minimum_revision(),
        Stm32AbiRevision::Firmware606
    );
    assert_eq!(
        VescIfAbi::ALL_SLOTS[VescIfAbi::FIRMWARE_606_SLOT_COUNT].minimum_revision(),
        Stm32AbiRevision::Firmware700
    );
    assert!(
        VescIfAbi::ALL_SLOTS
            .iter()
            .all(|slot| slot.header_line() > 0)
    );
    assert_eq!(VescIfAbi::GET_REMOTE_STATE.header_line(), 605);
    let header = include_str!("../vendor/vesc_pkg_lib/vesc_c_if.h");
    for slot in VescIfAbi::ALL_SLOTS {
        let source = header
            .lines()
            .nth(slot.header_line() - 1)
            .expect("manifest source line must exist");
        assert!(
            source
                .split(|character: char| { !character.is_ascii_alphanumeric() && character != '_' })
                .any(|word| word == slot.name()),
            "manifest source anchor for {} points at: {source}",
            slot.name()
        );
    }

    for (index, (slot, entry)) in VescIfAbi::ALL_SLOTS
        .iter()
        .zip(VescIfAbi::ALL_ENTRIES.iter())
        .enumerate()
    {
        assert_eq!(slot.slot_index(), index);
        assert_eq!(entry.slot(), *slot);
        assert_eq!(entry.c_decl(), slot.name());
        assert_eq!(entry.since(), slot.minimum_revision());
    }
    assert_eq!(VescIfAbi::ALL_ENTRIES[0].kind(), VescIfSlotKind::Function);
    let scalar = VescIfAbi::ALL_ENTRIES
        .iter()
        .find(|entry| entry.slot().name() == "lbm_enc_sym_nil")
        .expect("bindgen scalar slot");
    assert_eq!(scalar.kind(), VescIfSlotKind::Scalar);
    assert_eq!(
        VescIfAbi::ALL_ENTRIES
            .iter()
            .filter(|entry| entry.is_callable())
            .count(),
        VescIfAbi::CALLABLE_SLOT_COUNT
    );
}

#[test]
fn vesc_if_manifest_presence_gate_distinguishes_callable_holes_from_scalars() {
    for (index, entry) in VescIfAbi::ALL_ENTRIES.iter().enumerate() {
        let mut words = [1_u32; VescIfAbi::FIELD_COUNT];
        words[index] = 0;
        let presence = crate::VescIfPresence::from_words(&words);

        if entry.is_callable() {
            assert!(
                !presence.contains_index(index),
                "callable slot {index} must be absent"
            );
            assert_eq!(entry.kind(), VescIfSlotKind::Function);
        } else {
            assert!(
                presence.contains_index(index),
                "scalar slot {index} must remain present"
            );
            assert_eq!(entry.kind(), VescIfSlotKind::Scalar);
        }
    }
}

#[test]
fn vesc_if_manifest_retains_bindgen_signature_metadata() {
    assert!(
        VescIfAbi::ALL_ENTRIES
            .iter()
            .all(|entry| !entry.signature().is_empty())
    );
    assert!(
        VescIfAbi::ALL_ENTRIES
            .iter()
            .any(|entry| entry.signature().contains("fn"))
    );
    assert_eq!(VescIfAbi::ALL_ENTRIES[0].signature(), "load_extension_fptr");
    assert!(
        VescIfAbi::ALL_ENTRIES
            .iter()
            .all(|entry| entry.family() == VescIfSlotFamily::Stm32)
    );
    assert_eq!(
        VescIfAbi::ALL_ENTRIES[0].nullability(),
        VescIfSlotNullability::NullableFunction
    );
    assert_eq!(
        VescIfAbi::ALL_ENTRIES
            .iter()
            .find(|entry| entry.slot().name() == "lbm_enc_sym_nil")
            .expect("scalar manifest entry")
            .safety(),
        VescIfSlotSafety::ScalarWord
    );
}

#[test]
fn generated_raw_resolvers_cover_every_callable_manifest_entry() {
    assert_eq!(VescIfAbi::RAW_SHIM_COUNT, VescIfAbi::CALLABLE_SLOT_COUNT);
    assert_eq!(VescIfAbi::RAW_SHIM_SLOTS.len(), VescIfAbi::RAW_SHIM_COUNT);
    assert_eq!(
        VescIfAbi::RAW_SHIM_SIGNATURES.len(),
        VescIfAbi::RAW_SHIM_COUNT
    );

    let mut callable_index = 0;
    for entry in VescIfAbi::ALL_ENTRIES {
        if entry.is_callable() {
            assert_eq!(VescIfAbi::RAW_SHIM_SLOTS[callable_index], entry.slot());
            assert_eq!(
                VescIfAbi::RAW_SHIM_SIGNATURES[callable_index],
                entry.signature()
            );
            callable_index += 1;
        }
    }
    assert_eq!(callable_index, VescIfAbi::RAW_SHIM_COUNT);

    let table = crate::test_support::empty_table();
    crate::test_support::with_table(&table, || unsafe {
        assert!(crate::raw::resolve_lbm_add_extension().is_none());
        assert!(crate::raw::resolve_mc_set_duty().is_none());
        assert!(crate::raw::resolve_shutdown_disable().is_none());
    });
}

#[test]
fn vesc_if_presence_tracks_holes_and_profiles_from_observed_words() {
    let mut words = [1_u32; VescIfAbi::FIELD_COUNT];
    words[VescIfAbi::SYSTEM_TIME_TICKS.slot_index()] = 0;
    words[VescIfAbi::THREAD_SET_PRIORITY.slot_index()] = 0;

    let presence = crate::VescIfPresence::from_words(&words);
    assert!(presence.contains(VescIfAbi::LBM_ADD_EXTENSION));
    assert!(!presence.contains(VescIfAbi::SYSTEM_TIME_TICKS));
    assert!(!presence.supports_revision(Stm32AbiRevision::Firmware605));
    assert_eq!(presence.revision(), Stm32AbiRevision::Base);

    let base_words = [1_u32; VescIfAbi::BASE_SLOT_COUNT];
    let base_presence = crate::VescIfPresence::from_words(&base_words);
    assert!(base_presence.supports_revision(Stm32AbiRevision::Base));
    assert_eq!(base_presence.revision(), Stm32AbiRevision::Base);

    assert_eq!(
        base_presence.require("thread priority", VescIfAbi::THREAD_SET_PRIORITY),
        Err(AbiError::MissingRequired {
            capability: "thread priority",
            slot: VescIfAbi::THREAD_SET_PRIORITY,
        })
    );
    assert_eq!(
        base_presence.optional("thread priority", VescIfAbi::THREAD_SET_PRIORITY),
        Err(AbiError::Unsupported {
            capability: "thread priority",
            slot: VescIfAbi::THREAD_SET_PRIORITY,
        })
    );

    let mut stock_700_words = [1_u32; VescIfAbi::FIELD_COUNT];
    stock_700_words[VescIfAbi::STORE_EEPROM_VARS.slot_index()] = 0;
    let stock_700 = crate::VescIfPresence::from_words(&stock_700_words);
    assert!(stock_700.supports_revision(Stm32AbiRevision::Firmware700));
    assert_eq!(stock_700.revision(), Stm32AbiRevision::Firmware700);
    assert!(!stock_700.contains(VescIfAbi::STORE_EEPROM_VARS));
}

#[test]
fn vesc_if_capabilities_expose_named_subsystems_without_raw_slot_names() {
    let mut words = vec![0; VescIfAbi::FIELD_COUNT];
    words[VescIfAbi::GET_REMOTE_STATE.slot_index()] = 1;
    words[VescIfAbi::TIMEOUT_RESET.slot_index()] = 1;
    words[VescIfAbi::TIMEOUT_HAS_TIMEOUT.slot_index()] = 1;
    words[VescIfAbi::TIMEOUT_SECS_SINCE_UPDATE.slot_index()] = 1;
    for slot in [
        VescIfAbi::CAN_TRANSMIT_SID,
        VescIfAbi::CAN_TRANSMIT_EID,
        VescIfAbi::CAN_SEND_BUFFER,
        VescIfAbi::CAN_SET_SID_CB,
        VescIfAbi::CAN_SET_EID_CB,
        VescIfAbi::CAN_PING,
        VescIfAbi::CAN_SET_DUTY,
        VescIfAbi::CAN_SET_CURRENT,
        VescIfAbi::CAN_SET_CURRENT_OFF_DELAY,
        VescIfAbi::CAN_SET_CURRENT_BRAKE,
        VescIfAbi::CAN_SET_RPM,
        VescIfAbi::CAN_SET_POS,
        VescIfAbi::CAN_SET_CURRENT_REL,
        VescIfAbi::CAN_SET_CURRENT_REL_OFF_DELAY,
        VescIfAbi::CAN_SET_CURRENT_BRAKE_REL,
        VescIfAbi::CAN_GET_STATUS_MSG_INDEX,
        VescIfAbi::CAN_GET_STATUS_MSG_ID,
        VescIfAbi::CAN_GET_STATUS_MSG_2_INDEX,
        VescIfAbi::CAN_GET_STATUS_MSG_2_ID,
        VescIfAbi::CAN_GET_STATUS_MSG_3_INDEX,
        VescIfAbi::CAN_GET_STATUS_MSG_3_ID,
        VescIfAbi::CAN_GET_STATUS_MSG_4_INDEX,
        VescIfAbi::CAN_GET_STATUS_MSG_4_ID,
        VescIfAbi::CAN_GET_STATUS_MSG_5_INDEX,
        VescIfAbi::CAN_GET_STATUS_MSG_5_ID,
        VescIfAbi::CAN_GET_STATUS_MSG_6_INDEX,
        VescIfAbi::CAN_GET_STATUS_MSG_6_ID,
    ] {
        words[slot.slot_index()] = 1;
    }
    for slot in [
        VescIfAbi::READ_NVM,
        VescIfAbi::WRITE_NVM,
        VescIfAbi::WIPE_NVM,
    ] {
        words[slot.slot_index()] = 1;
    }
    let capabilities = VescIfCapabilities::new(crate::VescIfPresence::from_words(&words));

    assert_eq!(
        capabilities.inputs().unwrap().subsystem(),
        VescIfSubsystem::Inputs
    );
    assert_eq!(
        capabilities.require_inputs().unwrap().subsystem(),
        VescIfSubsystem::Inputs
    );
    assert_eq!(
        capabilities.can().unwrap().subsystem(),
        VescIfSubsystem::Can
    );
    assert_eq!(
        capabilities.nvm().unwrap().subsystem(),
        VescIfSubsystem::Nvm
    );
    assert_eq!(capabilities.imu().unwrap_err().capability(), "IMU");
    assert_eq!(capabilities.audio().unwrap_err().capability(), "FOC audio");
    assert_eq!(capabilities.uart().unwrap_err().capability(), "UART");
    assert_eq!(
        capabilities.settings().unwrap_err().capability(),
        "settings"
    );

    words[VescIfAbi::CAN_SET_RPM.slot_index()] = 0;
    words[VescIfAbi::WRITE_NVM.slot_index()] = 0;
    let partial = VescIfCapabilities::new(crate::VescIfPresence::from_words(&words));
    assert_eq!(partial.can().unwrap_err().slot(), VescIfAbi::CAN_SET_RPM);
    assert_eq!(partial.nvm().unwrap_err().slot(), VescIfAbi::WRITE_NVM);
}

#[test]
fn vesc_if_capabilities_require_the_complete_motor_surface() {
    let mut words = vec![1_u32; VescIfAbi::FIELD_COUNT];
    let capabilities = VescIfCapabilities::new(crate::VescIfPresence::from_words(&words));

    assert_eq!(
        capabilities.motor().unwrap().subsystem(),
        VescIfSubsystem::Motor
    );
    assert_eq!(
        capabilities.motor_telemetry().unwrap().subsystem(),
        VescIfSubsystem::MotorTelemetry
    );

    words[VescIfAbi::MC_GET_RPM.slot_index()] = 0;
    let missing = VescIfCapabilities::new(crate::VescIfPresence::from_words(&words));
    assert_eq!(
        missing.motor_telemetry().unwrap_err().slot(),
        VescIfAbi::MC_GET_RPM
    );
    assert!(missing.motor().is_ok());

    words[VescIfAbi::MC_GET_RPM.slot_index()] = 1;
    words[VescIfAbi::MC_SELECT_MOTOR_THREAD.slot_index()] = 0;
    let missing_selector = VescIfCapabilities::new(crate::VescIfPresence::from_words(&words));
    assert_eq!(
        missing_selector.motor().unwrap_err().slot(),
        VescIfAbi::MC_SELECT_MOTOR_THREAD
    );

    words[VescIfAbi::MC_SELECT_MOTOR_THREAD.slot_index()] = 1;
    words[VescIfAbi::MC_SET_PWM_CALLBACK.slot_index()] = 0;
    let without_optional_pwm = VescIfCapabilities::new(crate::VescIfPresence::from_words(&words));
    assert_eq!(
        without_optional_pwm.motor().unwrap().subsystem(),
        VescIfSubsystem::Motor
    );
}

#[test]
fn vesc_if_capabilities_accept_the_complete_imu_surface() {
    let mut words = vec![0; VescIfAbi::FIELD_COUNT];
    for slot in [
        VescIfAbi::IMU_STARTUP_DONE,
        VescIfAbi::IMU_GET_ROLL,
        VescIfAbi::IMU_GET_PITCH,
        VescIfAbi::IMU_GET_YAW,
        VescIfAbi::IMU_GET_RPY,
        VescIfAbi::IMU_GET_ACCEL,
        VescIfAbi::IMU_GET_GYRO,
        VescIfAbi::IMU_GET_MAG,
        VescIfAbi::IMU_DEROTATE,
        VescIfAbi::IMU_GET_ACCEL_DEROTATED,
        VescIfAbi::IMU_GET_GYRO_DEROTATED,
        VescIfAbi::IMU_GET_QUATERNIONS,
        VescIfAbi::IMU_GET_CALIBRATION,
        VescIfAbi::IMU_SET_YAW,
        VescIfAbi::IMU_SET_READ_CALLBACK,
    ] {
        words[slot.slot_index()] = 1;
    }
    let capabilities = VescIfCapabilities::new(crate::VescIfPresence::from_words(&words));

    assert_eq!(
        capabilities.imu().unwrap().subsystem(),
        VescIfSubsystem::Imu
    );
    words[VescIfAbi::IMU_GET_MAG.slot_index()] = 0;
    let missing = VescIfCapabilities::new(crate::VescIfPresence::from_words(&words));
    assert_eq!(missing.imu().unwrap_err().slot(), VescIfAbi::IMU_GET_MAG);
}

#[test]
fn vesc_if_capabilities_accept_the_complete_advanced_foc_surface() {
    let mut words = vec![0; VescIfAbi::FIELD_COUNT];
    for slot in [
        VescIfAbi::FOC_SET_OPENLOOP_CURRENT,
        VescIfAbi::FOC_SET_OPENLOOP_PHASE,
        VescIfAbi::FOC_SET_OPENLOOP_DUTY,
        VescIfAbi::FOC_SET_OPENLOOP_DUTY_PHASE,
    ] {
        words[slot.slot_index()] = 1;
    }
    let capabilities = VescIfCapabilities::new(crate::VescIfPresence::from_words(&words));

    assert_eq!(
        capabilities.advanced_foc().unwrap().subsystem(),
        VescIfSubsystem::AdvancedFoc
    );
    words[VescIfAbi::FOC_SET_OPENLOOP_PHASE.slot_index()] = 0;
    let missing = VescIfCapabilities::new(crate::VescIfPresence::from_words(&words));
    assert_eq!(
        missing.advanced_foc().unwrap_err().slot(),
        VescIfAbi::FOC_SET_OPENLOOP_PHASE
    );
}

#[test]
fn vesc_if_capabilities_keep_required_checks_and_revision_observations_separate() {
    let mut words = [1_u32; VescIfAbi::FIELD_COUNT];
    words[VescIfAbi::CAN_TRANSMIT_SID.slot_index()] = 0;
    words[VescIfAbi::THREAD_SET_PRIORITY.slot_index()] = 0;
    let capabilities = VescIfCapabilities::new(crate::VescIfPresence::from_words(&words));

    assert_eq!(
        capabilities.require_can().unwrap_err(),
        AbiError::MissingRequired {
            capability: "CAN",
            slot: VescIfAbi::CAN_TRANSMIT_SID,
        }
    );
    let error = capabilities.require_can().unwrap_err();
    assert_eq!(error.capability(), "CAN");
    assert_eq!(error.slot(), VescIfAbi::CAN_TRANSMIT_SID);
    assert_eq!(capabilities.revision(), Stm32AbiRevision::UnknownCompatible);
    assert!(capabilities.require_settings().is_ok());
}

#[test]
fn settings_capability_requires_the_complete_live_and_persisted_surface() {
    let mut words = [0_u32; VescIfAbi::FIELD_COUNT];
    for slot in [
        VescIfAbi::GET_CFG_FLOAT,
        VescIfAbi::GET_CFG_INT,
        VescIfAbi::SET_CFG_FLOAT,
        VescIfAbi::SET_CFG_INT,
    ] {
        words[slot.slot_index()] = 1;
    }
    let capabilities = VescIfCapabilities::new(crate::VescIfPresence::from_words(&words));

    assert_eq!(
        capabilities.settings().unwrap_err().slot(),
        VescIfAbi::STORE_CFG
    );
}

#[test]
fn vesc_if_presence_from_reads_bounded_32bit_words() {
    let mut words = [1_u32; VescIfAbi::FIELD_COUNT];
    words[VescIfAbi::LBM_ENC_SYM_NIL.slot_index()] = 0;
    words[VescIfAbi::READ_NVM.slot_index()] = 0;

    let empty = unsafe { crate::raw::vesc_if_presence_from(0, 0) };
    assert_eq!(empty, crate::VescIfPresence::empty());

    let base = words.as_ptr().expose_provenance();
    let bounded = unsafe { crate::raw::vesc_if_presence_from(base, VescIfAbi::BASE_SLOT_COUNT) };
    assert!(bounded.contains(VescIfAbi::LBM_ENC_SYM_NIL));
    assert!(!bounded.contains(VescIfAbi::READ_NVM));
    assert!(!bounded.contains(VescIfAbi::SYSTEM_TIME_TICKS));

    let full = unsafe { crate::raw::vesc_if_presence_from(base, VescIfAbi::FIELD_COUNT + 8) };
    assert!(full.contains(VescIfAbi::LBM_ENC_SYM_NIL));
    assert!(!full.contains(VescIfAbi::READ_NVM));
    assert!(full.contains(VescIfAbi::SYSTEM_TIME_TICKS));
}
