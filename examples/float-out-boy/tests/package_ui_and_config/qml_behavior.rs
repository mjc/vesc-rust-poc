use crate::qml_harness::{FLOAT_OUT_BOY_QML, run_node_script};
use float_out_boy_protocol::trail::{
    FLOAT_OUT_BOY_PACKAGE_ID, GET_TRAIL_CONFIG_COMMAND, TrailConfigV1, TrailConfigWriteMode,
    TrailMode, TrailRidePreset,
};
use float_out_boy_protocol::trail_telemetry::{
    TrailConfigPersistStatus, TrailConfigSaveReadiness, TrailExperimentsMask, TrailGateMask,
    TrailLimitMask, TrailObserverStatus, TrailTelemetryV1,
};
use serde_json::json;

#[test]
fn qml_config_validation_backup_versioning_and_trail_feel_warnings() {
    let result = run_node_script(
        &json!({}),
        r#"
const { mainItem, packageConfig, tuneManager, board, __takeStatusMessages, __takeConfigWrites } = env;

// Version parsing edge cases
assert.deepStrictEqual(mainItem.versionMajorMinor('1.0'), [1, 0]);
assert.deepStrictEqual(mainItem.versionMajorMinor('invalid'), [0, 0]);
assert.deepStrictEqual(mainItem.versionMajorMinor(123), [0, 0]);
assert.deepStrictEqual(mainItem.versionMajorMinor('999999999999999999999.1'), [0, 0]);

// Package compatibility & version validation
assert.strictEqual(packageConfig.versionCompatible({ package: { name: 'Refloat' }, version: '1.0' }), false);
assert.strictEqual(packageConfig.versionCompatible({ version: '1.0' }), false);
assert.strictEqual(packageConfig.versionCompatible({ package: { name: 'Float Out Boy' }, version: '2.0' }), false);
assert.strictEqual(packageConfig.versionCompatible({ package: { name: 'Float Out Boy' }, version: '1.1' }), false);
assert.strictEqual(packageConfig.versionCompatible({ package: { name: 'Float Out Boy' }, version: '1.0' }), true);
const status = __takeStatusMessages();
assert(status.some((s) => s.msg.includes('Backup belongs to another package') && s.ok === false));

// Default tune settings contain only live Float Out Boy keys (12 total) and none of the retired fields
const defKeys = Object.keys(tuneManager.defaultTuneSettings);
assert.strictEqual(defKeys.length, 12);
assert.strictEqual(tuneManager.defaultTuneSettings.kp, 20);
assert.strictEqual(tuneManager.defaultTuneSettings.kp2, 0.6);
assert.strictEqual(tuneManager.defaultTuneSettings.ki, 0.005);
assert.strictEqual(tuneManager.defaultTuneSettings.mahony_kp, 2);
assert.strictEqual(tuneManager.defaultTuneSettings.mahony_kp_roll, 1.4);
assert.strictEqual(tuneManager.defaultTuneSettings.tiltback_constant, 0);
assert.strictEqual(tuneManager.defaultTuneSettings.noseangling_speed, 5);
for (const retired of ['kp_brake', 'kp2_brake', 'booster_current', 'brkbooster_current', 'torquetilt_strength', 'turntilt_strength', 'atr_strength_up', 'braketilt_strength', 'tiltback_hv', 'fault_adc1']) {
  assert.strictEqual(Object.prototype.hasOwnProperty.call(tuneManager.defaultTuneSettings, retired), false, retired);
}

// Type validation rejects bad values and blocks applyConfig
assert.strictEqual(packageConfig.isParamValueValid('kp', 20), true);
assert.strictEqual(packageConfig.isParamValueValid('kp', NaN), false);
assert.strictEqual(packageConfig.isParamValueValid('fault_pitch', 60.5), false);
assert.strictEqual(packageConfig.isParamValueValid('disabled', 'true'), false);
assert.strictEqual(packageConfig.isParamValueValid('hardware.mode_enum', 99), false);
assert.strictEqual(packageConfig.isParamValueValid('hardware.mode_enum', 2), true);
assert.deepStrictEqual(
  packageConfig.configValidationErrors({ settings: { kp: NaN, fault_pitch: 60.5, disabled: 'no', unknown_param: 'ignored' } }).sort(),
  ['disabled', 'fault_pitch', 'kp']
);

packageConfig.applyConfig({
  version: '1.0',
  package: { name: 'Float Out Boy', version: '1.3.0' },
  settings: { kp: NaN }
});
assert.strictEqual(__takeConfigWrites().length, 0);

// Trail Feel warning & safety override guards
assert.strictEqual(tuneManager.trailFeelApplyBlocked(tuneManager.defaultTuneConfig()), false);
assert.strictEqual(tuneManager.trailFeelApplyBlocked({ settings: { kp: 35 } }, true), true);
assert(tuneManager.trailFeelTuneWarnings({ settings: { kp: 35 } }, true).includes('High PID gains (kp/kp2/ki)'));
assert(tuneManager.trailFeelTuneWarnings({ settings: { mahony_kp: 2.5 } }, true).includes('Aggressive Mahony AHRS gains'));
assert(tuneManager.trailFeelTuneWarnings({ settings: { tiltback_constant: 0.5 } }, true).includes('Non-zero constant tiltback'));
assert(tuneManager.trailFeelTuneWarnings({ settings: { kp: 20, tiltback_hv: 84.0 } }, true).includes('Safety/fault/voltage/duty limit overrides'));

// Tune vs Full backup classification
assert.strictEqual(packageConfig.isTuneConfig({ settings: { kp: 20 } }), true);
assert.strictEqual(packageConfig.isTuneConfig({ name: 'Full Backup', settings: { kp: 20 } }), false);
assert.strictEqual(packageConfig.isTuneConfig({ settings: { 'hardware.mode_enum': 1 } }), false);

// Full backup, ID backup, and mergeTuneWithDefaults
const backup = tuneManager.createBackup();
assert.deepStrictEqual(backup.package, { name: 'Float Out Boy', version: '1.3.0' });
assert.strictEqual(backup.name, 'Full Backup');
assert.strictEqual(backup.board.id, board.getId());
tuneManager.idBackup();
const loadedBackup = tuneManager.loadBackup('backup_' + board.getId());
assert(loadedBackup && loadedBackup.settings.kp === 20);
const merged = tuneManager.mergeTuneWithDefaults({ settings: { kp: 25, legacy_junk: 99, tiltback_hv: 82 } });
assert.strictEqual(merged.settings.kp, 25);
assert.strictEqual(merged.settings.kp2, 0.6);
assert.strictEqual(merged.settings.tiltback_hv, 82);
assert.strictEqual('legacy_junk' in merged.settings, false);

// Settings storage categories
assert(env.__getSettingsStore('fob_configs').has('backup_' + board.getId()));
assert.strictEqual(env.__getSettingsStore('fob_preferences') !== undefined, true);
assert.strictEqual(env.__getSettingsStore('fob_persistentData') !== undefined, true);
assert(uiQml.includes('category:"fob_uiHints"'));

// MotorConfig exposes all 6 dashboard properties and updates live on param change
assert.strictEqual(env.motorConfig.tempMotorStart, 85.0);
assert.strictEqual(env.motorConfig.tempFetStart, 80.0);
assert.strictEqual(env.motorConfig.currentMin, -60.0);
assert.strictEqual(env.motorConfig.currentMax, 80.0);
assert.strictEqual(env.motorConfig.inCurrentMin, -30.0);
assert.strictEqual(env.motorConfig.inCurrentMax, 50.0);
env.motorConfig.onParamChangedDouble(null, 'l_temp_motor_start', 92.5);
env.motorConfig.onParamChangedDouble(null, 'l_current_min', -75.0);
assert.strictEqual(env.motorConfig.tempMotorStart, 92.5);
assert.strictEqual(env.motorConfig.currentMin, -75.0);

return { ok: true };
"#,
    );
    assert_eq!(result["ok"], json!(true));
}

#[test]
fn qml_trail_presets_and_wire_protocol_round_trip() {
    let default_cfg = TrailConfigV1::DEFAULT;
    let default_bytes = default_cfg.encode();
    let mut initial_frame = vec![FLOAT_OUT_BOY_PACKAGE_ID, GET_TRAIL_CONFIG_COMMAND];
    initial_frame.extend_from_slice(&default_bytes);

    let result = run_node_script(
        &json!({ "initialConfigFrame": initial_frame }),
        r"
const { commands, state, trailPresets, __takeSentAppData } = env;

// Command constants match Float Out Boy protocol
assert.strictEqual(commands.c_REMOTE, 15);
assert.strictEqual(commands.c_REALTIME_DATA_INTERNAL, 31);
assert.strictEqual(commands.c_REALTIME_DATA_INTERNAL_IDS, 32);
assert.strictEqual(commands.c_GET_TRAIL_CONFIG, 44);
assert.strictEqual(commands.c_SET_TRAIL_CONFIG, 45);
assert.strictEqual(commands.c_TRAIL_SESSION_INFO, 46);
assert.strictEqual(commands.c_TRAIL_TELEMETRY, 47);

// Feed initial GET_TRAIL_CONFIG frame from Rust
commands.onCustomAppDataReceived(new Uint8Array(payload.initialConfigFrame).buffer);
assert.strictEqual(state.trailConfigLoaded, true);
assert.strictEqual(state.trailConfigRaw.length, 184);
assert.strictEqual(trailPresets.livePresetLabel, 'Balanced');

// Expect session info request triggered by synced config
const initSent = __takeSentAppData();
assert(initSent.some((pkt) => pkt[0] === 101 && pkt[1] === 46));

const sentPackets = [];
for (const preset of trailPresets.trailRidePresets) {
  const nextCfg = trailPresets.applyPresetToObject(trailPresets.stateConfig(), preset);
  assert.strictEqual(trailPresets.matchingPresetLabel(nextCfg), preset.label);
  const mutated = Object.assign({}, nextCfg, { loadGainUp: nextCfg.loadGainUp + 0.25 });
  assert.strictEqual(trailPresets.matchingPresetLabel(mutated), 'Custom');

  // Clear pending write gate between sequential test dispatches
  state.trailConfigWritePending = false;
  commands.sendSetTrailConfig(nextCfg, preset.label === 'Snowboard');
  const pkts = __takeSentAppData();
  const setPkt = pkts.find((p) => p[0] === 101 && p[1] === 45);
  assert(setPkt, 'missing SET_TRAIL_CONFIG packet for ' + preset.label);
  assert.strictEqual(setPkt.length, 187);
  sentPackets.push({ label: preset.label, bytes: setPkt });
}

return { sentPackets };
",
    );

    let sent_packets = result["sentPackets"].as_array().expect("sentPackets");
    assert_eq!(sent_packets.len(), 5);

    let expected_presets = [
        (
            "Balanced",
            TrailRidePreset::Balanced,
            TrailConfigWriteMode::ApplyInMemoryOnly,
        ),
        (
            "Snowboard",
            TrailRidePreset::Snowboard,
            TrailConfigWriteMode::SaveWhenParked,
        ),
        (
            "Skateboard",
            TrailRidePreset::Skateboard,
            TrailConfigWriteMode::ApplyInMemoryOnly,
        ),
        (
            "Longboard",
            TrailRidePreset::Longboard,
            TrailConfigWriteMode::ApplyInMemoryOnly,
        ),
        (
            "Trail",
            TrailRidePreset::Trail,
            TrailConfigWriteMode::ApplyInMemoryOnly,
        ),
    ];

    for (entry, (label, preset, expected_mode)) in sent_packets.iter().zip(expected_presets) {
        assert_eq!(entry["label"].as_str(), Some(label));
        let wire: Vec<u8> = entry["bytes"]
            .as_array()
            .expect("packet bytes")
            .iter()
            .map(|v| u8::try_from(v.as_u64().expect("u8 byte")).expect("byte range"))
            .collect();
        assert_eq!(wire[0], FLOAT_OUT_BOY_PACKAGE_ID);
        assert_eq!(wire[1], 45);
        let (cfg_slice, write_mode) =
            TrailConfigV1::split_set_payload(&wire[2..]).expect("valid SetTrailConfig payload");
        assert_eq!(write_mode, expected_mode);
        let decoded = TrailConfigV1::decode(cfg_slice).expect("valid QML-encoded TrailConfigV1");
        assert_eq!(decoded.mode, TrailMode::TrailFeel);
        let expected_cfg = preset.apply_to(default_cfg);
        assert!(
            decoded.wire_eq(&expected_cfg),
            "QML preset `{label}` wire bytes drifted from TrailRidePreset::{label:?}"
        );
    }
}

#[test]
fn qml_trail_config_ack_state_machine_and_parked_gating() {
    let cfg_a = TrailRidePreset::Balanced.apply_to(TrailConfigV1::DEFAULT);
    let cfg_b = TrailRidePreset::Snowboard.apply_to(TrailConfigV1::DEFAULT);
    let encode_telem = |status: TrailConfigPersistStatus, readiness: TrailConfigSaveReadiness| {
        let telem = TrailTelemetryV1 {
            config_persist_status: status,
            config_save_readiness: readiness,
            ..TrailTelemetryV1::DEFAULT
        };
        let mut pkt = vec![0_u8; TrailTelemetryV1::RESPONSE_BYTES];
        assert_eq!(
            telem.encode_response_into(&mut pkt),
            Some(TrailTelemetryV1::RESPONSE_BYTES)
        );
        pkt
    };
    let telem_moving = encode_telem(
        TrailConfigPersistStatus::Synced,
        TrailConfigSaveReadiness::WheelMoving,
    );
    let telem_parked = encode_telem(
        TrailConfigPersistStatus::Synced,
        TrailConfigSaveReadiness::ParkedReady,
    );
    let telem_eeprom_err = encode_telem(
        TrailConfigPersistStatus::SaveFailed,
        TrailConfigSaveReadiness::ParkedReady,
    );

    let result = run_node_script(
        &json!({
            "cfgABytes": cfg_a.encode().to_vec(),
            "cfgBBytes": cfg_b.encode().to_vec(),
            "telemMoving": telem_moving,
            "telemParked": telem_parked,
            "telemEepromErr": telem_eeprom_err,
        }),
        r"
const { commands, state, trailPresets, __advanceNowMs, __takeSentAppData } = env;

function makeGetFrame(bytes) {
  const out = new Uint8Array(2 + 184);
  out[0] = 101; out[1] = 44; out.set(bytes, 2);
  return new DataView(out.buffer);
}
function makeAckFrame(ack, bytes) {
  const out = new Uint8Array(3 + 184);
  out[0] = 101; out[1] = 45; out[2] = ack; out.set(bytes, 3);
  return new DataView(out.buffer);
}

// Initial comms initialized & firmware-reported parked readiness checks
state.commsState = state.comms_Initialized;
state.pkgState = state.s_Ready;
assert.strictEqual(state.isParked, false);

commands.onCustomAppDataReceived(new Uint8Array(payload.telemMoving).buffer);
assert.strictEqual(state.trailSaveReadiness, 2);
assert.strictEqual(state.isParked, false);

commands.onCustomAppDataReceived(new Uint8Array(payload.telemParked).buffer);
assert.strictEqual(state.trailSaveReadiness, 4);
assert.strictEqual(state.isParked, true);

// Load initial config A
commands.onCustomAppDataReceived(makeGetFrame(payload.cfgABytes).buffer);
assert.strictEqual(state.trailConfigLoaded, true);
assert.strictEqual(state.trailConfigUnsaved, false);
assert.strictEqual(state.trailConfigWriteStatus, 'Synced');

// Send Snowboard (cfg B) in RAM (persist=false) -> blocks duplicate writes while pending
commands.sendSetTrailConfig(trailPresets.applyPresetToObject(trailPresets.stateConfig(), trailPresets.trailRidePresets[1]), false);
assert.strictEqual(state.trailConfigWritePending, true);
const crcExpected = state.trailExpectedWriteCrc;
assert(crcExpected > 0);
const beforeDup = __takeSentAppData().length;
commands.sendSetTrailConfig(trailPresets.stateConfig(), true);
assert.strictEqual(state.trailConfigWriteStatus, 'Write already pending');
assert.strictEqual(__takeSentAppData().length, 0, 'blocked duplicate write while pending (' + beforeDup + ')');

// Passive read (ack 0) while write pending is ignored
state.receiveTrailConfig(makeGetFrame(payload.cfgABytes), 2, 0);
assert.strictEqual(state.trailConfigWritePending, true);

// Stale non-matching ack CRC is ignored
state.receiveTrailConfig(makeAckFrame(1, payload.cfgABytes), 3, 1);
assert.strictEqual(state.trailConfigWritePending, true);

// Matching ack 1 (AppliedInMemoryOnly) clears pending and sets Applied in RAM + unsaved
const ackMatchedBytes = new Uint8Array(payload.cfgBBytes);
// Put matching CRC at bytes 180..184 for the simulated reply matching trailExpectedWriteCrc
new DataView(ackMatchedBytes.buffer).setUint32(180, crcExpected, true);
state.receiveTrailConfig(makeAckFrame(1, ackMatchedBytes), 3, 1);
assert.strictEqual(state.trailConfigWritePending, false);
assert.strictEqual(state.trailConfigUnsaved, true);
assert.strictEqual(state.trailConfigWriteStatus, 'Applied in RAM');

// Subsequent passive GET_TRAIL_CONFIG with identical CRC preserves keepUnsaved
state.receiveTrailConfig(makeGetFrame(ackMatchedBytes), 2, 0);
assert.strictEqual(state.trailConfigUnsaved, true);
assert.strictEqual(state.trailConfigWriteStatus, 'Applied in RAM');

// Telemetry byte 81 SaveFailed sets EEPROM save failed (RAM only)
commands.onCustomAppDataReceived(new Uint8Array(payload.telemEepromErr).buffer);
assert.strictEqual(state.trailConfigUnsaved, true);
assert.strictEqual(state.trailConfigWriteStatus, 'EEPROM save failed (RAM only)');

// Write timeout expires cleanly after 3000ms
commands.sendSetTrailConfig(trailPresets.stateConfig(), true);
assert.strictEqual(state.trailConfigWritePending, true);
__advanceNowMs(3000);
state.expirePendingTrailWrite();
assert.strictEqual(state.trailConfigWritePending, false);
assert.strictEqual(state.trailConfigWriteStatus, 'Write timed out');

return { ok: true };
",
    );
    assert_eq!(result["ok"], json!(true));
}

fn sample_trail_telemetry_payload() -> (Vec<u8>, [u8; 38]) {
    let mut cfg = TrailConfigV1::DEFAULT;
    cfg.mass_kg = 87.5;
    let telem = TrailTelemetryV1 {
        device_time_us: 0x0000_0001_0000_0200,
        imu_seq: 420,
        main_seq: 84,
        motor_sample_age_ms: 3,
        interval_sample_count: 5,
        mode: TrailMode::TrailFeel,
        observer_status: TrailObserverStatus::PrimedActive,
        ride_state_raw: 0x0203,
        gate_mask: TrailGateMask::MODE_ENABLED
            | TrailGateMask::MODE_ELIGIBLE
            | TrailGateMask::UPRIGHT
            | TrailGateMask::NOT_REVERSE_STOP
            | TrailGateMask::PROTECTION_OR_FAULT_PRESENT,
        limit_mask: TrailLimitMask::EARLY_HV_PUSHBACK | TrailLimitMask::HIGH_BIT_DIAG,
        latched_gate_mask: TrailGateMask::TRAIL_FEEL_ACTIVE
            | TrailGateMask::PROTECTION_OR_FAULT_PRESENT,
        latched_limit_mask: TrailLimitMask::THETA_CLAMPED,
        v_vesc_m_s: 4.5,
        gyro_axle_rad_s: 0.25,
        v_board_m_s: 4.45,
        i_q_meas_a: 18.0,
        a_meas_board_m_s2: 1.2,
        a_free_board_m_s2: 0.4,
        a_load_m_s2: 0.8,
        s_v: 1.0,
        theta_load_active_deg: 2.1,
        setpoint_active_deg: 2.1,
        i_cmd_active_a: 19.5,
        experiments_valid_mask: TrailExperimentsMask::IMU_VALID
            | TrailExperimentsMask::CURVATURE_VALID
            | TrailExperimentsMask::AHRS_VALID
            | TrailExperimentsMask::RLS_VALID,
        curvature_grad_rate: 0.31,
        pitch_aided_deg: 1.75,
        rls_k_a_est: 0.045,
        learned_mass_kg: 86.4,
        ..TrailTelemetryV1::DEFAULT
    };
    let mut telem_pkt = vec![0_u8; TrailTelemetryV1::RESPONSE_BYTES];
    assert_eq!(
        telem.encode_response_into(&mut telem_pkt),
        Some(TrailTelemetryV1::RESPONSE_BYTES)
    );

    let session_pkt = float_out_boy_protocol::trail_telemetry::TrailSessionInfoV1 {
        schema_version: 1,
        mode: TrailMode::TrailFeel,
        calibration_id: 7,
        config_crc32: cfg.crc32(),
        wheel_radius_m: 0.145,
        mass_kg: 87.5,
        torque_constant_nm_per_a: 0.68,
        observer_tau_s: 0.12,
        load_gain_deg_per_m_s2: 0.8,
        theta_load_max_deg: 3.0,
    }
    .encode_response();

    (telem_pkt, session_pkt)
}

#[test]
fn qml_trail_telemetry_bit31_masks_session_info_and_csv_export() {
    let (telem_pkt, session_pkt) = sample_trail_telemetry_payload();

    let expected_statuses: Vec<&str> = TrailObserverStatus::ALL.iter().map(|s| s.label()).collect();
    let expected_gates: Vec<(u32, &str)> = TrailGateMask::FLAG_LABELS
        .iter()
        .map(|(f, l)| (f.bits(), *l))
        .collect();
    let expected_limits: Vec<(u32, &str)> = TrailLimitMask::FLAG_LABELS
        .iter()
        .map(|(f, l)| (f.bits(), *l))
        .collect();
    let expected_exps: Vec<(u32, &str)> = TrailExperimentsMask::FLAG_LABELS
        .iter()
        .map(|(f, l)| (f.bits(), *l))
        .collect();

    let expected_persist_statuses: Vec<&str> = TrailConfigPersistStatus::ALL
        .iter()
        .map(|s| s.label())
        .collect();
    let expected_save_readiness: Vec<&str> = TrailConfigSaveReadiness::ALL
        .iter()
        .map(|r| r.label())
        .collect();

    let result = run_node_script(
        &json!({
            "telemPkt": telem_pkt,
            "sessionPkt": session_pkt.to_vec(),
            "expectedStatuses": expected_statuses,
            "expectedGates": expected_gates,
            "expectedLimits": expected_limits,
            "expectedExps": expected_exps,
            "expectedPersistStatuses": expected_persist_statuses,
            "expectedSaveReadiness": expected_save_readiness,
        }),
        r"
const { commands, state } = env;

// Label tables stay in exact lockstep with float-out-boy-protocol
assert.deepStrictEqual(state.trailObserverStatusLabels, payload.expectedStatuses);
assert.deepStrictEqual(state.trailGateFlagLabels, payload.expectedGates);
assert.deepStrictEqual(state.trailLimitFlagLabels, payload.expectedLimits);
assert.deepStrictEqual(state.trailExpFlagLabels, payload.expectedExps);
assert.deepStrictEqual(state.trailPersistStatusLabels, payload.expectedPersistStatuses);
assert.deepStrictEqual(state.trailSaveReadinessLabels, payload.expectedSaveReadiness);

// Receive session info and telemetry while CSV recording is active
commands.onCustomAppDataReceived(new Uint8Array(payload.sessionPkt).buffer);
assert(state.trailSessionInfo !== null);
state.startTrailCsvRecording();
commands.onCustomAppDataReceived(new Uint8Array(payload.telemPkt).buffer);
assert.strictEqual(state.trailTelemetryValid, true);
assert.strictEqual(state.trailTelemetryIntervalValid, true);
assert.strictEqual(state.trailObserverValid, true);
assert.strictEqual(state.trailObserverStatus, 8);
assert.strictEqual(state.trailObserverStatusText(), 'Active · Primed');
assert.strictEqual(state.trailRlsValid, true);
assert(Math.abs(state.trailLearnedMassKg - 86.4) < 1e-4);

// Bit 31 (0x8000001d) must format unsigned cleanly without JS signed-shift truncation
const gateText = state.formatTrailFlags(state.trailGateMask, state.trailGateFlagLabels, 'none');
assert(gateText.includes('Protect/Fault'), gateText);
assert(gateText.includes('0x8000001d'), gateText);

// Trail CSV export contains header metadata, non-shadow columns, and recorded sample row
const csv = state.buildTrailCsv();
const lines = csv.trim().split('\n');
assert.strictEqual(lines.length, 3);
assert(lines[0].includes('mode=TrailFeel'));
assert(lines[0].includes('wheel_radius_m=' + state.trailSessionInfo.wheelRadiusM));
assert(Math.abs(state.trailSessionInfo.wheelRadiusM - 0.145) < 1e-6);
assert(!lines[1].includes('shadow'));
const headerCols = lines[1].split(',');
const rowCols = lines[2].split(',');
assert.strictEqual(rowCols.length, headerCols.length);
assert.strictEqual(rowCols[1], '4294967808');
assert.strictEqual(rowCols[9], '0x8000001d');

return { ok: true };
",
    );
    assert_eq!(result["ok"], json!(true));
}

#[test]
fn qml_dashboard_motor_config_and_preset_bindings_resolve_declared_ids() {
    // Verify every `motorConfig.<prop>` lookup in ui.qml corresponds to a declared property on motorConfig.
    let declared_props = [
        "batteryCells",
        "tempMotorStart",
        "tempFetStart",
        "currentMin",
        "currentMax",
        "inCurrentMin",
        "inCurrentMax",
    ];
    let mut cursor = 0;
    while let Some(rel) = FLOAT_OUT_BOY_QML[cursor..].find("motorConfig.") {
        let idx = cursor + rel + "motorConfig.".len();
        let ident_len = FLOAT_OUT_BOY_QML[idx..]
            .find(|c: char| !(c.is_ascii_alphanumeric() || c == '_'))
            .unwrap_or(FLOAT_OUT_BOY_QML.len() - idx);
        let ident = &FLOAT_OUT_BOY_QML[idx..idx + ident_len];
        assert!(
            declared_props.contains(&ident),
            "ui.qml references undeclared motorConfig property `{ident}`"
        );
        cursor = idx + ident_len;
    }

    // Verify every `mainItem.<prop>` lookup resolves to an item declared directly on mainItem
    // (catching sibling QML id scope mistakes such as `mainItem.commands` or `mainItem.trailPresets`).
    let main_item_props = [
        "clamp",
        "fontSizeBig",
        "fontSizeSmall",
        "fontSizeSuperSmall",
        "state",
        "toFixed1Zero",
        "toFixed2Zero",
        "trailSafetyOverrideKeys",
        "unit",
    ];
    let mut main_cursor = 0;
    while let Some(rel) = FLOAT_OUT_BOY_QML[main_cursor..].find("mainItem.") {
        let idx = main_cursor + rel + "mainItem.".len();
        let ident_len = FLOAT_OUT_BOY_QML[idx..]
            .find(|c: char| !(c.is_ascii_alphanumeric() || c == '_'))
            .unwrap_or(FLOAT_OUT_BOY_QML.len() - idx);
        let ident = &FLOAT_OUT_BOY_QML[idx..idx + ident_len];
        assert!(
            main_item_props.contains(&ident),
            "ui.qml references undeclared mainItem property `{ident}`"
        );
        main_cursor = idx + ident_len;
    }

    // Verify Presets page buttons stay wired to trailPresets and parked-only Save gating.
    assert!(FLOAT_OUT_BOY_QML.contains(
        "onClicked:{commands.sendSetTrailConfig(trailPresets.applyPresetToObject(trailPresets.stateConfig(),modelData),false);}"
    ));
    assert!(FLOAT_OUT_BOY_QML.contains(
        "enabled:mainItem.state.trailConfigLoaded&&!mainItem.state.trailConfigPending&&!mainItem.state.trailConfigWritePending&&mainItem.state.isParked"
    ));
    assert!(
        FLOAT_OUT_BOY_QML
            .contains("onClicked:{commands.sendSetTrailConfig(trailPresets.stateConfig(),true);}")
    );
    assert!(FLOAT_OUT_BOY_QML.contains(
        "height:Math.max(presetsColumn.implicitHeight+0.30*mainItem.unit,presetsPage.height)"
    ));
    assert!(FLOAT_OUT_BOY_QML.contains(
        "applyConfigDialog.trailWarnings.length>0||applyConfigDialog.invalidConfigValues.length>0?0:Dialog.Apply"
    ));
}
