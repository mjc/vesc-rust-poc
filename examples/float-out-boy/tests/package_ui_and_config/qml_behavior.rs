use crate::qml_harness::{FLOAT_OUT_BOY_QML, ParsedQml};
use float_out_boy_protocol::trail::{TrailConfigV1, TrailRidePreset};
use float_out_boy_protocol::trail_telemetry::{
    TRAIL_LOG_CSV_HEADER, TrailConfigPersistStatus, TrailConfigSaveReadiness, TrailExperimentsMask,
    TrailGateMask, TrailLimitMask, TrailObserverStatus, TrailTelemetryV1,
};
use serde_json::{Value, json};
use std::collections::{BTreeMap, BTreeSet};

fn preset_config_matches_rust(qml_preset: &Value, expected: TrailConfigV1) {
    assert_eq!(
        qml_preset["gainsEnable"].as_bool(),
        Some(expected.gains_enable)
    );
    assert_eq!(
        qml_preset["spinupCap"].as_bool(),
        Some(expected.unloaded_spinup_cap_enable)
    );
    assert_eq!(
        qml_preset["airborneCap"].as_bool(),
        Some(expected.airborne_iq_cap_enable)
    );
    assert_eq!(
        qml_preset["slipTc"].as_bool(),
        Some(expected.slip_tc_enable)
    );

    let float_fields = [
        ("observerTauS", expected.observer_tau_s),
        ("loadGainUp", expected.load_gain_up_deg_per_m_s2),
        ("loadGainDown", expected.load_gain_down_deg_per_m_s2),
        ("loadBumpGain", expected.load_bump_gain_deg_per_m_s2),
        (
            "loadVelocityDamping",
            expected.load_velocity_damping_deg_per_m_s,
        ),
        ("loadDeadband", expected.load_deadband_m_s2),
        ("thetaMaxUpDeg", expected.theta_load_max_up_deg),
        ("thetaMaxDownDeg", expected.theta_load_max_down_deg),
        ("thetaLoadRate", expected.theta_load_rate_deg_per_s),
        (
            "thetaLoadReleaseRate",
            expected.theta_load_release_rate_deg_per_s,
        ),
        ("thetaLoadReversalBoost", expected.theta_load_reversal_boost),
        ("loadSpeedBoost", expected.load_speed_boost),
        ("loadSteepRamp", expected.load_steep_ramp),
        ("minSpeedMS", expected.min_speed_m_s),
        ("ffLoadGain", expected.ff_load_gain),
        ("ffHitGain", expected.ff_hit_gain),
        ("ffSlewAPerS", expected.ff_slew_a_per_s),
        ("thetaBrakeMaxDeg", expected.theta_brake_max_deg),
        ("brakeIDeadbandA", expected.brake_i_deadband_a),
        ("brakeIRefA", expected.brake_i_ref_a),
        ("brakeKDescent", expected.brake_k_descent),
        ("brakeDescentFloor", expected.brake_descent_floor),
        ("turnKDegPerG", expected.turn_k_deg_per_g),
        ("turnCMaxG", expected.turn_c_max_g),
        ("turnAttenUp", expected.turn_atten_up),
        ("turnAttenDown", expected.turn_atten_down),
        ("turnFfDerateGain", expected.turn_ff_derate_gain),
        ("gainSchedDeltaP", expected.gain_sched_delta_p),
        ("gainSchedDeltaR", expected.gain_sched_delta_r),
        ("gainSchedDeltaI", expected.gain_sched_delta_i),
        ("gainSchedTauS", expected.gain_sched_tau_s),
        ("antiWindupGain", expected.anti_windup_gain),
        ("slipTcThreshold", expected.slip_tc_threshold_m_s2),
        ("slipTcDerate", expected.slip_tc_derate_max),
    ];
    for (key, rust_val) in float_fields {
        let qml_val = qml_preset[key]
            .as_f64()
            .unwrap_or_else(|| panic!("preset field `{key}` missing f64 in QML"));
        assert!(
            (qml_val - f64::from(rust_val)).abs() < 1e-4,
            "preset field `{key}` mismatch: QML={qml_val} vs Rust={rust_val}"
        );
    }
}

#[test]
fn qml_storage_categories_and_default_tune_settings() {
    let qml = ParsedQml::parse(FLOAT_OUT_BOY_QML, "ui.qml");
    let main_item = qml.object_by_id("mainItem");
    let package_config = qml.object_by_id("packageConfig");
    let tune_manager = qml.object_by_id("tuneManager");
    let preferences = qml.object_by_id("preferences");
    let persistent_data = qml.object_by_id("persistentData");
    let ui_hints = qml.object_by_id("uiHintsSettings");
    let tune_storage = qml.object_by_id("tuneStorage");

    assert_eq!(
        preferences.bindings.get("category").map(String::as_str),
        Some("\"fob_preferences\"")
    );
    assert_eq!(
        persistent_data.bindings.get("category").map(String::as_str),
        Some("\"fob_persistentData\"")
    );
    assert_eq!(
        ui_hints.bindings.get("category").map(String::as_str),
        Some("\"fob_uiHints\"")
    );
    assert_eq!(
        tune_storage.bindings.get("category").map(String::as_str),
        Some("\"fob_configs\"")
    );
    assert_eq!(
        tune_manager
            .properties
            .get("packageName")
            .and_then(|p| p.value_src.as_deref()),
        Some("\"Float Out Boy\"")
    );

    let default_tune = qml.parse_js_property(tune_manager, "defaultTuneSettings");
    let obj = default_tune
        .as_object()
        .expect("defaultTuneSettings JSON object");
    assert_eq!(obj.len(), 12);
    assert_eq!(obj.get("kp"), Some(&json!(20)));
    assert_eq!(obj.get("kp2"), Some(&json!(0.6)));
    assert_eq!(obj.get("ki"), Some(&json!(0.005)));
    assert_eq!(obj.get("mahony_kp"), Some(&json!(2)));
    assert_eq!(obj.get("mahony_kp_roll"), Some(&json!(1.4)));
    assert_eq!(obj.get("tiltback_constant"), Some(&json!(0)));
    assert_eq!(obj.get("noseangling_speed"), Some(&json!(5)));
    for retired in [
        "kp_brake",
        "kp2_brake",
        "booster_current",
        "brkbooster_current",
        "torquetilt_strength",
        "turntilt_strength",
        "atr_strength_up",
        "braketilt_strength",
        "tiltback_hv",
        "fault_adc1",
    ] {
        assert!(
            !obj.contains_key(retired),
            "unexpected retired key {retired}"
        );
    }

    let version_fn = main_item
        .functions
        .get("versionMajorMinor")
        .expect("versionMajorMinor");
    assert!(version_fn.contains("if(typeof ver!==\"string\"){return[0,0];}"));
    assert!(version_fn.contains("!/^\\d+$/.test(arr[0])||!/^\\d+$/.test(arr[1])"));
    assert!(version_fn.contains("Number.isSafeInteger(major)&&Number.isSafeInteger(minor)"));

    let compat_fn = package_config
        .functions
        .get("versionCompatible")
        .expect("versionCompatible");
    assert!(compat_fn.contains("if(!config.package||config.package.name!==tuneManager.packageName){VescIf.emitStatusMessage(\"Error: Backup belongs to another package\",false);return false;}"));
    assert!(FLOAT_OUT_BOY_QML.contains("backup.package.name!==packageName"));
    assert!(
        FLOAT_OUT_BOY_QML.contains("\"package\":{\"name\":packageName,\"version\":packageVersion}")
    );
}

#[test]
fn qml_trail_csv_uses_shared_header_and_exports_schema_fields_in_order() {
    let qml = ParsedQml::parse(FLOAT_OUT_BOY_QML, "ui.qml");
    let header_calls = qml.function_call_arguments("buildTrailCsv", "lines.push");
    assert!(header_calls.iter().any(|args| {
        args.first()
            .is_some_and(|arg| arg == &format!("\"{TRAIL_LOG_CSV_HEADER}\""))
    }));

    let row_calls = qml.function_call_arguments("formatTrailCsvRow", "cols.push");
    assert_eq!(
        qml.function_call_arguments("formatTrailCsvRow", "dv.getUint8"),
        [
            vec!["24".to_owned()],
            vec!["25".to_owned()],
            vec!["83".to_owned()]
        ]
    );
    assert!(
        qml.function_call_arguments("formatTrailCsvRow", "dv.getFloat32")
            .contains(&vec!["96".to_owned(), "true".to_owned()])
    );
    let row_arguments = row_calls
        .iter()
        .filter_map(|args| args.first().cloned())
        .collect::<Vec<_>>();
    let tail = &row_arguments[row_arguments.len() - 3..];
    assert_eq!(
        tail,
        [
            "sourceQuality&31?String((sourceQuality&31)-1):\"\"",
            "sourceQuality",
            "formatCsvFloat(dv.getFloat32(96,true))",
        ]
    );
}

#[test]
fn qml_config_validation_and_trail_feel_warnings() {
    let qml = ParsedQml::parse(FLOAT_OUT_BOY_QML, "ui.qml");
    let main_item = qml.object_by_id("mainItem");
    let package_config = qml.object_by_id("packageConfig");
    let tune_manager = qml.object_by_id("tuneManager");
    let apply_dialog = qml.object_by_id("applyConfigDialog");

    assert!(FLOAT_OUT_BOY_QML.contains(
        "var imported=JSON.parse(request.responseText);var invalid=packageConfig.configValidationErrors(imported);if(invalid.length>0)"
    ));
    assert!(
        FLOAT_OUT_BOY_QML.contains(
            "applyConfigDialog.show(imported,false,packageConfig.isTuneConfig(imported));"
        )
    );

    let valid_fn = package_config
        .functions
        .get("isParamValueValid")
        .expect("isParamValueValid");
    assert!(valid_fn.contains("typeof value===\"number\"&&Number.isFinite(value)"));
    assert!(valid_fn.contains("typeof value===\"boolean\""));
    assert!(valid_fn.contains("Number.isInteger(value)&&value>=0&&value<enumNames.length"));

    let err_fn = package_config
        .functions
        .get("configValidationErrors")
        .expect("configValidationErrors");
    assert!(err_fn.contains("if(!pkgConfig||!config||!config.settings"));
    assert!(err_fn.contains(
        "getParamType(keys[i])!==null&&!isParamValueValid(keys[i],config.settings[keys[i]])"
    ));

    let is_tune_fn = package_config
        .functions
        .get("isTuneConfig")
        .expect("isTuneConfig");
    assert!(is_tune_fn.contains(
        "if(!config||!config.settings||typeof config.settings!==\"object\"||Array.isArray(config.settings)"
    ));

    let apply_fn = package_config
        .functions
        .get("applyConfig")
        .expect("applyConfig");
    assert!(apply_fn.contains("configValidationErrors(config)"));
    assert!(apply_fn.contains("tuneManager.trailFeelApplyBlocked(config)"));
    assert!(apply_fn.contains("if(!setParamValue(key,value)){return;}"));

    let merge_fn = tune_manager
        .functions
        .get("mergeTuneWithDefaults")
        .expect("mergeTuneWithDefaults");
    assert!(merge_fn.contains(
        "if(defaultTuneSettings.hasOwnProperty(k)||mainItem.trailSafetyOverrideKeys.includes(k))"
    ));

    let safety_keys = qml.parse_js_property(main_item, "trailSafetyOverrideKeys");
    let safety_arr = safety_keys.as_array().expect("trailSafetyOverrideKeys");
    assert!(
        safety_arr
            .iter()
            .any(|v| v.as_str() == Some("tiltback_return_speed"))
    );
    assert!(
        safety_arr
            .iter()
            .any(|v| v.as_str() == Some("is_dutybeep_enabled"))
    );

    let warnings_fn = tune_manager
        .functions
        .get("trailFeelTuneWarnings")
        .expect("trailFeelTuneWarnings");
    assert!(warnings_fn.contains("High PID gains (kp/kp2/ki)"));
    assert!(warnings_fn.contains("Aggressive Mahony AHRS gains"));
    assert!(warnings_fn.contains("Non-zero constant tiltback"));
    assert!(warnings_fn.contains("Math.abs(tiltback)>1e-6"));
    assert!(warnings_fn.contains("Safety/fault/voltage/duty limit overrides"));
    assert!(warnings_fn.contains("var limits=mainItem.trailSafetyOverrideKeys;"));

    let blocked_fn = tune_manager
        .functions
        .get("trailFeelApplyBlocked")
        .expect("trailFeelApplyBlocked");
    assert!(blocked_fn.contains("trailFeelTuneWarnings(cfg,isTune).length>0"));

    assert_eq!(
        apply_dialog
            .properties
            .get("invalidConfigValues")
            .and_then(|p| p.value_src.as_deref()),
        Some("config?packageConfig.configValidationErrors(config):[]")
    );
    assert_eq!(
        apply_dialog
            .bindings
            .get("onInvalidConfigValuesChanged")
            .map(String::as_str),
        Some("{Qt.callLater(syncApplyButtonLabel);}")
    );
    assert!(FLOAT_OUT_BOY_QML.contains("return\"[invalid value]\""));
    assert!(FLOAT_OUT_BOY_QML.contains("This file contains invalid values and cannot be applied."));
    assert!(FLOAT_OUT_BOY_QML.contains("applyConfigDialog.trailWarnings.length===0&&applyConfigDialog.invalidConfigValues.length===0"));
    assert!(FLOAT_OUT_BOY_QML.contains("tuneManager.trailFeelApplyBlocked(config,isTune)"));
}

#[test]
fn qml_trail_presets_match_protocol_presets() {
    let qml = ParsedQml::parse(FLOAT_OUT_BOY_QML, "ui.qml");
    let trail_presets = qml.object_by_id("trailPresets");
    let _presets_page = qml.object_by_id("presetsPage");

    let bool_keys = qml.parse_js_property(trail_presets, "presetBoolKeys");
    let num_keys = qml.parse_js_property(trail_presets, "presetNumKeys");
    assert_eq!(bool_keys.as_array().map(Vec::len), Some(4));
    assert_eq!(num_keys.as_array().map(Vec::len), Some(34));

    let presets = qml.parse_js_property(trail_presets, "trailRidePresets");
    let preset_arr = presets.as_array().expect("trailRidePresets array");
    assert_eq!(preset_arr.len(), 5);

    let expected_presets = [
        ("Balanced", TrailRidePreset::Balanced),
        ("Snowboard", TrailRidePreset::Snowboard),
        ("Skateboard", TrailRidePreset::Skateboard),
        ("Longboard", TrailRidePreset::Longboard),
        ("Trail", TrailRidePreset::Trail),
    ];
    for (qml_preset, (label, rust_preset)) in preset_arr.iter().zip(expected_presets) {
        assert_eq!(qml_preset["label"].as_str(), Some(label));
        preset_config_matches_rust(qml_preset, rust_preset.apply_to(TrailConfigV1::DEFAULT));
    }
}

#[test]
fn qml_send_set_trail_config_wire_offsets_match_protocol() {
    let qml = ParsedQml::parse(FLOAT_OUT_BOY_QML, "ui.qml");
    let commands = qml.object_by_id("commands");

    for (prop, expected) in [
        ("c_REMOTE", "15"),
        ("c_REALTIME_DATA_INTERNAL", "31"),
        ("c_REALTIME_DATA_INTERNAL_IDS", "32"),
        ("c_GET_TRAIL_CONFIG", "44"),
        ("c_SET_TRAIL_CONFIG", "45"),
        ("c_TRAIL_SESSION_INFO", "46"),
        ("c_TRAIL_TELEMETRY", "47"),
    ] {
        let p = commands
            .properties
            .get(prop)
            .unwrap_or_else(|| panic!("missing commands.{prop}"));
        assert!(p.readonly, "commands.{prop} should be readonly");
        assert_eq!(p.value_src.as_deref(), Some(expected));
    }

    // Verify wire serializer offsets inside commands.sendSetTrailConfig match TrailConfigV1.
    let send_fn = commands
        .functions
        .get("sendSetTrailConfig")
        .expect("sendSetTrailConfig");
    assert!(send_fn.contains(&format!(
        "new ArrayBuffer({})",
        TrailConfigV1::SET_WITH_MODE_PAYLOAD_BYTES + 2
    )));
    assert!(send_fn.contains("dv.setUint8(6,2);"));
    assert!(send_fn.contains("out[186]=persist?1:0;"));
    for (offset, token) in [
        (16, "cfg.massKg"),
        (32, "cfg.observerTauS"),
        (36, "cfg.loadGainUp"),
        (40, "cfg.loadVelocityDamping"),
        (44, "cfg.loadDeadband"),
        (48, "cfg.thetaMaxUpDeg"),
        (52, "cfg.thetaLoadRate"),
        (56, "cfg.thetaLoadReleaseRate"),
        (60, "cfg.minSpeedMS"),
        (64, "ffLoad"),
        (68, "ffHit"),
        (72, "cfg.ffSlewAPerS"),
        (80, "cfg.hvMarginV"),
        (84, "cfg.thetaBrakeMaxDeg"),
        (88, "cfg.brakeIDeadbandA"),
        (92, "cfg.brakeIRefA"),
        (96, "cfg.brakeKDescent"),
        (100, "cfg.brakeDescentFloor"),
        (104, "cfg.turnKDegPerG"),
        (108, "cfg.turnCMaxG"),
        (112, "cfg.turnAttenUp"),
        (116, "cfg.turnAttenDown"),
        (120, "cfg.turnFfDerateGain"),
        (124, "cfg.gainSchedDeltaP"),
        (128, "cfg.gainSchedDeltaR"),
        (132, "cfg.gainSchedDeltaI"),
        (136, "cfg.gainSchedTauS"),
        (140, "cfg.antiWindupGain"),
        (144, "cfg.aidedAhrsStrength"),
        (148, "cfg.slipTcThreshold"),
        (152, "cfg.slipTcDerate"),
        (156, "cfg.loadGainDown"),
        (160, "cfg.loadBumpGain"),
        (164, "cfg.thetaMaxDownDeg"),
        (168, "cfg.thetaLoadReversalBoost"),
        (172, "cfg.loadSpeedBoost"),
        (176, "cfg.loadSteepRamp"),
    ] {
        assert!(
            send_fn.contains(&format!("dv.setFloat32({offset},")),
            "missing sendSetTrailConfig offset {offset} for {token}"
        );
    }
}

#[test]
fn qml_trail_telemetry_labels_match_protocol_crate() {
    let qml = ParsedQml::parse(FLOAT_OUT_BOY_QML, "ui.qml");
    let state = qml.object_by_id("state");

    // Lockstep label arrays against float_out_boy_protocol::trail_telemetry constants.
    let status_labels: Vec<String> =
        serde_json::from_value(qml.parse_js_property(state, "trailObserverStatusLabels"))
            .expect("observer status labels");
    let expected_statuses: Vec<String> = TrailObserverStatus::ALL
        .iter()
        .map(|s| s.label().to_owned())
        .collect();
    assert_eq!(status_labels, expected_statuses);

    let persist_labels: Vec<String> =
        serde_json::from_value(qml.parse_js_property(state, "trailPersistStatusLabels"))
            .expect("persist status labels");
    let expected_persist: Vec<String> = TrailConfigPersistStatus::ALL
        .iter()
        .map(|s| s.label().to_owned())
        .collect();
    assert_eq!(persist_labels, expected_persist);

    let readiness_labels: Vec<String> =
        serde_json::from_value(qml.parse_js_property(state, "trailSaveReadinessLabels"))
            .expect("save readiness labels");
    let expected_readiness: Vec<String> = TrailConfigSaveReadiness::ALL
        .iter()
        .map(|r| r.label().to_owned())
        .collect();
    assert_eq!(readiness_labels, expected_readiness);

    let parse_flag_table = |prop: &str| -> BTreeMap<u32, String> {
        let rows: Vec<(u32, String)> = serde_json::from_value(qml.parse_js_property(state, prop))
            .unwrap_or_else(|err| panic!("invalid flag table `{prop}`: {err}"));
        rows.into_iter().collect()
    };
    let expected_map = |labels: &[(u32, &str)]| -> BTreeMap<u32, String> {
        labels.iter().map(|(b, l)| (*b, (*l).to_owned())).collect()
    };
    let gates: Vec<(u32, &str)> = TrailGateMask::FLAG_LABELS
        .iter()
        .map(|(f, l)| (f.bits(), *l))
        .collect();
    let limits: Vec<(u32, &str)> = TrailLimitMask::FLAG_LABELS
        .iter()
        .map(|(f, l)| (f.bits(), *l))
        .collect();
    let exps: Vec<(u32, &str)> = TrailExperimentsMask::FLAG_LABELS
        .iter()
        .map(|(f, l)| (f.bits(), *l))
        .collect();
    assert_eq!(
        parse_flag_table("trailGateFlagLabels"),
        expected_map(&gates)
    );
    assert_eq!(
        parse_flag_table("trailLimitFlagLabels"),
        expected_map(&limits)
    );
    assert_eq!(parse_flag_table("trailExpFlagLabels"), expected_map(&exps));
}

#[test]
fn qml_connections_wire_real_handlers() {
    let qml = ParsedQml::parse(FLOAT_OUT_BOY_QML, "ui.qml");
    let vesc_connection = qml.object_by_id("vescConnection");
    assert_eq!(
        vesc_connection.bindings.get("target").map(String::as_str),
        Some("VescIf")
    );
    assert_eq!(
        vesc_connection
            .functions
            .get("onPortConnectedChanged")
            .map(String::as_str),
        Some(
            "function onPortConnectedChanged(){state.resetTrailConfigState();if(VescIf.isPortConnected()){commands.sendGetTrailConfig();commands.sendTrailTelemetry();}}"
        )
    );
    assert_eq!(
        vesc_connection
            .functions
            .get("onUnintentionalBleDisconnect")
            .map(String::as_str),
        Some("function onUnintentionalBleDisconnect(){state.resetTrailConfigState();}")
    );

    let trail_presets = qml.object_by_id("trailPresets");
    let state_conn_src = trail_presets
        .properties
        .get("stateConnections")
        .and_then(|p| p.value_src.as_deref())
        .expect("trailPresets.stateConnections");
    assert!(state_conn_src.contains("target:mainItem.state"));
    let preset_connections = qml
        .objects_of_type("Connections")
        .into_iter()
        .find(|c| c.bindings.get("target").map(String::as_str) == Some("mainItem.state"))
        .expect("Connections targeting mainItem.state");
    assert_eq!(
        preset_connections
            .functions
            .get("onTrailConfigLoadedChanged")
            .map(String::as_str),
        Some("function onTrailConfigLoadedChanged(){trailPresets.refreshLivePresetLabel();}")
    );
    assert_eq!(
        preset_connections
            .functions
            .get("onTrailConfigSynced")
            .map(String::as_str),
        Some("function onTrailConfigSynced(){trailPresets.refreshLivePresetLabel();}")
    );
}

#[test]
fn qml_timers_wire_real_handlers() {
    let qml = ParsedQml::parse(FLOAT_OUT_BOY_QML, "ui.qml");
    let trail_poll_timer = qml.object_by_id("trailPollTimer");
    let watchdog_timer = qml.object_by_id("packageConnectionWatchdog");
    let timers = qml.objects_of_type("Timer");

    assert_eq!(
        watchdog_timer.bindings.get("interval").map(String::as_str),
        Some("5000")
    );
    assert!(
        watchdog_timer
            .bindings
            .get("onTriggered")
            .is_some_and(|s| s.contains("state.resetTrailConfigState()"))
    );

    assert_eq!(
        trail_poll_timer
            .bindings
            .get("interval")
            .map(String::as_str),
        Some("100")
    );
    assert_eq!(
        trail_poll_timer.bindings.get("repeat").map(String::as_str),
        Some("true")
    );
    assert_eq!(
        trail_poll_timer.bindings.get("running").map(String::as_str),
        Some("state.commsState===state.comms_Initialized")
    );
    assert!(
        trail_poll_timer
            .bindings
            .get("onTriggered")
            .is_some_and(|s| s.contains("state.expirePendingTrailWrite()")
                && s.contains("commands.sendTrailTelemetry()")
                && s.contains("trailSessionInfo.configCrc32!==state.trailConfigCrc32"))
    );

    let write_timeout_timer = timers
        .iter()
        .find(|t| {
            t.bindings
                .get("onTriggered")
                .is_some_and(|s| s.contains("state.expirePendingTrailWrite()"))
                && t.bindings.get("running").map(String::as_str)
                    == Some("state.trailConfigWritePending")
        })
        .expect("Timer expiring pending trail writes");
    assert_eq!(
        write_timeout_timer
            .bindings
            .get("repeat")
            .map(String::as_str),
        Some("true")
    );
    assert_eq!(
        write_timeout_timer
            .bindings
            .get("interval")
            .map(String::as_str),
        Some("200")
    );
}

#[test]
fn qml_trail_masks_and_ack_guards_match_protocol() {
    let qml = ParsedQml::parse(FLOAT_OUT_BOY_QML, "ui.qml");
    let state = qml.object_by_id("state");
    let alerts = qml.object_by_id("alerts");
    let commands = qml.object_by_id("commands");

    // 32-bit bitmasks and large unsigned scalars must be `real` to avoid ARM64 QML int32 saturation.
    for prop in [
        "trailGateMask",
        "trailLimitMask",
        "trailLatchedGateMask",
        "trailLatchedLimitMask",
        "trailExpValidMask",
        "trailConfigCrc32",
        "trailSessionReqMs",
    ] {
        let decl = state
            .properties
            .get(prop)
            .unwrap_or_else(|| panic!("missing state.{prop}"));
        assert_eq!(decl.ty, "real", "state.{prop} must be `real`");
    }
    let active_alerts = alerts
        .properties
        .get("activeAlertsMask")
        .expect("missing alerts.activeAlertsMask");
    assert_eq!(active_alerts.ty, "real");

    assert_eq!(
        state
            .properties
            .get("isParked")
            .and_then(|p| p.value_src.as_deref()),
        Some("commsState===comms_Initialized&&trailTelemetryValid&&trailSaveReadiness===4")
    );
    let _invalidate_fn = state
        .functions
        .get("invalidateTrailSessionInfo")
        .expect("invalidateTrailSessionInfo");

    let recv_cfg = state
        .functions
        .get("receiveTrailConfig")
        .expect("receiveTrailConfig");
    assert!(recv_cfg.contains("magic!==0x314C5254||ver!==3"));
    assert!(recv_cfg.contains("var keepUnsaved=ackStatus===0&&trailConfigLoaded&&trailConfigUnsaved&&recvdCrc===trailConfigCrc32;"));
    assert!(recv_cfg.contains("if(ackStatus!==0&&trailExpectedWriteCrc<0){trailPendingWriteCount=Math.max(0,trailPendingWriteCount-1);return;}"));
    assert!(
        recv_cfg.contains(
            "if(ackStatus===4&&trailPendingWriteCount>1){trailPendingWriteCount--;return;}"
        )
    );
    assert!(recv_cfg.contains("if(ackStatus!==0&&ackStatus!==4&&recvdCrc!==trailExpectedWriteCrc){trailPendingWriteCount=Math.max(0,trailPendingWriteCount-1);return;}"));
    assert!(recv_cfg.contains(
        "if(ackStatus!==0){trailExpectedWriteCrc=-1;trailPendingWriteCount=Math.max(0,trailPendingWriteCount-1);}"
    ));

    let send_cfg = commands
        .functions
        .get("sendSetTrailConfig")
        .expect("sendSetTrailConfig");
    assert!(send_cfg.contains(
        "if(state.trailConfigWritePending){state.trailConfigWriteStatus=\"Write already pending\";return;}"
    ));

    let recv_telem = state
        .functions
        .get("receiveTrailTelemetry")
        .expect("receiveTrailTelemetry");
    assert!(recv_telem.contains(&format!(
        "if(dv.byteLength<{})",
        TrailTelemetryV1::RESPONSE_BYTES
    )));
    assert!(recv_telem.contains("trailPersistStatus=dv.getUint8(81);"));
    assert!(recv_telem.contains("trailSaveReadiness=dv.getUint8(82);"));
    assert!(recv_telem.contains("var learnedMass=dv.getFloat32(88,true);"));
    assert!(recv_telem.contains("trailTelemetryIntervalValid=trailIntervalSamples>0"));

    let on_app_data = commands
        .functions
        .get("onCustomAppDataReceived")
        .expect("onCustomAppDataReceived");
    assert!(on_app_data.contains("if(dv.byteLength<186){return;}"));
    assert!(on_app_data.contains("if(dv.byteLength<187){return;}"));
    assert!(on_app_data.contains("if(dv.byteLength<38){return;}"));
    assert!(on_app_data.contains("if(dv.byteLength<188){return;}"));

    assert!(FLOAT_OUT_BOY_QML.contains("function onTrailConfigSynced()"));
    assert!(FLOAT_OUT_BOY_QML.contains("state.resetTrailConfigState();state.trailConfigCrc32=0"));
}

#[test]
fn qml_dashboard_motor_config_and_preset_bindings_resolve_declared_ids() {
    let qml = ParsedQml::parse(FLOAT_OUT_BOY_QML, "ui.qml");
    let main_item = qml.object_by_id("mainItem");
    let motor_config = qml.object_by_id("motorConfig");

    let mut declared_main: BTreeSet<&str> = BTreeSet::new();
    for key in main_item.properties.keys() {
        declared_main.insert(key.as_str());
    }
    for key in main_item.functions.keys() {
        declared_main.insert(key.as_str());
    }
    for ident in qml.referenced_member_names("mainItem") {
        assert!(
            declared_main.contains(ident.as_str()),
            "ui.qml references undeclared mainItem member `{ident}` (possible sibling QML id scope error)"
        );
    }

    let mut declared_motor: BTreeSet<&str> = BTreeSet::new();
    for key in motor_config.properties.keys() {
        declared_motor.insert(key.as_str());
    }
    for key in motor_config.functions.keys() {
        declared_motor.insert(key.as_str());
    }
    assert_eq!(
        motor_config
            .properties
            .get("tempMotorStart")
            .and_then(|p| p.value_src.as_deref()),
        Some("mcConfig.getParamDouble(\"l_temp_motor_start\")")
    );
    assert_eq!(
        motor_config
            .properties
            .get("currentMin")
            .and_then(|p| p.value_src.as_deref()),
        Some("mcConfig.getParamDouble(\"l_current_min\")")
    );
    for required in [
        "tempMotorStart",
        "tempFetStart",
        "currentMin",
        "currentMax",
        "inCurrentMin",
        "inCurrentMax",
    ] {
        assert!(
            declared_motor.contains(required),
            "motorConfig missing `{required}`"
        );
    }
    for ident in qml.referenced_member_names("motorConfig") {
        assert!(
            declared_motor.contains(ident.as_str()),
            "ui.qml references undeclared motorConfig property `{ident}`"
        );
    }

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
        "enabled:mainItem.state.commsState===mainItem.state.comms_Initialized&&!mainItem.state.trailConfigWritePending"
    ));
    assert!(FLOAT_OUT_BOY_QML.contains(
        "height:Math.max(presetsColumn.implicitHeight+0.30*mainItem.unit,presetsPage.height)"
    ));
    assert!(FLOAT_OUT_BOY_QML.contains(
        "applyConfigDialog.trailWarnings.length>0||applyConfigDialog.invalidConfigValues.length>0?0:Dialog.Apply"
    ));
}

#[test]
fn qml_data_tab_shows_trail_feel_and_contact_debug_telemetry() {
    assert!(FLOAT_OUT_BOY_QML.contains("readonly property int c_TRAIL_CONTACT_TELEMETRY:48"));
    assert!(FLOAT_OUT_BOY_QML.contains("function sendTrailContactTelemetry()"));
    assert!(
        FLOAT_OUT_BOY_QML
            .contains("else if(msgtype===c_TRAIL_CONTACT_TELEMETRY){if(dv.byteLength<72){return;}")
    );
    assert!(
        FLOAT_OUT_BOY_QML
            .contains("function receiveTrailContactTelemetry(dv){if(dv.byteLength<72){return;}")
    );
    assert!(
        FLOAT_OUT_BOY_QML.contains(
            "if(bottomStackTabs.currentIndex===2){commands.sendTrailContactTelemetry();}"
        )
    );
    assert!(FLOAT_OUT_BOY_QML.contains("function contactRegimeLabel(r)"));
    assert!(FLOAT_OUT_BOY_QML.contains("function contactFlagLabels(mask)"));
    assert!(FLOAT_OUT_BOY_QML.contains("text:\"Control & Load\""));
    assert!(FLOAT_OUT_BOY_QML.contains("text:\"Kinematics & Gates\""));
    assert!(FLOAT_OUT_BOY_QML.contains("text:\"Contact Observer\""));
    assert!(FLOAT_OUT_BOY_QML.contains("text:\"AHRS & Plant ID\""));
    assert!(FLOAT_OUT_BOY_QML.contains("trailLatchedLimitMask=dv.getUint32(40,true)>>>0"));
    assert!(FLOAT_OUT_BOY_QML.contains("trailFocDutyPred=dv.getFloat32(184,true)"));
    assert!(FLOAT_OUT_BOY_QML.contains("trailContactSpinMaxMs=dv.getUint16(70,true)"));
}

#[test]
fn qml_upper_hud_integrates_trail_feel_visuals_and_toggles() {
    assert!(FLOAT_OUT_BOY_QML.contains(
        "else{contactTick=(contactTick+1)%2;if(contactTick===0){commands.sendTrailContactTelemetry();}}"
    ));
    assert!(FLOAT_OUT_BOY_QML.contains("property int speedSubMode:0"));
    assert!(FLOAT_OUT_BOY_QML.contains("property bool hudShowLoadBar:false"));
    assert!(FLOAT_OUT_BOY_QML.contains("property string hudContactAlertText:"));
    assert!(FLOAT_OUT_BOY_QML.contains("property string hudLimiterText:"));
    assert!(FLOAT_OUT_BOY_QML.contains("property real secondaryValue:NaN"));
    assert!(FLOAT_OUT_BOY_QML.contains("Rectangle{id:secondaryMarker"));
    assert!(FLOAT_OUT_BOY_QML.contains(
        "secondaryValue:state.trailHudLive&&Number.isFinite(state.trailFocDutyPred)?state.trailFocDutyPred*100:NaN"
    ));
    assert!(FLOAT_OUT_BOY_QML.contains("Text{id:statusTextTrail"));
    assert!(FLOAT_OUT_BOY_QML.contains("onClicked:{bottomStackTabs.currentIndex=3;}"));
    assert!(FLOAT_OUT_BOY_QML.contains("MouseArea{id:speedSubModeTap"));
    assert!(FLOAT_OUT_BOY_QML.contains("MouseArea{id:hudLoadBarTap"));
    assert!(FLOAT_OUT_BOY_QML.contains("Rectangle{id:loadDeadbandPosTick"));
    assert!(FLOAT_OUT_BOY_QML.contains("Rectangle{id:loadDeadbandNegTick"));
    assert!(FLOAT_OUT_BOY_QML.contains("property bool trailLoadKnown:"));
    assert!(FLOAT_OUT_BOY_QML.contains("property real trailGroundOpacity:"));
    assert!(FLOAT_OUT_BOY_QML.contains("property real trailAirDrop:"));
    assert!(FLOAT_OUT_BOY_QML.contains("property string satText:state.hudLimiterText"));
}
