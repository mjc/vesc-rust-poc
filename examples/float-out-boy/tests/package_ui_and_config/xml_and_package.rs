use crate::qml_harness::{FLOAT_OUT_BOY_PKGDESC, FLOAT_OUT_BOY_QML, ParsedQml};
use flate2::read::ZlibDecoder;
use std::io::Read;

fn float_out_boy_config_xml() -> String {
    let compressed = include_bytes!("../../src/conf/float_out_boy_config.dat");
    let mut xml = String::new();
    ZlibDecoder::new(&compressed[4..])
        .read_to_string(&mut xml)
        .expect("Float Out Boy config XML");
    xml
}

fn xml_parameter<'a>(xml: &'a str, name: &str) -> &'a str {
    let start_tag = format!("<{name}>");
    let end_tag = format!("</{name}>");
    let start = xml.find(&start_tag).expect("config parameter start");
    let end = xml[start..].find(&end_tag).expect("config parameter end");
    &xml[start..start + end + end_tag.len()]
}

fn xml_tag_value<'a>(block: &'a str, tag: &str) -> Option<&'a str> {
    let opening = format!("<{tag}>");
    let closing = format!("</{tag}>");
    let value = block.split_once(&opening)?.1.split_once(&closing)?.0;
    Some(value.trim())
}

fn integer_parameter_blocks(xml: &str) -> Vec<(String, &str)> {
    let params_start = xml.find("<Params>").expect("<Params> start") + "<Params>".len();
    let params_end = xml[params_start..]
        .find("</Params>")
        .expect("</Params> end")
        + params_start;
    let mut cursor = params_start;
    let mut blocks = Vec::new();
    while cursor < params_end {
        let Some(open_rel) = xml[cursor..params_end].find('<') else {
            break;
        };
        let open = cursor + open_rel;
        let Some(gt_rel) = xml[open..params_end].find('>') else {
            break;
        };
        let name = &xml[open + 1..open + gt_rel];
        let closing = format!("</{name}>");
        let close_rel = xml[open + gt_rel + 1..params_end]
            .find(&closing)
            .expect("parameter closing tag");
        let block_end = open + gt_rel + 1 + close_rel + closing.len();
        let block = &xml[open..block_end];
        if xml_tag_value(block, "type") == Some("2") {
            blocks.push((name.to_owned(), block));
        }
        cursor = block_end;
    }
    blocks
}

fn integer_wire_range(vtx: u8) -> Option<(i64, i64)> {
    match vtx {
        1 => Some((i64::from(u8::MIN), i64::from(u8::MAX))),
        2 => Some((i64::from(i8::MIN), i64::from(i8::MAX))),
        3 => Some((i64::from(u16::MIN), i64::from(u16::MAX))),
        4 => Some((i64::from(i16::MIN), i64::from(i16::MAX))),
        5 => Some((i64::from(u32::MIN), i64::from(u32::MAX))),
        6 => Some((i64::from(i32::MIN), i64::from(i32::MAX))),
        _ => None,
    }
}

fn integer_wire_round_trip(value: i64, vtx: u8) -> i64 {
    match vtx {
        1 => i64::from(u8::try_from(value).expect("u8 range")),
        2 => i64::from(i8::try_from(value).expect("i8 range")),
        3 => i64::from(u16::try_from(value).expect("u16 range")),
        4 => i64::from(i16::try_from(value).expect("i16 range")),
        5 => i64::from(u32::try_from(value).expect("u32 range")),
        6 => i64::from(i32::try_from(value).expect("i32 range")),
        _ => panic!("unsupported integer parameter wire type"),
    }
}

#[test]
fn config_xml_has_float_out_boy_identity_and_no_refloat() {
    let xml = float_out_boy_config_xml();

    assert!(xml.contains("<valString>FloatOutBoyConfig</valString>"));
    assert!(xml.contains("<longName>Float Out Boy Cfg</longName>"));
    assert!(!xml.to_ascii_lowercase().contains("refloat"));
}

#[test]
fn checked_config_source_matches_packaged_blob() {
    let expected = include_str!("../../src/conf/settings.xml");
    assert_eq!(float_out_boy_config_xml(), expected);
}

#[test]
fn integer_ui_ranges_fit_wire_types() {
    let xml = include_str!("../../src/conf/settings.xml");

    for (name, block) in integer_parameter_blocks(xml) {
        let min = xml_tag_value(block, "minInt")
            .expect("integer parameter minimum")
            .parse::<i64>()
            .expect("integer parameter minimum value");
        let max = xml_tag_value(block, "maxInt")
            .expect("integer parameter maximum")
            .parse::<i64>()
            .expect("integer parameter maximum value");
        let vtx = xml_tag_value(block, "vTx")
            .expect("integer parameter wire type")
            .parse::<u8>()
            .expect("integer parameter wire type value");
        let (wire_min, wire_max) =
            integer_wire_range(vtx).expect("supported integer parameter wire type");

        assert!(
            (wire_min..=wire_max).contains(&min) && (wire_min..=wire_max).contains(&max),
            "{name} range {min}..={max} does not fit vTx {vtx} range {wire_min}..={wire_max}"
        );
        assert_eq!(integer_wire_round_trip(min, vtx), min, "{name} minimum");
        assert_eq!(integer_wire_round_trip(max, vtx), max, "{name} maximum");
    }
}

#[test]
fn float_out_boy_main_forbids_unsafe_and_descriptor_is_compatible() {
    let float_out_boy_main = include_str!("../../src/main.rs");
    assert!(float_out_boy_main.contains("#![forbid(unsafe_code)]"));

    let pkgdesc = ParsedQml::parse(FLOAT_OUT_BOY_PKGDESC, "pkgdesc.qml");
    let desc = pkgdesc.root_object();
    assert_eq!(desc.type_name, "Item");
    assert_eq!(
        desc.properties
            .get("pkgName")
            .and_then(|p| p.value_src.as_deref()),
        Some("\"Float Out Boy\"")
    );
    assert_eq!(
        desc.properties
            .get("pkgDescriptionMd")
            .and_then(|p| p.value_src.as_deref()),
        Some("\"README.md\"")
    );
    assert_eq!(
        desc.properties
            .get("pkgLisp")
            .and_then(|p| p.value_src.as_deref()),
        Some("\"code.lisp\"")
    );
    assert_eq!(
        desc.properties
            .get("pkgQml")
            .and_then(|p| p.value_src.as_deref()),
        Some("\"ui.qml\"")
    );
    assert_eq!(
        desc.properties
            .get("pkgQmlIsFullscreen")
            .and_then(|p| p.value_src.as_deref()),
        Some("false")
    );
    assert_eq!(
        desc.properties
            .get("pkgOutput")
            .and_then(|p| p.value_src.as_deref()),
        Some("\"Float-Out-Boy-0.1.0.vescpkg\"")
    );
    let compat = desc
        .functions
        .get("isCompatible")
        .expect("pkgdesc.qml defines isCompatible");
    assert!(compat.contains("fwRxParams.hwTypeStr().toLowerCase() != \"vesc\""));
    assert!(compat.contains("return false;"));
    assert!(compat.contains("return true;"));
    assert!(include_str!("../../package/code.lisp").contains("(trap (set-batt-soc-mode 2))"));
}

#[test]
fn config_xml_has_integer_axis_fault_limits() {
    let xml = float_out_boy_config_xml();

    for name in ["fault_pitch", "fault_roll"] {
        let parameter = xml_parameter(&xml, name);
        assert!(parameter.contains("<type>2</type>"));
        assert!(parameter.contains("<minInt>45</minInt>"));
        assert!(parameter.contains("<maxInt>90</maxInt>"));
        assert!(parameter.contains("<stepInt>5</stepInt>"));
        assert!(parameter.contains("<valInt>60</valInt>"));
    }
}

#[test]
fn config_xml_removes_retired_refloat_algorithm_fields() {
    let xml = float_out_boy_config_xml();

    for removed in [
        "<kp_brake>",
        "<kp2_brake>",
        "<atr.transition_boost>",
        "<atr.filter.time_constant>",
        "<atr.filter.on_speed_time_constant>",
        "<atr.filter.off_speed_time_constant>",
        "<torque_tilt.filter.time_constant>",
        "<torque_tilt.filter.on_speed_limit>",
        "<torque_tilt.filter.off_speed_limit>",
        "<turn_tilt.filter.time_constant>",
        "<booster_angle>",
        "<brkbooster_angle>",
        "<torquetilt_strength>",
        "<turntilt_strength>",
        "<atr_strength_up>",
        "<braketilt_strength>",
        "<atr_filter>",
        "<hertz>",
        "<turntilt_speed>",
        "<inputtilt_speed>",
        "<atr_response_boost>",
        "<subgroupName>ATR</subgroupName>",
        "::sep::Brake Scaling",
        "::sep::Torque Tiltback",
        "::sep::Turn Tiltback",
        "::sep::Booster (Acceleration)",
        "::sep::Booster (Braking)",
        "<param>kp_brake</param>",
        "<param>kp2_brake</param>",
    ] {
        assert!(
            !xml.contains(removed),
            "unexpected retired XML entry {removed}"
        );
    }
    assert!(xml.contains("<motor_current_filter>"));
    assert!(xml.contains("<hardware.swap_footpad_adcs>"));
    assert!(xml.contains("<subgroupName>Tune</subgroupName>"));
    assert!(xml.contains("<subgroupName>Tune Modifiers</subgroupName>"));
    assert!(xml.contains("<param>::sep::Nose Angling</param>"));
}

#[test]
fn config_xml_strips_description_tooltips_while_keeping_params() {
    let xml = float_out_boy_config_xml();
    assert!(!xml.contains("<description"));
    assert!(!xml.contains("</description>"));

    let simple_start = xml_parameter(&xml, "startup_simplestart_enabled");
    let leds_on = xml_parameter(&xml, "leds.on");
    let headlights_on = xml_parameter(&xml, "leds.headlights_on");

    assert!(simple_start.contains("<longName>Enable Simple Start</longName>"));
    assert!(leds_on.contains("<longName>LEDs On</longName>"));
    assert!(headlights_on.contains("<longName>Headlights On</longName>"));
}

#[test]
fn config_xml_has_motor_utilization_status_settings() {
    let xml = float_out_boy_config_xml();
    let utilization = xml_parameter(&xml, "leds.status.motor_utilization_threshold");

    assert!(utilization.contains("<valDouble>0.6</valDouble>"));
    assert!(!utilization.contains("<description"));
    assert!(xml.contains("<leds.status.red_bar_percentage>"));
    assert!(!xml.contains("<leds.status.duty_threshold>"));
}

#[test]
fn qml_drops_legacy_refloat_and_chart_symbols() {
    assert!(!FLOAT_OUT_BOY_QML.contains("[tuneManager.packageName,\"Refloat\"].includes"));
    assert!(!FLOAT_OUT_BOY_QML.contains("Refloat"));
    assert!(!FLOAT_OUT_BOY_QML.contains("text:\"Refloat"));
    assert!(!FLOAT_OUT_BOY_QML.contains("leds.status.duty_threshold"));
    assert!(!FLOAT_OUT_BOY_QML.contains("var tuneSafetyOverrides="));

    for removed in [
        "tuneArchiveDialog",
        "float_package_tunes_via_http",
        "editTuneDialog",
        "parseCsv",
        "function parseCsv",
        "loadTuneArchive",
        "saveTuneArchive",
        "getTuneArchiveDate",
        "normalizeArchiveTune",
        "loadTune",
        "saveTune",
        "eraseTune",
        "createTune",
        "updateTune",
        "tuneSlotCount",
        "showTuneDiffCount",
        "downloadTunesButton",
        "tunesPage",
        "convertTuneDialog",
        "canConvertFrom12",
        "convertFromOldFormat",
        "convertToOldFormat",
        "migrateTune",
        "torqueConstantRatio",
        "torqueConversionDiff",
        "applyTorqueConversion",
        "replaceProperty",
        "Convert from 1.2",
        "prefTuneSlotCount",
        "prefShowTuneDiffCount",
        "trailFeelSafeModeConfirmed",
        "Disabled (Safe Mode)",
        "c_RC_MOVE",
        "sendRcMove",
        "\"footpad.adc1\"",
        "\"footpad.adc2\"",
        "\"booster.current\"",
        "\"booster.torque\"",
        "\"atr.transition_boost\"",
        "\"brake_tilt.setpoint\"",
        "\"turn_tilt.setpoint\"",
        "Requested current",
        "Filtered current",
        "Remote input",
        "Remote Tilt setpoint",
        "c_DATA_RECORD",
        "c_DATA_RECORD_HEADER",
        "c_DATA_RECORD_DATA",
        "rtPlot",
        "recordedPlot",
        "OverlayPlot",
        "PlotData",
        "RecordedPlotData",
        "plotSeriesMetaData",
        "plotMaxWindowMinutes",
        "toggleDataPlotButton",
        "sendDataRecordControl",
        "Shadow Compare",
        "trailModeCombo",
        "trailShadowSwitch",
        "ObserverOnly",
        "theta_load_shadow_deg",
        "setpoint_shadow_deg",
        "i_cmd_shadow_a",
        "text:\"Ride Preset\"",
        "applyRidePreset",
        "draftPresetLabel",
        "trailSessionInfo.torqueConstant/(trailSessionInfo.wheelRadiusM*trailRlsKaEst)",
        "disengageSettleTimer",
        "Math.abs(rtData[\"speed\"])>0.9",
        "((trailGateMask>>>0)&0x200)!==0",
        "kp_brake",
        "kp2_brake",
    ] {
        assert!(
            !FLOAT_OUT_BOY_QML.contains(removed),
            "retired QML symbol `{removed}` still present"
        );
    }
    assert!(!FLOAT_OUT_BOY_QML.contains("TabButton{text:\"Tunes\"}"));
}

#[test]
fn qml_keeps_expected_ui_tabs_and_trail_controls() {
    for required in [
        "TabButton{text:\"Presets\"}",
        "TabButton{text:\"Control\"}",
        "TabButton{text:\"Data\"}",
        "TabButton{text:\"Trail\"}",
        "property string tabTitle:\"Float Out Boy\"",
        "text:\"Float Out Boy 0.1.0\"",
        "Popup{id:remoteOverlay",
        "text:\"Fullscreen Remote\"",
        "function sendRemote(value)",
        "var data=createData(3,c_REMOTE)",
        "commands.sendRemote(remoteOverlay.value)",
        "standardButton(Dialog.Close).text=\"Keep Defaults\"",
        "Glow{anchors.fill:uiHintRect",
        "\"persistent_fatal_error\"",
        "Column{id:debugColumn",
        "text:\"Trail Feel Debug\"",
        "DebugField{label:\"Trail load\"",
        "DebugField{label:\"Aided pitch\"",
        "DebugField{label:\"RLS k_a\"",
        "state.trailObserverStatusText()",
        "state.formatTrailUnit((state.trailExpValidMask&0x02)!==0,state.trailCurvatureRate,2,\" rad/s\")",
        "state.formatTrailUnit((state.trailExpValidMask&0x04)!==0,state.trailPitchAided,2,\"°\")",
        "state.trailTelemetryValid&&state.trailRlsValid&&state.trailLearnedMassKg>0",
        "dv.getUint8(80)",
        "CloseToolButton",
        "trailCsvRecording",
        "uploadTrailCsv",
        "\"adc_left\"",
        "\"adc_right\"",
        "\"remote.setpoint\"",
        "state.trailConfigRaw.length!==184",
        "enabled:state.trailConfigLoaded&&!state.trailConfigPending",
        "Advanced Terrain Shaping",
        "Uphill Lift:",
        "Downhill Tilt:",
        "Bump Punch:",
        "Max Uphill Tilt:",
        "text:\"Aided AHRS\"",
        "text:\"Auto-Calibrate Mass\"",
        "text:\"Use Learned\"",
        "text:\"Slip Traction Ctrl\"",
        "text:\"Spinup Cap\"",
        "text:\"Airborne Cap\"",
        "text:\"Early HV Pushback\"",
        "Load FF:",
        "Bump FF:",
        "text:\"Light\"",
        "text:\"Medium\"",
        "text:\"Heavy\"",
        "trailPage.draftMassKg=60.0",
        "trailPage.draftMassKg=85.0",
        "trailPage.draftMassKg=110.0",
        "width:parent.width-0.4*mainItem.unit",
        "wrapMode:Text.WordWrap\ntext:\"Optional total rider + board mass hint",
        "Dl.FileDialog{id:csvSaveDialog",
        "nameFilters:[\"CSV (*.csv)\"]",
        "BaseDialog{id:csvExportDialog",
        "TextArea{id:csvTextArea",
        "text:\"CSV Text Box\"",
        "function copyTrailCsvToClipboard(",
        "text:\"Copy CSV\"",
        "function buildTrailCsv()",
        "text:\"Reset Default Tune\"",
        "trailUploadUrl",
        "text:mainItem.state.trailConfigWriteStatus",
        "visible:trailPresets.livePresetLabel===\"Custom\"",
        "applyConfigDialog.show(tuneManager.defaultTuneConfig(),false,true);",
        "onClicked:{commands.sendSetTrailConfig(trailPresets.draftConfig(),false);}",
        "onClicked:{commands.sendSetTrailConfig(trailPresets.draftConfig(),true);}",
        "visible:mainItem.state.trailRlsValid&&mainItem.state.trailLearnedMassKg",
        "Math.round(mainItem.state.trailLearnedMassKg*2)/2",
    ] {
        assert!(
            FLOAT_OUT_BOY_QML.contains(required),
            "missing expected QML UI element `{required}`"
        );
    }

    assert_eq!(
        FLOAT_OUT_BOY_QML
            .matches("readonly property var trailRidePresets:[")
            .count(),
        1
    );
}
