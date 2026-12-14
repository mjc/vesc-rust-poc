use crate::cli::{Command, parse_args};

#[test]
fn parse_args_and_patch_map_fob_trail_config_flags() {
    let Command::FobTrailConfig(args) = parse_args([
        "cargo-vescpkg",
        "fob-trail-config",
        "--mode",
        "trail-feel",
        "--calibration-id",
        "12",
        "--k-a",
        "1.25",
        "--a-rr",
        "0.2",
    ])
    .expect("fob-trail-config args") else {
        panic!("expected FobTrailConfig command");
    };
    assert!(!matches!(
        args.clone()
            .try_into_operation()
            .map(|(_, operation)| operation)
            .expect("config operation"),
        super::TrailConfigOp::Read
    ));
    let patched = super::apply_trail_config_patch(
        float_out_boy_protocol::trail::TrailConfigV1::DEFAULT,
        &args,
    )
    .expect("valid patch");
    assert_eq!(
        patched.encode()[6],
        float_out_boy_protocol::trail::TrailMode::TrailFeel.id()
    );
    assert_eq!(patched.calibration_id, 12);
    assert_eq!(patched.load_gain_up_deg_per_m_s2, 1.25);
    assert_eq!(patched.rolling_resistance_accel_m_s2, 0.2);

    let Command::FobTrailConfig(bad_args) =
        parse_args(["cargo-vescpkg", "fob-trail-config", "--mass-kg", "1000"])
            .expect("parsed bad mass arg")
    else {
        panic!("expected FobTrailConfig command");
    };
    assert!(
        super::apply_trail_config_patch(
            float_out_boy_protocol::trail::TrailConfigV1::DEFAULT,
            &bad_args
        )
        .is_err()
    );

    let Command::FobTrailConfig(seed_args) = parse_args([
        "cargo-vescpkg",
        "fob-trail-config",
        "--seed-ka-prior",
        "--wheel-diameter-m",
        "0.2921",
        "--motor-poles",
        "30",
        "--flux-linkage-wb",
        "0.027",
        "--mass-kg",
        "100",
    ])
    .expect("parsed seed ka args") else {
        panic!("expected FobTrailConfig command");
    };
    let seeded = super::apply_trail_config_patch(
        float_out_boy_protocol::trail::TrailConfigV1::DEFAULT,
        &seed_args,
    )
    .expect("valid seed ka prior");
    assert!((seeded.wheel_radius_m - 0.14605).abs() < 1e-5);
    assert!((seeded.torque_constant_nm_per_a - 0.6075).abs() < 1e-5);
    let ka_prior = seeded.torque_constant_nm_per_a / (seeded.wheel_radius_m * seeded.mass_kg);
    assert!((ka_prior - 0.041_595).abs() < 1e-5);

    let Command::FobTrailConfig(missing_diameter_args) = parse_args([
        "cargo-vescpkg",
        "fob-trail-config",
        "--seed-ka-prior",
        "--motor-poles",
        "30",
        "--flux-linkage-wb",
        "0.027",
        "--mass-kg",
        "100",
    ])
    .expect("parsed seed ka args without wheel diameter") else {
        panic!("expected FobTrailConfig command");
    };
    let err = super::apply_trail_config_patch(
        float_out_boy_protocol::trail::TrailConfigV1::DEFAULT,
        &missing_diameter_args,
    )
    .expect_err("omitting --wheel-diameter-m when wheel_radius_m is auto must error");
    assert!(err.contains("--wheel-diameter-m"), "unexpected err: {err}");

    let with_explicit_radius = super::apply_trail_config_patch(
        float_out_boy_protocol::trail::TrailConfigV1 {
            wheel_radius_m: 0.14605,
            ..float_out_boy_protocol::trail::TrailConfigV1::DEFAULT
        },
        &missing_diameter_args,
    )
    .expect("existing non-zero wheel_radius_m should allow omitting --wheel-diameter-m");
    assert!((with_explicit_radius.wheel_radius_m - 0.14605).abs() < 1e-5);
    assert!((with_explicit_radius.torque_constant_nm_per_a - 0.6075).abs() < 1e-5);

    let default_line =
        super::format_trail_config_summary(&float_out_boy_protocol::trail::TrailConfigV1::DEFAULT);
    assert!(default_line.contains("wheel_radius_m=auto"));
    assert!(default_line.contains("torque_constant_nm_per_a=auto"));
    assert!(default_line.contains("k_a_prior_m_s2_per_a=0.000000"));
    assert!(!default_line.contains("inf") && !default_line.contains("NaN"));

    let auto_radius_explicit_kt_line =
        super::format_trail_config_summary(&float_out_boy_protocol::trail::TrailConfigV1 {
            torque_constant_nm_per_a: 0.6075,
            ..float_out_boy_protocol::trail::TrailConfigV1::DEFAULT
        });
    assert!(auto_radius_explicit_kt_line.contains("wheel_radius_m=auto"));
    assert!(auto_radius_explicit_kt_line.contains("k_a_prior_m_s2_per_a=0.000000"));
    assert!(
        !auto_radius_explicit_kt_line.contains("inf")
            && !auto_radius_explicit_kt_line.contains("NaN")
    );

    let seeded_line = super::format_trail_config_summary(&seeded);
    assert!(seeded_line.contains("wheel_radius_m=0.14605"));
    assert!(seeded_line.contains("k_a_prior_m_s2_per_a=0.041595"));
}

#[test]
fn fob_trail_config_exit_code_fails_on_reject_or_persistence_failure() {
    use float_out_boy_protocol::trail::TrailConfigAckStatus;

    assert_eq!(
        super::exit_code_for_trail_config_ack(TrailConfigAckStatus::AppliedAndPersisted),
        std::process::ExitCode::SUCCESS
    );
    assert_eq!(
        super::exit_code_for_trail_config_ack(TrailConfigAckStatus::AppliedInMemoryOnly),
        std::process::ExitCode::SUCCESS
    );
    assert_ne!(
        super::exit_code_for_trail_config_ack(TrailConfigAckStatus::RejectedInvalidPayload),
        std::process::ExitCode::SUCCESS
    );
    assert_ne!(
        super::exit_code_for_trail_config_ack(TrailConfigAckStatus::AppliedPersistenceFailed),
        std::process::ExitCode::SUCCESS
    );
}

#[test]
fn fob_trail_config_parses_and_patches_guard_flags() {
    let Command::FobTrailConfig(args) = parse_args([
        "cargo-vescpkg",
        "fob-trail-config",
        "--mode",
        "trail-feel",
        "--gains-enable",
        "true",
        "--unloaded-spinup-cap",
        "true",
        "--airborne-iq-cap",
        "true",
        "--early-hv-pushback",
        "true",
        "--aided-ahrs",
        "true",
        "--aided-ahrs-strength",
        "0.75",
        "--slip-tc",
        "true",
        "--slip-tc-threshold",
        "1.1",
        "--slip-tc-derate",
        "0.4",
        "--auto-calibrate-ka",
        "true",
        "--hv-margin-v",
        "3.5",
        "--ff-load-gain",
        "0.15",
        "--ff-hit-gain",
        "0.2",
    ])
    .expect("fob-trail-config flags parse") else {
        panic!("expected FobTrailConfig command");
    };
    assert!(!matches!(
        args.clone()
            .try_into_operation()
            .map(|(_, operation)| operation)
            .expect("config operation"),
        super::TrailConfigOp::Read
    ));
    let patched = super::apply_trail_config_patch(
        float_out_boy_protocol::trail::TrailConfigV1::DEFAULT,
        &args,
    )
    .expect("valid patched config");
    assert_eq!(
        patched.encode()[6],
        float_out_boy_protocol::trail::TrailMode::TrailFeel.id()
    );
    assert!(patched.gains_enable);
    assert!(patched.unloaded_spinup_cap_enable);
    assert!(patched.airborne_iq_cap_enable);
    assert!(patched.early_hv_pushback_enable);
    assert!(patched.aided_ahrs_enable);
    assert!((patched.aided_ahrs_strength - 0.75).abs() < 1e-6);
    assert!(patched.slip_tc_enable);
    assert!((patched.slip_tc_threshold_m_s2 - 1.1).abs() < 1e-6);
    assert!((patched.slip_tc_derate_max - 0.4).abs() < 1e-6);
    assert!(patched.auto_calibrate_ka_enable);
    assert!((patched.hv_margin_v - 3.5).abs() < 1e-6);
    assert!((patched.ff_load_gain - 0.15).abs() < 1e-6);
    assert!((patched.ff_hit_gain - 0.2).abs() < 1e-6);
}

#[test]
fn fob_trail_config_preset_applies_before_overrides_and_prints_preset_name() {
    let Command::FobTrailConfig(args) = parse_args([
        "cargo-vescpkg",
        "fob-trail-config",
        "--preset",
        "trail",
        "--mass-kg",
        "98.0",
        "--load-gain-up",
        "2.1",
        "--load-gain-down",
        "0.6",
        "--load-bump-gain",
        "0.9",
        "--theta-load-max-up",
        "8.0",
        "--theta-load-max-down",
        "4.0",
        "--theta-load-reversal-boost",
        "2.2",
        "--load-speed-boost",
        "-0.2",
        "--load-steep-ramp",
        "0.45",
    ])
    .expect("fob-trail-config preset args parse") else {
        panic!("expected FobTrailConfig command");
    };
    assert!(!matches!(
        args.clone()
            .try_into_operation()
            .map(|(_, operation)| operation)
            .expect("config operation"),
        super::TrailConfigOp::Read
    ));

    let base = float_out_boy_protocol::trail::TrailConfigV1 {
        wheel_radius_m: 0.145,
        calibration_id: 77,
        ..float_out_boy_protocol::trail::TrailConfigV1::DEFAULT
    };
    let patched = super::apply_trail_config_patch(base, &args).expect("valid preset patch");
    assert!((patched.wheel_radius_m - 0.145).abs() < 1e-6);
    assert_eq!(patched.calibration_id, 77);
    assert!((patched.mass_kg - 98.0).abs() < 1e-6);
    assert!(patched.slip_tc_enable);
    assert!((patched.load_gain_up_deg_per_m_s2 - 2.1).abs() < 1e-6);
    assert!((patched.load_gain_down_deg_per_m_s2 - 0.6).abs() < 1e-6);
    assert!((patched.load_bump_gain_deg_per_m_s2 - 0.9).abs() < 1e-6);
    assert!((patched.theta_load_max_up_deg - 8.0).abs() < 1e-6);
    assert!((patched.theta_load_max_down_deg - 4.0).abs() < 1e-6);
    assert!((patched.theta_load_reversal_boost - 2.2).abs() < 1e-6);
    assert!((patched.load_speed_boost - (-0.2)).abs() < 1e-6);
    assert!((patched.load_steep_ramp - 0.45).abs() < 1e-6);
    let custom_summary = super::format_trail_config_summary(&patched);
    assert!(custom_summary.contains("preset=custom "));
    assert!(custom_summary.contains("load_bump_gain=0.9"));

    let Command::FobTrailConfig(pure_preset_args) =
        parse_args(["cargo-vescpkg", "fob-trail-config", "--preset", "snowboard"])
            .expect("pure preset parses")
    else {
        panic!("expected FobTrailConfig command");
    };
    let snowboard = super::apply_trail_config_patch(base, &pure_preset_args)
        .expect("pure preset applies cleanly");
    let snowboard_summary = super::format_trail_config_summary(&snowboard);
    assert!(snowboard_summary.contains("preset=snowboard "));

    // Verify --load-gain and --theta-load-max aliases work as documented.
    let Command::FobTrailConfig(alias_args) = parse_args([
        "cargo-vescpkg",
        "fob-trail-config",
        "--load-gain",
        "1.3",
        "--theta-load-max",
        "5.5",
    ])
    .expect("alias flags parse") else {
        panic!("expected FobTrailConfig command");
    };
    let aliased = super::apply_trail_config_patch(base, &alias_args).expect("alias patch");
    assert!((aliased.load_gain_up_deg_per_m_s2 - 1.3).abs() < 1e-6);
    assert!((aliased.theta_load_max_up_deg - 5.5).abs() < 1e-6);
}

#[test]
fn legacy_trail_mode_argument_alone_is_read_only() {
    let Command::FobTrailConfig(args) =
        parse_args(["cargo-vescpkg", "fob-trail-config", "--mode", "trail-feel"])
            .expect("legacy mode accepted")
    else {
        panic!("expected trail config");
    };
    assert_eq!(
        args.try_into_operation()
            .map(|(_, operation)| operation)
            .expect("read operation"),
        super::TrailConfigOp::Read
    );
}

#[test]
fn trail_config_operation_validates_seed_inputs_before_update() {
    let Command::FobTrailConfig(seed_args) = parse_args([
        "cargo-vescpkg",
        "fob-trail-config",
        "--seed-ka-prior",
        "--wheel-diameter-m",
        "0.2921",
        "--motor-poles",
        "30",
        "--flux-linkage-wb",
        "0.027",
    ])
    .expect("seed args parse") else {
        panic!("expected trail config command");
    };
    let (target, operation) = seed_args
        .try_into_operation()
        .expect("valid seed operation");
    assert_eq!(target, crate::cli::DeviceTarget::Auto);
    match operation {
        super::TrailConfigOp::SeedKaPrior { patch, seed } => {
            assert_eq!(patch.wheel_radius_m, None);
            assert_eq!(
                seed.wheel_radius.expect("seed wheel radius").as_meters(),
                0.14605
            );
            assert_eq!(seed.torque_constant.as_nm_per_a(), 0.6075);
        }
        _ => panic!("expected SeedKaPrior operation"),
    }

    let Command::FobTrailConfig(missing_fields) =
        parse_args(["cargo-vescpkg", "fob-trail-config", "--seed-ka-prior"])
            .expect("clap leaves cross-field validation to operation parsing")
    else {
        panic!("expected trail config command");
    };
    assert_eq!(
        missing_fields
            .try_into_operation()
            .expect_err("missing seed inputs"),
        "--seed-ka-prior requires --motor-poles"
    );

    let Command::FobTrailConfig(orphaned_seed_input) =
        parse_args(["cargo-vescpkg", "fob-trail-config", "--motor-poles", "30"])
            .expect("clap accepts values pending domain validation")
    else {
        panic!("expected trail config command");
    };
    assert!(orphaned_seed_input.try_into_operation().is_err());
}

#[test]
fn trail_config_seed_validates_geometry_and_motor_inputs_at_the_boundary() {
    let invalid = [
        super::SeedKaPrior::try_new(None, 1, 1.0, 0.027),
        super::SeedKaPrior::try_new(None, 30, 0.0, 0.027),
        super::SeedKaPrior::try_new(None, 30, f32::INFINITY, 0.027),
        super::SeedKaPrior::try_new(None, 30, 1.0, 0.001),
        super::SeedKaPrior::try_new(None, 30, 1.0, f32::NAN),
        super::SeedKaPrior::try_new(Some(0.05), 30, 1.0, 0.027),
    ];
    for result in invalid {
        assert_eq!(
            result.expect_err("invalid seed physics must fail during parsing"),
            "invalid physics inputs for --seed-ka-prior"
        );
    }
}
