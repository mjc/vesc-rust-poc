use vescpkg_rs_units::mechanics::{Angle, Distance};

use super::{
    GradeAngle, GradeEntry, GradeExit, GradeProfile, GradeTransition, SurfaceFeature, TerrainError,
    TerrainProfile, TrackSample,
};

fn assert_finite_difference_derivatives(profile: TerrainProfile, pos: f64) {
    let dx = 1e-5;
    let before = profile.sample(Distance::from_meters(pos - dx));
    let after = profile.sample(Distance::from_meters(pos + dx));
    let here = profile.sample(Distance::from_meters(pos));
    let dz_dx = (after.elevation().as_meters() - before.elevation().as_meters()) / (2.0 * dx);
    let dtheta_dx = (after.angle().as_radians() - before.angle().as_radians()) / (2.0 * dx);
    assert!(
        (dz_dx - here.angle().as_radians().sin()).abs() < 1e-8,
        "dz/dx mismatch at {pos}: {dz_dx} vs {}",
        here.angle().as_radians().sin(),
    );
    assert!(
        (dtheta_dx - here.curvature().as_per_meter()).abs() < 1e-7,
        "curvature mismatch at {pos}: {dtheta_dx} vs {}",
        here.curvature().as_per_meter(),
    );
}

fn assert_sample_close(lhs: TrackSample, rhs: TrackSample, tol: f64) {
    assert!((lhs.elevation().as_meters() - rhs.elevation().as_meters()).abs() < tol);
    assert!((lhs.angle().as_radians() - rhs.angle().as_radians()).abs() < tol);
    assert!((lhs.curvature().as_per_meter() - rhs.curvature().as_per_meter()).abs() < tol);
}

#[test]
fn grade_angle_rejects_invalid_and_preserves_valid() {
    for bad in [
        core::f64::consts::FRAC_PI_2,
        -core::f64::consts::FRAC_PI_2,
        core::f64::consts::PI,
        f64::NAN,
        f64::INFINITY,
        f64::NEG_INFINITY,
    ] {
        assert_eq!(
            GradeAngle::try_new(Angle::from_radians(bad)),
            Err(TerrainError::InvalidGradeAngle),
        );
    }

    assert!((GradeAngle::FLAT.angle().as_radians()).abs() < 1e-15);
    let grade = GradeAngle::try_new(Angle::from_radians(0.05)).expect("valid grade");
    assert!((grade.angle().as_radians() - 0.05).abs() < 1e-15);
    assert!((grade.sin() - 0.05_f64.sin()).abs() < 1e-15);
    assert!((grade.cos() - 0.05_f64.cos()).abs() < 1e-15);
    let (sin_val, cos_val) = grade.sin_cos();
    assert!((sin_val - 0.05_f64.sin()).abs() < 1e-15);
    assert!((cos_val - 0.05_f64.cos()).abs() < 1e-15);
    assert!((grade.negated().angle().as_radians() + 0.05).abs() < 1e-15);
}

#[test]
fn grade_entry_and_exit_reject_invalid_inputs() {
    for bad_end in [0.0, -0.0, f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        assert_eq!(
            GradeEntry::try_new(Distance::from_meters(bad_end)),
            Err(TerrainError::InvalidEntryDistance),
        );
    }

    for bad_start in [0.0, -0.0, f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        assert_eq!(
            GradeExit::try_new(Distance::from_meters(bad_start), Distance::from_meters(5.0)),
            Err(TerrainError::InvalidExitStart),
        );
    }

    for bad_len in [0.0, -1.0, f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        assert_eq!(
            GradeExit::try_new(Distance::from_meters(10.0), Distance::from_meters(bad_len)),
            Err(TerrainError::InvalidExitLength),
        );
    }

    let pos_entry = GradeEntry::try_new(Distance::from_meters(7.0)).expect("valid entry");
    let neg_entry = GradeEntry::try_new(Distance::from_meters(-7.0)).expect("valid entry");

    for (entry, start) in [
        (pos_entry, -10.0),
        (pos_entry, 5.0),
        (neg_entry, 10.0),
        (neg_entry, -5.0),
    ] {
        let exit = GradeExit::try_new(Distance::from_meters(start), Distance::from_meters(5.0))
            .expect("valid exit");
        assert_eq!(
            GradeTransition::entry_and_exit(entry, exit),
            Err(TerrainError::ExitBeforeOrOppositeEntry),
        );
        assert_eq!(
            GradeProfile::ramped_with_exit(GradeAngle::FLAT, entry, exit),
            Err(TerrainError::ExitBeforeOrOppositeEntry),
        );
    }

    let boundary_exit = GradeExit::try_new(Distance::from_meters(7.0), Distance::from_meters(5.0))
        .expect("valid exit");
    let transition =
        GradeTransition::entry_and_exit(pos_entry, boundary_exit).expect("boundary allowed");
    assert_eq!(transition.entry(), pos_entry);
    assert_eq!(transition.exit(), Some(boundary_exit));
}

#[test]
fn surface_feature_and_terrain_reject_invalid_inputs() {
    for bad_center in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        assert_eq!(
            SurfaceFeature::try_new(
                Distance::from_meters(bad_center),
                Distance::from_meters(4.0),
                Distance::from_meters(0.02),
            ),
            Err(TerrainError::InvalidFeatureCenter),
        );
    }

    for bad_length in [0.0, -1.0, f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        assert_eq!(
            SurfaceFeature::try_new(
                Distance::from_meters(2.0),
                Distance::from_meters(bad_length),
                Distance::from_meters(0.02),
            ),
            Err(TerrainError::InvalidFeatureLength),
        );
    }

    for bad_height in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        assert_eq!(
            SurfaceFeature::try_new(
                Distance::from_meters(2.0),
                Distance::from_meters(4.0),
                Distance::from_meters(bad_height),
            ),
            Err(TerrainError::InvalidFeatureHeight),
        );
    }

    let steep_feature = SurfaceFeature::try_new(
        Distance::ZERO,
        Distance::from_meters(4.0),
        Distance::from_meters(1.1),
    )
    .expect("individually valid feature");
    assert_eq!(
        TerrainProfile::try_new(GradeProfile::flat(), Some(steep_feature)),
        Err(TerrainError::PathTooSteep),
    );
    assert_eq!(
        TerrainProfile::flat().with_feature(steep_feature),
        Err(TerrainError::PathTooSteep),
    );

    let moderate_grade = GradeAngle::try_new(Angle::from_radians(0.6)).expect("valid grade");
    let moderate_feature = SurfaceFeature::try_new(
        Distance::ZERO,
        Distance::from_meters(4.0),
        Distance::from_meters(0.45),
    )
    .expect("valid feature");
    assert_eq!(
        TerrainProfile::try_new(
            GradeProfile::constant(moderate_grade),
            Some(moderate_feature),
        ),
        Err(TerrainError::PathTooSteep),
    );
}

#[test]
fn entry_ramp_starts_flat_reaches_full_grade_and_matches_derivatives() {
    for end_val in [-7.0, 7.0] {
        for grade_rad in [-0.05, 0.05] {
            let grade = GradeAngle::try_new(Angle::from_radians(grade_rad)).expect("valid grade");
            let entry = GradeEntry::try_new(Distance::from_meters(end_val)).expect("valid entry");
            let terrain = TerrainProfile::from_grade(GradeProfile::ramped(grade, entry));

            for (progress, expected) in
                [(-1.0, 0.0), (0.0, 0.0), (1.0, grade_rad), (2.0, grade_rad)]
            {
                let sample = terrain.sample(Distance::from_meters(end_val * progress));
                assert!((sample.angle().as_radians() - expected).abs() < 1e-12);
                assert!(sample.curvature().as_per_meter().abs() < 1e-12);
            }

            let eps = 1e-9;
            for boundary in [0.0, end_val] {
                let left = terrain.sample(Distance::from_meters(boundary - eps));
                let right = terrain.sample(Distance::from_meters(boundary + eps));
                assert_sample_close(left, right, 1e-8);
            }

            for tick in 0..=100 {
                let pos = end_val * f64::from(tick) * 0.01;
                assert_finite_difference_derivatives(terrain, pos);
            }
        }
    }
}

#[test]
fn exit_crest_returns_smoothly_to_flat_and_matches_derivatives() {
    for dir in [-1.0, 1.0] {
        let end_val = dir * 7.0;
        let start_val = dir * 20.0;
        let length_val = 7.0;
        let grade_rad = dir * 0.05_f64.atan();
        let grade = GradeAngle::try_new(Angle::from_radians(grade_rad)).expect("valid grade");
        let entry = GradeEntry::try_new(Distance::from_meters(end_val)).expect("valid entry");
        let exit = GradeExit::try_new(
            Distance::from_meters(start_val),
            Distance::from_meters(length_val),
        )
        .expect("valid exit");

        let ramped = TerrainProfile::from_grade(
            GradeProfile::ramped_with_exit(grade, entry, exit).expect("valid transition"),
        );
        for (pos, expected) in [
            (0.0, 0.0),
            (end_val, grade_rad),
            (start_val, grade_rad),
            (start_val + dir * length_val, 0.0),
            (start_val + dir * 2.0 * length_val, 0.0),
        ] {
            let sample = ramped.sample(Distance::from_meters(pos));
            assert!((sample.angle().as_radians() - expected).abs() < 1e-12);
            assert!(sample.curvature().as_per_meter().abs() < 1e-12);
        }

        let eps = 1e-9;
        for boundary in [start_val, start_val + dir * length_val] {
            let left = ramped.sample(Distance::from_meters(boundary - eps));
            let right = ramped.sample(Distance::from_meters(boundary + eps));
            assert_sample_close(left, right, 1e-8);
        }

        for tick in 0..=100 {
            let pos = start_val + dir * length_val * f64::from(tick) * 0.01;
            assert_finite_difference_derivatives(ramped, pos);
        }

        let crested = TerrainProfile::from_grade(GradeProfile::crested(grade, exit));
        for (pos, expected) in [
            (0.0, grade_rad),
            (start_val, grade_rad),
            (start_val + dir * length_val, 0.0),
        ] {
            let sample = crested.sample(Distance::from_meters(pos));
            assert!((sample.angle().as_radians() - expected).abs() < 1e-12);
            assert!(sample.curvature().as_per_meter().abs() < 1e-12);
        }

        for boundary in [start_val, start_val + dir * length_val] {
            let left = crested.sample(Distance::from_meters(boundary - eps));
            let right = crested.sample(Distance::from_meters(boundary + eps));
            assert_sample_close(left, right, 1e-8);
        }

        for tick in 0..=100 {
            let pos = start_val + dir * length_val * f64::from(tick) * 0.01;
            assert_finite_difference_derivatives(crested, pos);
        }
    }
}

#[test]
fn surface_feature_is_c2_continuous_and_matches_derivatives() {
    let center = 1.5;
    let length = 4.0;
    for grade_rad in [-0.04, 0.0, 0.04] {
        let grade = GradeAngle::try_new(Angle::from_radians(grade_rad)).expect("valid grade");
        let base_profile = GradeProfile::constant(grade);
        for height in [-0.03, 0.03] {
            let feature = SurfaceFeature::try_new(
                Distance::from_meters(center),
                Distance::from_meters(length),
                Distance::from_meters(height),
            )
            .expect("valid feature");
            let terrain = TerrainProfile::try_new(base_profile, Some(feature))
                .expect("combined path is valid");

            let base_at_center = base_profile.sample(Distance::from_meters(center));
            let at_center = terrain.sample(Distance::from_meters(center));
            let expected_curv =
                -4.0 * height * (core::f64::consts::PI / length).powi(2) / grade_rad.cos();
            assert!(
                (at_center.elevation().as_meters()
                    - (base_at_center.elevation().as_meters() + height))
                    .abs()
                    < 1e-12
            );
            assert!((at_center.angle().as_radians() - grade_rad).abs() < 1e-12);
            assert!((at_center.curvature().as_per_meter() - expected_curv).abs() < 1e-12);

            let eps = 1e-9;
            for boundary in [center - 0.5 * length, center + 0.5 * length] {
                let left = terrain.sample(Distance::from_meters(boundary - eps));
                let right = terrain.sample(Distance::from_meters(boundary + eps));
                assert_sample_close(left, right, 1e-8);
            }

            for tick in -55..=55 {
                let pos = center + length * f64::from(tick) * 0.01;
                assert_finite_difference_derivatives(terrain, pos);
            }
        }
    }
}

#[test]
fn mirrored_grade_negates_grade_and_preserves_feature() {
    let grade = GradeAngle::try_new(Angle::from_radians(0.06)).expect("valid grade");
    let entry = GradeEntry::try_new(Distance::from_meters(5.0)).expect("valid entry");
    let feature = SurfaceFeature::try_new(
        Distance::from_meters(2.0),
        Distance::from_meters(4.0),
        Distance::from_meters(0.03),
    )
    .expect("valid feature");
    let terrain = TerrainProfile::from_grade(GradeProfile::ramped(grade, entry))
        .with_feature(feature)
        .expect("valid terrain");
    let mirrored = terrain.mirrored_grade();
    assert!((mirrored.grade().nominal_grade().angle().as_radians() + 0.06).abs() < 1e-15);
    assert_eq!(mirrored.feature(), Some(feature));
}

#[test]
fn non_finite_sample_positions_return_flat_track_sample() {
    let grade = GradeAngle::try_new(Angle::from_radians(0.05)).expect("valid grade");
    let entry = GradeEntry::try_new(Distance::from_meters(5.0)).expect("valid entry");
    let feature = SurfaceFeature::try_new(
        Distance::from_meters(2.0),
        Distance::from_meters(4.0),
        Distance::from_meters(0.03),
    )
    .expect("valid feature");
    let profile = GradeProfile::ramped(grade, entry);
    let terrain = TerrainProfile::try_new(profile, Some(feature)).expect("valid terrain");
    for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        let pos = Distance::from_meters(bad);
        assert_eq!(profile.sample(pos), TrackSample::FLAT);
        assert_eq!(terrain.sample(pos), TrackSample::FLAT);
    }
}
