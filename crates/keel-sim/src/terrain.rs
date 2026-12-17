//! Prescribed track terrain geometry and validated grade/feature profiles.

use core::fmt;

use vescpkg_rs_units::mechanics::{Angle, Curvature, Distance};

#[cfg(test)]
mod tests;

/// Validation error returned when constructing terrain geometry.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TerrainError {
    /// Grade angle must be finite and strictly within `(-pi/2, pi/2)`.
    InvalidGradeAngle,
    /// Grade entry distance must be finite and non-zero.
    InvalidEntryDistance,
    /// Grade exit start distance must be finite and non-zero.
    InvalidExitStart,
    /// Grade exit transition length must be finite and strictly positive.
    InvalidExitLength,
    /// Grade exit must lie on the same side of the origin and not before the entry end.
    ExitBeforeOrOppositeEntry,
    /// Surface feature center must be finite.
    InvalidFeatureCenter,
    /// Surface feature length must be finite and strictly positive.
    InvalidFeatureLength,
    /// Surface feature height must be finite.
    InvalidFeatureHeight,
    /// Combined nominal grade and feature slope prevents arc-length parameterization.
    PathTooSteep,
}

impl fmt::Display for TerrainError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let message = match self {
            Self::InvalidGradeAngle => {
                "grade angle must be finite and strictly between -pi/2 and pi/2"
            }
            Self::InvalidEntryDistance => "grade entry distance must be finite and non-zero",
            Self::InvalidExitStart => "grade exit start distance must be finite and non-zero",
            Self::InvalidExitLength => {
                "grade exit length must be finite and strictly greater than zero"
            }
            Self::ExitBeforeOrOppositeEntry => {
                "grade exit must have the same sign and magnitude >= grade entry"
            }
            Self::InvalidFeatureCenter => "surface feature center must be finite",
            Self::InvalidFeatureLength => {
                "surface feature length must be finite and strictly greater than zero"
            }
            Self::InvalidFeatureHeight => "surface feature height must be finite",
            Self::PathTooSteep => {
                "combined nominal grade and surface feature slope must remain strictly below 1.0"
            }
        };
        f.write_str(message)
    }
}

impl core::error::Error for TerrainError {}

/// Validated track grade angle strictly within `(-pi/2, pi/2)`.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct GradeAngle(Angle);

impl GradeAngle {
    /// Level grade angle (`0.0` rad).
    pub const FLAT: Self = Self(Angle::ZERO);

    /// Validate and wrap a track grade angle.
    ///
    /// # Errors
    ///
    /// Returns [`TerrainError::InvalidGradeAngle`] if `angle` is not finite or
    /// its magnitude is at least `pi / 2`.
    pub fn try_new(angle: Angle) -> Result<Self, TerrainError> {
        if angle.is_finite() && angle.abs().as_radians() < core::f64::consts::FRAC_PI_2 {
            Ok(Self(angle))
        } else {
            Err(TerrainError::InvalidGradeAngle)
        }
    }

    /// Return the underlying [`Angle`].
    #[must_use]
    pub const fn angle(self) -> Angle {
        self.0
    }

    /// Return the sine of the grade angle (`dz/dx`).
    #[must_use]
    pub fn sin(self) -> f64 {
        self.0.as_radians().sin()
    }

    /// Return the cosine of the grade angle.
    #[must_use]
    pub fn cos(self) -> f64 {
        self.0.as_radians().cos()
    }

    /// Simultaneously compute the sine and cosine of the grade angle.
    #[must_use]
    pub fn sin_cos(self) -> (f64, f64) {
        self.0.as_radians().sin_cos()
    }

    /// Return the negated grade angle.
    #[must_use]
    pub const fn negated(self) -> Self {
        Self(Angle::from_radians(-self.0.as_radians()))
    }
}

/// Signed distance from the flat origin where an entry ramp reaches the full grade.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GradeEntry(Distance);

impl GradeEntry {
    /// Validate a grade entry end distance.
    ///
    /// # Errors
    ///
    /// Returns [`TerrainError::InvalidEntryDistance`] if `end` is non-finite or zero.
    pub fn try_new(end: Distance) -> Result<Self, TerrainError> {
        if end.is_finite() && !end.is_zero() {
            Ok(Self(end))
        } else {
            Err(TerrainError::InvalidEntryDistance)
        }
    }

    /// Return the signed entry end distance.
    #[must_use]
    pub const fn end(self) -> Distance {
        self.0
    }
}

/// Smooth crest transition returning from the nominal grade back to flat.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GradeExit {
    start: Distance,
    length: Distance,
}

impl GradeExit {
    /// Validate a grade exit crest starting at `start` over `length`.
    ///
    /// # Errors
    ///
    /// Returns [`TerrainError::InvalidExitStart`] if `start` is non-finite or zero,
    /// or [`TerrainError::InvalidExitLength`] if `length` is non-finite or not positive.
    pub fn try_new(start: Distance, length: Distance) -> Result<Self, TerrainError> {
        if !start.is_finite() || start.is_zero() {
            return Err(TerrainError::InvalidExitStart);
        }
        if !length.is_finite() || !length.is_positive() {
            return Err(TerrainError::InvalidExitLength);
        }
        Ok(Self { start, length })
    }

    /// Return the signed start distance of the exit crest.
    #[must_use]
    pub const fn start(self) -> Distance {
        self.start
    }

    /// Return the positive arc length of the exit crest.
    #[must_use]
    pub const fn length(self) -> Distance {
        self.length
    }
}

/// Validated grade entry ramp with an optional downstream exit crest.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GradeTransition {
    entry: GradeEntry,
    exit: Option<GradeExit>,
}

impl GradeTransition {
    /// Construct a transition with an entry ramp and no exit crest.
    #[must_use]
    pub const fn entry_only(entry: GradeEntry) -> Self {
        Self { entry, exit: None }
    }

    /// Construct a transition with both an entry ramp and a non-overlapping exit crest.
    ///
    /// # Errors
    ///
    /// Returns [`TerrainError::ExitBeforeOrOppositeEntry`] if `exit.start()` has
    /// the opposite sign from `entry.end()` or a smaller absolute distance.
    pub fn entry_and_exit(entry: GradeEntry, exit: GradeExit) -> Result<Self, TerrainError> {
        let same_side = entry.end().is_negative() == exit.start().is_negative();
        let non_overlapping = exit.start().abs().as_meters() >= entry.end().abs().as_meters();
        if same_side && non_overlapping {
            Ok(Self {
                entry,
                exit: Some(exit),
            })
        } else {
            Err(TerrainError::ExitBeforeOrOppositeEntry)
        }
    }

    /// Return the entry ramp specification.
    #[must_use]
    pub const fn entry(self) -> GradeEntry {
        self.entry
    }

    /// Return the optional exit crest specification.
    #[must_use]
    pub const fn exit(self) -> Option<GradeExit> {
        self.exit
    }
}

/// Underlying grade profile before any superimposed surface feature.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub enum GradeProfile {
    /// Level ground everywhere.
    #[default]
    Flat,
    /// Constant grade everywhere.
    Constant(GradeAngle),
    /// Flat at the origin, ramping smoothly to `grade`, optionally cresting back to flat.
    Ramped {
        /// Target nominal grade angle.
        grade: GradeAngle,
        /// Entry ramp and optional exit crest geometry.
        transition: GradeTransition,
    },
    /// Constant `grade` up to the exit start, then cresting smoothly back to flat.
    Crested {
        /// Nominal grade angle before the crest.
        grade: GradeAngle,
        /// Crest exit geometry.
        exit: GradeExit,
    },
}

impl GradeProfile {
    /// Construct a flat grade profile.
    #[must_use]
    pub const fn flat() -> Self {
        Self::Flat
    }

    /// Construct a constant grade profile.
    #[must_use]
    pub const fn constant(grade: GradeAngle) -> Self {
        Self::Constant(grade)
    }

    /// Construct a ramped grade profile without an exit crest.
    #[must_use]
    pub const fn ramped(grade: GradeAngle, entry: GradeEntry) -> Self {
        Self::Ramped {
            grade,
            transition: GradeTransition::entry_only(entry),
        }
    }

    /// Construct a ramped grade profile with a validated exit crest.
    ///
    /// # Errors
    ///
    /// Returns [`TerrainError::ExitBeforeOrOppositeEntry`] if `exit` starts before
    /// `entry` completes or on the opposite side of the origin.
    pub fn ramped_with_exit(
        grade: GradeAngle,
        entry: GradeEntry,
        exit: GradeExit,
    ) -> Result<Self, TerrainError> {
        Ok(Self::Ramped {
            grade,
            transition: GradeTransition::entry_and_exit(entry, exit)?,
        })
    }

    /// Construct a crested grade profile starting at constant `grade`.
    #[must_use]
    pub const fn crested(grade: GradeAngle, exit: GradeExit) -> Self {
        Self::Crested { grade, exit }
    }

    /// Return the nominal grade angle of this profile.
    #[must_use]
    pub const fn nominal_grade(self) -> GradeAngle {
        match self {
            Self::Flat => GradeAngle::FLAT,
            Self::Constant(grade) | Self::Ramped { grade, .. } | Self::Crested { grade, .. } => {
                grade
            }
        }
    }

    /// Return a copy of this profile with its nominal grade negated.
    #[must_use]
    pub const fn negated_grade(self) -> Self {
        match self {
            Self::Flat => Self::Flat,
            Self::Constant(grade) => Self::Constant(grade.negated()),
            Self::Ramped { grade, transition } => Self::Ramped {
                grade: grade.negated(),
                transition,
            },
            Self::Crested { grade, exit } => Self::Crested {
                grade: grade.negated(),
                exit,
            },
        }
    }

    /// Sample elevation, slope angle, and curvature at signed arc-length `position`.
    ///
    /// Non-finite positions return a flat zero sample.
    #[must_use]
    pub fn sample(self, position: Distance) -> TrackSample {
        if !position.is_finite() {
            return TrackSample::FLAT;
        }
        match self {
            Self::Flat => TrackSample::FLAT,
            Self::Constant(grade) => sample_constant_grade(grade, position),
            Self::Ramped { grade, transition } => transition
                .exit()
                .and_then(|exit| sample_exit_crest(grade, Some(transition.entry()), exit, position))
                .unwrap_or_else(|| sample_entry_ramp(grade, transition.entry(), position)),
            Self::Crested { grade, exit } => sample_exit_crest(grade, None, exit, position)
                .unwrap_or_else(|| sample_constant_grade(grade, position)),
        }
    }
}

/// A smooth `cos^4` rise (positive height) or dip (negative height) in the axle path.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SurfaceFeature {
    center: Distance,
    length: Distance,
    height: Distance,
}

impl SurfaceFeature {
    /// Validate and construct a smooth surface feature.
    ///
    /// # Errors
    ///
    /// Returns [`TerrainError::InvalidFeatureCenter`] if `center` is not finite,
    /// [`TerrainError::InvalidFeatureLength`] if `length` is not finite or not positive,
    /// or [`TerrainError::InvalidFeatureHeight`] if `height` is not finite.
    pub fn try_new(
        center: Distance,
        length: Distance,
        height: Distance,
    ) -> Result<Self, TerrainError> {
        if !center.is_finite() {
            return Err(TerrainError::InvalidFeatureCenter);
        }
        if !length.is_finite() || !length.is_positive() {
            return Err(TerrainError::InvalidFeatureLength);
        }
        if !height.is_finite() {
            return Err(TerrainError::InvalidFeatureHeight);
        }
        Ok(Self {
            center,
            length,
            height,
        })
    }

    /// Return the feature center along signed arc length.
    #[must_use]
    pub const fn center(self) -> Distance {
        self.center
    }

    /// Return the total arc length from feature entry to exit.
    #[must_use]
    pub const fn length(self) -> Distance {
        self.length
    }

    /// Return the peak vertical displacement relative to the underlying grade.
    #[must_use]
    pub const fn height(self) -> Distance {
        self.height
    }

    /// Return the maximum absolute derivative `|d(height * cos^4(pi * u)) / dx|`.
    #[must_use]
    pub fn max_slope(self) -> f64 {
        0.75 * 3_f64.sqrt() * core::f64::consts::PI * self.height.abs().as_meters()
            / self.length.as_meters()
    }
}

/// Instantaneous track geometry sampled at an arc-length position.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TrackSample {
    elevation: Distance,
    angle: Angle,
    curvature: Curvature,
}

impl TrackSample {
    /// Flat level sample at zero elevation and curvature.
    pub const FLAT: Self = Self {
        elevation: Distance::ZERO,
        angle: Angle::ZERO,
        curvature: Curvature::ZERO,
    };

    /// Return the track elevation at the sampled position.
    #[must_use]
    pub const fn elevation(self) -> Distance {
        self.elevation
    }

    /// Return the slope angle from horizontal (`dz/dx = sin(angle)`).
    #[must_use]
    pub const fn angle(self) -> Angle {
        self.angle
    }

    /// Return the path curvature (`d(angle)/dx`).
    #[must_use]
    pub const fn curvature(self) -> Curvature {
        self.curvature
    }
}

/// Complete validated terrain combining a [`GradeProfile`] and an optional [`SurfaceFeature`].
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct TerrainProfile {
    grade: GradeProfile,
    feature: Option<SurfaceFeature>,
}

impl TerrainProfile {
    /// Construct a completely flat terrain with no surface feature.
    #[must_use]
    pub const fn flat() -> Self {
        Self {
            grade: GradeProfile::Flat,
            feature: None,
        }
    }

    /// Construct terrain from a [`GradeProfile`] with no surface feature.
    #[must_use]
    pub const fn from_grade(grade: GradeProfile) -> Self {
        Self {
            grade,
            feature: None,
        }
    }

    /// Construct terrain from a [`GradeProfile`] and optional [`SurfaceFeature`].
    ///
    /// # Errors
    ///
    /// Returns [`TerrainError::PathTooSteep`] if the sum of the nominal grade's
    /// sine magnitude and the feature's maximum slope is at least `1.0`.
    pub fn try_new(
        grade: GradeProfile,
        feature: Option<SurfaceFeature>,
    ) -> Result<Self, TerrainError> {
        if feature.is_some_and(|feat| grade.nominal_grade().sin().abs() + feat.max_slope() >= 1.0) {
            return Err(TerrainError::PathTooSteep);
        }
        Ok(Self { grade, feature })
    }

    /// Return the underlying [`GradeProfile`].
    #[must_use]
    pub const fn grade(self) -> GradeProfile {
        self.grade
    }

    /// Return the optional [`SurfaceFeature`].
    #[must_use]
    pub const fn feature(self) -> Option<SurfaceFeature> {
        self.feature
    }

    /// Attach or replace the [`SurfaceFeature`], validating combined steepness.
    ///
    /// # Errors
    ///
    /// Returns [`TerrainError::PathTooSteep`] if the combined slope reaches or exceeds `1.0`.
    pub fn with_feature(self, feature: SurfaceFeature) -> Result<Self, TerrainError> {
        Self::try_new(self.grade, Some(feature))
    }

    /// Return a copy of this terrain with its nominal grade negated.
    #[must_use]
    pub const fn mirrored_grade(self) -> Self {
        Self {
            grade: self.grade.negated_grade(),
            feature: self.feature,
        }
    }

    /// Sample elevation, slope angle, and curvature at signed arc-length `position`.
    ///
    /// Non-finite positions return [`TrackSample::FLAT`].
    #[must_use]
    pub fn sample(self, position: Distance) -> TrackSample {
        if !position.is_finite() {
            return TrackSample::FLAT;
        }
        let base = self.grade.sample(position);
        match self.feature {
            Some(feature) => superimpose_feature(base, feature, position),
            None => base,
        }
    }
}

fn sample_constant_grade(grade: GradeAngle, position: Distance) -> TrackSample {
    let incline = grade.sin();
    TrackSample {
        elevation: Distance::from_meters(position.as_meters() * incline),
        angle: grade.angle(),
        curvature: Curvature::ZERO,
    }
}

fn sample_entry_ramp(grade: GradeAngle, entry: GradeEntry, position: Distance) -> TrackSample {
    let pos = position.as_meters();
    let end = entry.end().as_meters();
    let incline = grade.sin();
    // Integrate a smoothstep in dz/dx along signed arc length.
    let progress = (pos / end).clamp(0.0, 1.0);
    let weight = progress * progress * (3.0 - 2.0 * progress);
    let angle = Angle::from_radians((incline * weight).asin());
    let elevation = incline
        * (end * progress.powi(3) * (1.0 - 0.5 * progress) + (pos - end * progress) * weight);
    let curvature = incline * 6.0 * progress * (1.0 - progress) / (end * angle.as_radians().cos());
    TrackSample {
        elevation: Distance::from_meters(elevation),
        angle,
        curvature: Curvature::from_per_meter(curvature),
    }
}

fn sample_exit_crest(
    grade: GradeAngle,
    entry: Option<GradeEntry>,
    exit: GradeExit,
    position: Distance,
) -> Option<TrackSample> {
    let pos = position.as_meters();
    let start = exit.start().as_meters();
    let length = exit.length().as_meters();
    let dir = start.signum();
    let distance_past_start = dir * (pos - start);
    if distance_past_start > 0.0 {
        let incline = grade.sin();
        let progress = (distance_past_start / length).clamp(0.0, 1.0);
        let weight = 1.0 - progress * progress * (3.0 - 2.0 * progress);
        let angle = Angle::from_radians((incline * weight).asin());
        let dw_dx = dir * (-6.0 * progress * (1.0 - progress) / length);
        let base_elev = entry.map_or(start * incline, |entry_val| {
            incline * (start - 0.5 * entry_val.end().as_meters())
        });
        let delta_elev =
            dir * incline * length * (progress - progress.powi(3) * (1.0 - 0.5 * progress));
        Some(TrackSample {
            elevation: Distance::from_meters(base_elev + delta_elev),
            angle,
            curvature: Curvature::from_per_meter(incline * dw_dx / angle.as_radians().cos()),
        })
    } else {
        None
    }
}

fn superimpose_feature(
    base: TrackSample,
    feature: SurfaceFeature,
    position: Distance,
) -> TrackSample {
    let normalized =
        (position.as_meters() - feature.center().as_meters()) / feature.length().as_meters();
    if !normalized.is_finite() || normalized.abs() >= 0.5 {
        return base;
    }
    // cos^4 has continuous height, slope and curvature at both ends.
    // With arc length x, dz/dx = sin(angle), d(angle)/dx = curvature.
    let (sin_phase, cos_phase) = (core::f64::consts::PI * normalized).sin_cos();
    let wave_number = core::f64::consts::PI / feature.length().as_meters();
    let height = feature.height().as_meters();
    let base_angle = base.angle().as_radians();
    let (base_sin, base_cos) = base_angle.sin_cos();
    let angle = Angle::from_radians(
        (base_sin - 4.0 * height * wave_number * cos_phase.powi(3) * sin_phase).asin(),
    );
    let second = 4.0
        * height
        * wave_number.powi(2)
        * cos_phase.powi(2)
        * (3.0 * sin_phase.powi(2) - cos_phase.powi(2));
    let curvature =
        (base.curvature().as_per_meter() * base_cos + second) / angle.as_radians().cos();
    TrackSample {
        elevation: Distance::from_meters(base.elevation().as_meters() + height * cos_phase.powi(4)),
        angle,
        curvature: Curvature::from_per_meter(curvature),
    }
}
