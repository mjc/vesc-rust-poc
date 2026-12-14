//! Board and rider physical parameters and equilibrium mode configuration.

use vescpkg_rs_units::{Current, Distance, Speed};

/// Assumed loaded radius in metres for the Pint fixture.
pub const RADIUS: f32 = 0.1325;
pub(crate) const KT: f32 = 0.62775;
pub(super) const GRAVITY_MPS2: f32 = 9.81;

/// Unvalidated physical and posture configuration parsed at an external boundary.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RawBoardParams {
    /// Loaded wheel radius in metres.
    pub radius_m: f32,
    /// Motor torque constant in Nm/A.
    pub kt_nm_per_a: f32,
    /// Board and rider mass in kilograms.
    pub mass_kg: f32,
    /// Wheel rotational inertia in kg m².
    pub wheel_inertia_kg_m2: f32,
    /// Motor pole pairs.
    pub pole_pairs: u16,
    /// Nose-up posture offset in degrees per unit grade.
    pub posture_gain_deg_per_grade: f32,
    /// Equilibrium controller strategy.
    pub mode: EquilibriumMode,
}

impl Default for RawBoardParams {
    fn default() -> Self {
        BoardParams::pint().to_raw()
    }
}

/// Reason a [`RawBoardParams`] value could not be parsed into [`BoardParams`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BoardParamsError {
    /// Wheel radius is non-finite or outside `0.05..=0.50` m.
    RadiusOutOfRange,
    /// Torque constant is non-finite or outside `0.05..=5.0` Nm/A.
    TorqueConstantOutOfRange,
    /// Combined mass is non-finite or outside `25.0..=250.0` kg.
    MassOutOfRange,
    /// Wheel rotational inertia is non-finite or outside `0.005..=0.50` kg m².
    WheelInertiaOutOfRange,
    /// Pole pairs is outside `1..=128`.
    PolePairsOutOfRange,
    /// Posture gain is non-finite or outside `-30.0..=30.0` deg/grade.
    PostureGainOutOfRange,
}

/// Proven-valid posture response in degrees per unit grade.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PostureGain(f32);

impl PostureGain {
    /// Parse posture gain in the supported `0..=30` degree range.
    ///
    /// # Errors
    ///
    /// Returns [`BoardParamsError::PostureGainOutOfRange`] for non-finite or out-of-range values.
    pub fn parse(deg_per_grade: f32) -> Result<Self, BoardParamsError> {
        if !(deg_per_grade.is_finite() && (0.0..=30.0).contains(&deg_per_grade)) {
            return Err(BoardParamsError::PostureGainOutOfRange);
        }
        Ok(Self(deg_per_grade))
    }

    /// Degrees of deck offset per unit grade.
    #[must_use]
    pub const fn deg_per_grade(self) -> f32 {
        self.0
    }
}

/// Proven-valid physical and posture configuration for a board and rider.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BoardParams {
    radius_m: f32,
    kt_nm_per_a: f32,
    mass_kg: f32,
    wheel_inertia_kg_m2: f32,
    pole_pairs: u16,
    posture_gain_deg_per_grade: f32,
    mode: EquilibriumMode,
}

impl Default for BoardParams {
    fn default() -> Self {
        Self::pint()
    }
}

impl TryFrom<RawBoardParams> for BoardParams {
    type Error = BoardParamsError;

    fn try_from(raw: RawBoardParams) -> Result<Self, Self::Error> {
        Self::parse(raw)
    }
}

impl BoardParams {
    /// Pint board and rider fixture parameters.
    #[must_use]
    pub const fn pint() -> Self {
        Self {
            radius_m: RADIUS,
            kt_nm_per_a: KT,
            mass_kg: 177. * 0.453_592_37,
            wheel_inertia_kg_m2: 0.06,
            pole_pairs: 15,
            posture_gain_deg_per_grade: 0.,
            mode: EquilibriumMode::Physical,
        }
    }

    /// Parse raw physical parameters, rejecting non-finite or out-of-range fields.
    ///
    /// # Errors
    ///
    /// Returns the first [`BoardParamsError`] violated by `raw`.
    pub fn parse(raw: RawBoardParams) -> Result<Self, BoardParamsError> {
        if !(raw.radius_m.is_finite() && (0.05..=0.50).contains(&raw.radius_m)) {
            return Err(BoardParamsError::RadiusOutOfRange);
        }
        if !(raw.kt_nm_per_a.is_finite() && (0.05..=5.).contains(&raw.kt_nm_per_a)) {
            return Err(BoardParamsError::TorqueConstantOutOfRange);
        }
        if !(raw.mass_kg.is_finite() && (25.0..=250.0).contains(&raw.mass_kg)) {
            return Err(BoardParamsError::MassOutOfRange);
        }
        if !(raw.wheel_inertia_kg_m2.is_finite()
            && (0.005..=0.50).contains(&raw.wheel_inertia_kg_m2))
        {
            return Err(BoardParamsError::WheelInertiaOutOfRange);
        }
        if !(1..=128).contains(&raw.pole_pairs) {
            return Err(BoardParamsError::PolePairsOutOfRange);
        }
        if !(raw.posture_gain_deg_per_grade.is_finite()
            && (-30.0..=30.0).contains(&raw.posture_gain_deg_per_grade))
        {
            return Err(BoardParamsError::PostureGainOutOfRange);
        }
        Ok(Self {
            radius_m: raw.radius_m,
            kt_nm_per_a: raw.kt_nm_per_a,
            mass_kg: raw.mass_kg,
            wheel_inertia_kg_m2: raw.wheel_inertia_kg_m2,
            pole_pairs: raw.pole_pairs,
            posture_gain_deg_per_grade: raw.posture_gain_deg_per_grade,
            mode: raw.mode,
        })
    }

    /// Copy the validated fields into a mutable [`RawBoardParams`] boundary record.
    #[must_use]
    pub const fn to_raw(self) -> RawBoardParams {
        RawBoardParams {
            radius_m: self.radius_m,
            kt_nm_per_a: self.kt_nm_per_a,
            mass_kg: self.mass_kg,
            wheel_inertia_kg_m2: self.wheel_inertia_kg_m2,
            pole_pairs: self.pole_pairs,
            posture_gain_deg_per_grade: self.posture_gain_deg_per_grade,
            mode: self.mode,
        }
    }

    /// Loaded wheel radius in metres.
    #[must_use]
    pub const fn radius_m(self) -> f32 {
        self.radius_m
    }

    /// Loaded wheel radius as a typed [`Distance`].
    #[must_use]
    pub const fn radius(self) -> Distance {
        Distance::from_meters(self.radius_m)
    }

    /// Motor torque constant in Nm/A.
    #[must_use]
    pub const fn kt_nm_per_a(self) -> f32 {
        self.kt_nm_per_a
    }

    /// Board and rider mass in kilograms.
    #[must_use]
    pub const fn mass_kg(self) -> f32 {
        self.mass_kg
    }

    /// Wheel rotational inertia in kg m².
    #[must_use]
    pub const fn wheel_inertia_kg_m2(self) -> f32 {
        self.wheel_inertia_kg_m2
    }

    /// Motor pole pairs.
    #[must_use]
    pub const fn pole_pairs(self) -> u16 {
        self.pole_pairs
    }

    /// Nose-up posture offset in degrees per unit grade.
    #[must_use]
    pub const fn posture_gain_deg_per_grade(self) -> f32 {
        self.posture_gain_deg_per_grade
    }

    /// Equilibrium controller strategy.
    #[must_use]
    pub const fn mode(self) -> EquilibriumMode {
        self.mode
    }

    /// Return a copy with a different equilibrium strategy.
    #[must_use]
    pub const fn with_mode(mut self, mode: EquilibriumMode) -> Self {
        self.mode = mode;
        self
    }

    #[must_use]
    pub(super) const fn with_posture_gain_value(mut self, gain: PostureGain) -> Self {
        self.posture_gain_deg_per_grade = gain.deg_per_grade();
        self
    }

    /// Rider and board mass plus wheel inertia expressed as translating mass.
    #[must_use]
    pub const fn effective_mass(self) -> f32 {
        self.mass_kg + self.wheel_inertia_kg_m2 / (self.radius_m * self.radius_m)
    }

    /// Gravitational weight in newtons.
    #[must_use]
    pub const fn weight(self) -> f32 {
        self.mass_kg * GRAVITY_MPS2
    }

    /// Refloat 200 ERPM threshold as wheel surface speed in m/s.
    #[must_use]
    pub fn heel_lift_mps(self) -> f32 {
        200. * core::f32::consts::TAU * self.radius_m / (60. * f32::from(self.pole_pairs))
    }

    /// Refloat 200 ERPM threshold as a typed wheel surface [`Speed`].
    #[must_use]
    pub fn heel_lift_speed(self) -> Speed {
        Speed::from_meters_per_second(self.heel_lift_mps())
    }

    #[must_use]
    pub(super) const fn attitude_torque_scale(self) -> f32 {
        super::thresholds::attitude::REFERENCE_KT_NM_PER_A / self.kt_nm_per_a
    }

    #[must_use]
    pub(super) const fn current_to_wheel_force_n(self, current: Current) -> f32 {
        current.as_amps() * self.kt_nm_per_a / self.radius_m
    }

    #[must_use]
    pub(super) const fn wheel_force_n_to_current(self, force_n: f32) -> Current {
        Current::from_amps(force_n * self.radius_m / self.kt_nm_per_a)
    }
}

/// Strategy used to sustain equilibrium torque on grades and steady loads.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum EquilibriumMode {
    /// Physical disturbance observer combining wheel momentum and vertical IMU
    /// slope-rate prediction, decoupled from deck attitude control.
    #[default]
    Physical,
    /// Conventional pitch-error integral baseline (Refloat `ki=0.005`, `ki_limit=30`).
    Integral,
}

impl EquilibriumMode {
    /// Wire discriminant for this equilibrium mode (`0 = Physical`, `1 = Integral`).
    #[must_use]
    pub const fn wire_code(self) -> u8 {
        match self {
            Self::Physical => 0,
            Self::Integral => 1,
        }
    }
}
