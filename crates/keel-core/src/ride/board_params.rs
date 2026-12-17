//! Board and rider physical parameters and equilibrium mode configuration.

pub use keel_protocol::EquilibriumMode;
use vescpkg_rs_units::{Current, Distance, Speed};

/// Assumed loaded radius in metres for the Pint fixture.
pub const RADIUS: f32 = 0.1325;
pub(crate) const KT: f32 = 0.62775;
pub(super) const GRAVITY_MPS2: f32 = 9.81;

/// Validated wheel, motor, rider and control parameters for a direct-drive vehicle.
pub type VehicleProfile = BoardParams;

/// Vehicle parameters before validation by [`VehicleProfile::parse`].
pub type RawVehicleProfile = RawBoardParams;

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

impl core::fmt::Display for BoardParamsError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "{self:?}")
    }
}
impl core::error::Error for BoardParamsError {}

/// Proven-valid posture response in degrees per unit grade.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PostureGain(f32);

impl PostureGain {
    /// Parse posture gain in the supported `0..=30` degree range.
    ///
    /// # Errors
    ///
    /// Returns [`BoardParamsError::PostureGainOutOfRange`] for non-finite or out-of-range values.
    pub const fn parse(deg_per_grade: f32) -> Result<Self, BoardParamsError> {
        if !(deg_per_grade >= 0.0 && deg_per_grade <= 30.0) {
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
    posture_gain: PostureGain,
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
    /// Synthetic 18-inch electric unicycle for simulation and exploration.
    /// These assumptions have no measured hardware qualification.
    #[must_use]
    pub const fn synthetic_euc_exploration() -> Self {
        Self {
            radius_m: 0.23,
            kt_nm_per_a: 1.15,
            mass_kg: 105.0,
            wheel_inertia_kg_m2: 0.14,
            pole_pairs: 28,
            posture_gain: PostureGain(0.0),
            mode: EquilibriumMode::Physical,
        }
    }

    /// Pint board and rider fixture parameters.
    #[must_use]
    pub const fn pint() -> Self {
        Self {
            radius_m: RADIUS,
            kt_nm_per_a: KT,
            mass_kg: 177. * 0.453_592_37,
            wheel_inertia_kg_m2: 0.06,
            pole_pairs: 15,
            posture_gain: PostureGain(0.),
            mode: EquilibriumMode::Physical,
        }
    }

    /// Parse raw physical parameters, rejecting non-finite or out-of-range fields.
    ///
    /// # Errors
    ///
    /// Returns the first [`BoardParamsError`] violated by `raw`.
    pub const fn parse(raw: RawBoardParams) -> Result<Self, BoardParamsError> {
        if !(raw.radius_m >= 0.05 && raw.radius_m <= 0.50) {
            return Err(BoardParamsError::RadiusOutOfRange);
        }
        if !(raw.kt_nm_per_a >= 0.05 && raw.kt_nm_per_a <= 5.0) {
            return Err(BoardParamsError::TorqueConstantOutOfRange);
        }
        if !(raw.mass_kg >= 25.0 && raw.mass_kg <= 250.0) {
            return Err(BoardParamsError::MassOutOfRange);
        }
        if !(raw.wheel_inertia_kg_m2 >= 0.005 && raw.wheel_inertia_kg_m2 <= 0.50) {
            return Err(BoardParamsError::WheelInertiaOutOfRange);
        }
        if raw.pole_pairs < 1 || raw.pole_pairs > 128 {
            return Err(BoardParamsError::PolePairsOutOfRange);
        }
        let posture_gain = match PostureGain::parse(raw.posture_gain_deg_per_grade) {
            Ok(gain) => gain,
            Err(error) => return Err(error),
        };
        Ok(Self {
            radius_m: raw.radius_m,
            kt_nm_per_a: raw.kt_nm_per_a,
            mass_kg: raw.mass_kg,
            wheel_inertia_kg_m2: raw.wheel_inertia_kg_m2,
            pole_pairs: raw.pole_pairs,
            posture_gain,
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
            posture_gain_deg_per_grade: self.posture_gain.deg_per_grade(),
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
        self.posture_gain.deg_per_grade()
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
        self.posture_gain = gain;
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

    /// Convert signed electrical RPM to wheel surface speed.
    #[must_use]
    pub fn erpm_to_speed(self, erpm: f32) -> Speed {
        Speed::from_meters_per_second(
            erpm * core::f32::consts::TAU * self.radius_m / (60. * f32::from(self.pole_pairs)),
        )
    }

    /// Convert wheel surface speed to signed electrical RPM.
    #[must_use]
    pub fn speed_to_erpm(self, speed: Speed) -> f32 {
        speed.as_meters_per_second() * (60. * f32::from(self.pole_pairs))
            / (core::f32::consts::TAU * self.radius_m)
    }

    /// Electromagnetic torque in N·m for signed q-axis current.
    #[must_use]
    pub const fn current_to_torque_nm(self, current: Current) -> f32 {
        current.as_amps() * self.kt_nm_per_a
    }

    /// Signed q-axis current for electromagnetic torque in N·m.
    #[must_use]
    pub const fn torque_nm_to_current(self, torque_nm: f32) -> Current {
        Current::from_amps(torque_nm / self.kt_nm_per_a)
    }

    /// Refloat 200 ERPM threshold as wheel surface speed in m/s.
    #[must_use]
    pub fn heel_lift_mps(self) -> f32 {
        self.heel_lift_speed().as_meters_per_second()
    }

    /// Refloat 200 ERPM threshold as a typed wheel surface [`Speed`].
    #[must_use]
    pub fn heel_lift_speed(self) -> Speed {
        self.erpm_to_speed(200.)
    }

    #[must_use]
    pub(super) const fn attitude_torque_scale(self) -> f32 {
        super::thresholds::attitude::REFERENCE_KT_NM_PER_A / self.kt_nm_per_a
    }

    #[must_use]
    pub(super) const fn current_to_wheel_force_n(self, current: Current) -> f32 {
        self.current_to_torque_nm(current) / self.radius_m
    }

    #[must_use]
    pub(super) const fn wheel_force_n_to_current(self, force_n: f32) -> Current {
        self.torque_nm_to_current(force_n * self.radius_m)
    }
}
