//! Shared deck control. The caller supplies actuator authority, never a mode.
use crate::balance::{Bounds, Observation, relax};

/// Assumed loaded radius in metres for the Pint fixture.
pub const RADIUS: f32 = 0.1325;
pub(crate) const KT: f32 = 0.62775;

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

    /// Rider and board mass plus wheel inertia expressed as translating mass.
    #[must_use]
    pub const fn effective_mass(self) -> f32 {
        self.mass_kg + self.wheel_inertia_kg_m2 / (self.radius_m * self.radius_m)
    }

    /// Gravitational weight in newtons.
    #[must_use]
    pub const fn weight(self) -> f32 {
        self.mass_kg * 9.81
    }

    /// Refloat 200 ERPM threshold as wheel surface speed in m/s.
    #[must_use]
    pub fn heel_lift_mps(self) -> f32 {
        200. * core::f32::consts::TAU * self.radius_m / (60. * f32::from(self.pole_pairs))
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

#[derive(Clone, Copy)]
pub(crate) struct ControlContext {
    pub vertical: f32,
    pub bounds: Bounds,
    pub contact_active: bool,
    pub assistance: f32,
    pub pushback_deg: f32,
    pub roll: f32,
}

struct EquilibriumOutput {
    amps: f32,
    posture_deg: f32,
}

/// One continuous engagement. All observations use the nose-down positive frame.
#[derive(Clone, Copy, Debug)]
pub struct Ride {
    params: BoardParams,
    center: Option<f32>,
    rate_limit: f32,
    filtered: f32,
    speed: f32,
    load_n: f32,
    vertical_bias: f32,
    slip_reacquire_s: f32,
    integral_a: f32,
    last_equilibrium_a: f32,
    last_attitude_a: f32,
    last_roll: Option<f32>,
}

impl Default for Ride {
    fn default() -> Self {
        Self::new(EquilibriumMode::Physical)
    }
}

fn smoothstep(x: f32, edge0: f32, edge1: f32) -> f32 {
    let u = crate::clamp_f32((x - edge0) / (edge1 - edge0), 0., 1.);
    u * u * (3. - 2. * u)
}

impl Ride {
    /// Create a fresh controller using the chosen equilibrium torque strategy.
    #[must_use]
    pub const fn new(mode: EquilibriumMode) -> Self {
        Self::with_params(BoardParams::pint().with_mode(mode))
    }

    /// Create a controller using a proven-valid board profile.
    #[must_use]
    pub const fn with_params(params: BoardParams) -> Self {
        Self {
            params,
            center: None,
            rate_limit: 0.,
            filtered: 0.,
            speed: 0.,
            load_n: 0.,
            vertical_bias: 0.,
            slip_reacquire_s: 0.,
            integral_a: 0.,
            last_equilibrium_a: 0.,
            last_attitude_a: 0.,
            last_roll: None,
        }
    }

    /// Static physical configuration.
    #[must_use]
    pub const fn params(&self) -> BoardParams {
        self.params
    }

    /// Configure an independent nose-up posture offset (degrees per 100% grade,
    /// i.e. per `1.0` of `sin(grade)`). Zero keeps the deck level on steady climbs.
    #[must_use]
    pub fn with_posture_gain(self, gain: PostureGain) -> Self {
        Self {
            params: BoardParams {
                posture_gain_deg_per_grade: gain.deg_per_grade(),
                ..self.params
            },
            ..self
        }
    }

    /// Equilibrium torque strategy active on this controller.
    #[must_use]
    pub const fn mode(&self) -> EquilibriumMode {
        self.params.mode()
    }

    /// Configured posture gain in degrees per unit grade (`sin(grade)`).
    #[must_use]
    pub const fn posture_gain(&self) -> f32 {
        self.params.posture_gain_deg_per_grade()
    }

    /// Return a fresh controller with identical static configuration (`mode`
    /// and `posture_gain`) and all dynamic history cleared.
    #[must_use]
    pub const fn cleared(&self) -> Self {
        Self::with_params(self.params)
    }

    /// Last equilibrium current contribution in amps (physical load estimate or
    /// accumulated integral current).
    #[must_use]
    pub const fn equilibrium_amps(&self) -> f32 {
        self.last_equilibrium_a
    }

    /// Last attitude PD feedback demand in amps before equilibrium summation.
    #[must_use]
    pub const fn attitude_amps(&self) -> f32 {
        self.last_attitude_a
    }

    /// Estimated signed external longitudinal load in newtons.
    #[must_use]
    pub const fn estimated_load_n(&self) -> f32 {
        self.load_n
    }

    /// Estimated load normalized by nominal weight; this is equivalent longitudinal load, not proven geometric grade.
    #[must_use]
    pub const fn estimated_load_ratio(&self) -> f32 {
        self.load_n / self.params.weight()
    }

    /// Compatibility accessor for estimated longitudinal load ratio, not geometric grade.
    #[must_use]
    pub const fn estimated_grade(&self) -> f32 {
        self.estimated_load_ratio()
    }

    /// Whether the wheel-slip reacquisition hold is active.
    #[must_use]
    pub const fn slip_active(&self) -> bool {
        self.slip_reacquire_s > 0.
    }

    /// Estimate signed external longitudinal resistance (Newtons) and return the
    /// corresponding equilibrium motor current (amps).
    ///
    /// At low frequency, wheel impulse (`KT/r * iq - M_eff * dv/dt`) converges to
    /// the exact gravity and rolling/drag load at steady speed regardless of rider
    /// mass error, without winding up during flat-ground acceleration. At higher
    /// frequency, bias-removed world vertical acceleration predicts slope changes
    /// (`dF_g/dt = (M*g*a_z - F_g*dv/dt) / v`) before the deck pitches.
    fn update_physical_equilibrium(
        &mut self,
        s: Observation,
        vertical: f32,
        bounds: Bounds,
        lead_enabled: bool,
        roll: f32,
    ) -> (f32, f32) {
        let params = self.params;
        let weight = params.weight();
        let v = s.speed;
        let dv = crate::clamp_f32(v - self.speed, -15. * s.dt, 15. * s.dt);
        self.speed = v;

        // Keep equilibrium estimation strictly off throughout the stationary and
        // handtest speed envelope (<= 0.75 m/s), reaching full authority by 1.75 m/s.
        let rolling = smoothstep(v.abs(), 0.75, 1.75);

        // World vertical acceleration on any constant grade at constant speed is zero.
        // Track out slow DC accelerometer/attitude bias so it cannot bias steady torque.
        let wheel_accel = (dv / s.dt).abs();
        let roll_rate = self
            .last_roll
            .map_or(0.0, |prev| ((roll - prev) / s.dt).abs());
        self.last_roll = Some(roll);
        let vertical_conf = 1.0 - smoothstep(roll.abs(), 10_f32.to_radians(), 25_f32.to_radians());
        let bank_stable = 1.0 - smoothstep(roll_rate, 0.25, 0.60);
        if wheel_accel > 12.0 {
            self.slip_reacquire_s = 0.05;
        }
        let in_slip = self.slip_active();
        if !in_slip
            && wheel_accel <= 4.0
            && vertical.abs() <= 4.0
            && roll.abs() <= 10_f32.to_radians()
            && roll_rate <= 0.3
        {
            let bias_alpha = relax(s.dt / 3.0);
            self.vertical_bias = crate::clamp_f32(
                self.vertical_bias + bias_alpha * (vertical - self.vertical_bias),
                -2.0,
                2.0,
            );
        }
        let az = vertical - self.vertical_bias;

        // Guard against wheelslip / unloaded wheel spin: if wheel acceleration
        // exceeds physical ground acceleration (~12 m/s^2), freeze both the
        // kinematic prediction and momentum update instead of corrupting `load_n`.
        let (change, measured_n) = if in_slip {
            (0., self.load_n)
        } else {
            let inv_v = if rolling > 0. { rolling / v } else { 0. };
            let max_change = weight * 2.0 * s.dt;
            let change = crate::clamp_f32(
                (weight * az * s.dt - self.load_n * dv) * inv_v,
                -max_change,
                max_change,
            ) * vertical_conf
                * bank_stable;
            let measured_n = rolling
                * ((params.kt_nm_per_a / params.radius_m) * s.iq
                    - params.effective_mass() * (dv / s.dt));
            (change, measured_n)
        };
        if in_slip && wheel_accel < 6.0 {
            self.slip_reacquire_s = (self.slip_reacquire_s - s.dt).max(0.);
        }
        let prediction = self.load_n + change;

        let obs_alpha = relax(s.dt / 0.30) * bank_stable;
        // Reserve >= 30% of live actuator authority for stabilizing attitude feedback,
        // and cap estimated load at a 25% equivalent grade.
        let phys_limit_n = weight * 0.25;
        let low_n = (0.70 * bounds.low() * params.kt_nm_per_a / params.radius_m).max(-phys_limit_n);
        let high_n =
            (0.70 * bounds.high() * params.kt_nm_per_a / params.radius_m).min(phys_limit_n);
        self.load_n = crate::clamp_f32(
            prediction + obs_alpha * (measured_n - prediction),
            low_n,
            high_n,
        );

        // Short kinematic lead over motor + 25 Hz EMA lag on active slope transitions.
        let lead_n = if lead_enabled {
            crate::clamp_f32(0.012 * change / s.dt, -weight * 0.05, weight * 0.05) * vertical_conf
        } else {
            0.
        };
        let eq = crate::clamp_f32(
            self.load_n * params.radius_m / params.kt_nm_per_a,
            0.70 * bounds.low(),
            0.70 * bounds.high(),
        );
        let lead = if in_slip {
            0.
        } else {
            lead_n * params.radius_m / params.kt_nm_per_a
        };
        (eq, lead)
    }

    /// Return a phase-current proposal in amps. Vertical acceleration is in
    /// world m/s², gravity removed. Invalid samples discard the entire history.
    pub fn update(&mut self, s: Observation, vertical: f32, bounds: Bounds) -> Option<f32> {
        self.control(
            s,
            ControlContext {
                vertical,
                bounds,
                contact_active: true,
                assistance: 1.,
                pushback_deg: 0.,
                roll: 0.,
            },
        )
    }

    pub(crate) fn control(&mut self, s: Observation, context: ControlContext) -> Option<f32> {
        let ControlContext {
            vertical,
            bounds,
            contact_active,
            assistance,
            pushback_deg,
            roll,
        } = context;
        let scale = 0.6075 / self.params.kt_nm_per_a;
        if !(crate::lifecycle::IMU_PERIOD.contains(&s.dt)
            && s.pitch.abs() <= 0.27
            && s.rate.abs() <= 12.
            && s.iq.abs() <= 150.
            && s.speed.abs() <= 40.
            && vertical.abs() <= 80.)
        {
            *self = self.cleared();
            return None;
        }
        let pitch = s.pitch.to_degrees();
        let center = self.center.map_or_else(
            || {
                self.speed = s.speed;
                pitch
            },
            |previous| (previous.abs() - 30. * s.dt).max(0.).copysign(previous),
        );
        self.center = Some(center);
        // Refloat's level stiffness and rate damping, with elapsed-time
        // centering and soft start.
        let rate = crate::clamp_f32(
            0.6 * s.rate.to_degrees() * scale,
            -self.rate_limit,
            self.rate_limit,
        );
        self.rate_limit = (self.rate_limit + 100. * s.dt).min(60.);

        let equilibrium = match self.params.mode() {
            EquilibriumMode::Physical => {
                let amps = if contact_active {
                    let (eq, lead) = self.update_physical_equilibrium(
                        s,
                        vertical,
                        bounds,
                        assistance > 0.,
                        roll,
                    );
                    let opt = crate::clamp_f32(assistance, 0., 1.);
                    crate::clamp_f32(eq + opt * lead, 0.70 * bounds.low(), 0.70 * bounds.high())
                } else {
                    // Never replay a load after footpad contact is lost.
                    self.speed = s.speed;
                    self.load_n = 0.;
                    0.
                };
                let posture_deg = self.params.posture_gain_deg_per_grade()
                    * self.estimated_load_ratio()
                    * crate::clamp_f32(assistance, 0., 1.);
                EquilibriumOutput { amps, posture_deg }
            }
            EquilibriumMode::Integral => {
                self.speed = s.speed;
                self.load_n = 0.;
                let amps = if contact_active {
                    if assistance > 0. {
                        let error_deg = pitch - center + pushback_deg;
                        let max_i = 30. * scale;
                        let low_i = (0.70 * bounds.low()).max(-max_i);
                        let high_i = (0.70 * bounds.high()).min(max_i);
                        self.integral_a = crate::clamp_f32(
                            self.integral_a + error_deg * 0.005 * 720. * scale * s.dt,
                            low_i,
                            high_i,
                        );
                        assistance * self.integral_a
                    } else {
                        self.integral_a = crate::clamp_f32(
                            self.integral_a,
                            0.70 * bounds.low(),
                            0.70 * bounds.high(),
                        );
                        0.
                    }
                } else {
                    self.integral_a = 0.;
                    0.
                };
                EquilibriumOutput {
                    amps,
                    posture_deg: 0.,
                }
            }
        };
        let attitude =
            20. * (pitch - center + pushback_deg + equilibrium.posture_deg) * scale + rate;
        self.last_attitude_a = attitude;
        self.last_equilibrium_a = equilibrium.amps;

        let alpha = relax(core::f32::consts::TAU * 25. * s.dt);
        let target = bounds.project(attitude + equilibrium.amps);
        self.filtered = bounds.project(self.filtered + alpha * (target - self.filtered));
        Some(self.filtered)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const WEIGHT: f32 = 177. * 0.453_592_37 * 9.81;
    const EFFECTIVE_MASS: f32 = 177. * 0.453_592_37 + 0.06 / (0.1325 * 0.1325);

    fn context(bounds: Bounds, assistance: f32, vertical: f32, roll: f32) -> ControlContext {
        ControlContext {
            vertical,
            bounds,
            contact_active: true,
            assistance,
            pushback_deg: 0.,
            roll,
        }
    }

    #[test]
    fn posture_gain_parse_bounds_values_before_infallible_configuration() {
        assert!(PostureGain::parse(0.0).unwrap().deg_per_grade().abs() < f32::EPSILON);
        assert!((PostureGain::parse(30.0).unwrap().deg_per_grade() - 30.0).abs() < f32::EPSILON);
        assert_eq!(
            PostureGain::parse(-0.1),
            Err(BoardParamsError::PostureGainOutOfRange)
        );
        assert_eq!(
            PostureGain::parse(30.1),
            Err(BoardParamsError::PostureGainOutOfRange)
        );
        assert_eq!(
            PostureGain::parse(f32::NAN),
            Err(BoardParamsError::PostureGainOutOfRange)
        );
        assert!(
            (Ride::default()
                .with_posture_gain(PostureGain::parse(20.0).unwrap())
                .posture_gain()
                - 20.0)
                .abs()
                < f32::EPSILON
        );
    }

    #[test]
    fn board_params_parse_pint_and_custom_profiles() {
        let pint = BoardParams::pint();
        assert_eq!(BoardParams::parse(pint.to_raw()), Ok(pint));
        let custom_raw = RawBoardParams {
            radius_m: 0.15,
            kt_nm_per_a: 0.72,
            mass_kg: 95.,
            pole_pairs: 15,
            ..pint.to_raw()
        };
        let custom = BoardParams::parse(custom_raw).expect("valid custom board params");
        assert_eq!(custom.to_raw(), custom_raw);
        assert_eq!(Ride::default().params(), pint);
    }

    #[test]
    fn board_params_parse_rejects_out_of_range_fields() {
        let pint = BoardParams::pint();
        for (invalid, expected) in [
            (
                RawBoardParams {
                    radius_m: f32::NAN,
                    ..pint.to_raw()
                },
                BoardParamsError::RadiusOutOfRange,
            ),
            (
                RawBoardParams {
                    radius_m: 0.,
                    ..pint.to_raw()
                },
                BoardParamsError::RadiusOutOfRange,
            ),
            (
                RawBoardParams {
                    radius_m: -0.1,
                    ..pint.to_raw()
                },
                BoardParamsError::RadiusOutOfRange,
            ),
            (
                RawBoardParams {
                    radius_m: 0.51,
                    ..pint.to_raw()
                },
                BoardParamsError::RadiusOutOfRange,
            ),
            (
                RawBoardParams {
                    kt_nm_per_a: f32::INFINITY,
                    ..pint.to_raw()
                },
                BoardParamsError::TorqueConstantOutOfRange,
            ),
            (
                RawBoardParams {
                    kt_nm_per_a: 0.,
                    ..pint.to_raw()
                },
                BoardParamsError::TorqueConstantOutOfRange,
            ),
            (
                RawBoardParams {
                    mass_kg: f32::NEG_INFINITY,
                    ..pint.to_raw()
                },
                BoardParamsError::MassOutOfRange,
            ),
            (
                RawBoardParams {
                    mass_kg: 24.,
                    ..pint.to_raw()
                },
                BoardParamsError::MassOutOfRange,
            ),
            (
                RawBoardParams {
                    wheel_inertia_kg_m2: 0.001,
                    ..pint.to_raw()
                },
                BoardParamsError::WheelInertiaOutOfRange,
            ),
            (
                RawBoardParams {
                    pole_pairs: 0,
                    ..pint.to_raw()
                },
                BoardParamsError::PolePairsOutOfRange,
            ),
            (
                RawBoardParams {
                    pole_pairs: 129,
                    ..pint.to_raw()
                },
                BoardParamsError::PolePairsOutOfRange,
            ),
            (
                RawBoardParams {
                    posture_gain_deg_per_grade: f32::NAN,
                    ..pint.to_raw()
                },
                BoardParamsError::PostureGainOutOfRange,
            ),
            (
                RawBoardParams {
                    posture_gain_deg_per_grade: 31.,
                    ..pint.to_raw()
                },
                BoardParamsError::PostureGainOutOfRange,
            ),
        ] {
            assert_eq!(
                BoardParams::parse(invalid),
                Err(expected),
                "unexpected result for {invalid:?}"
            );
        }
    }

    #[test]
    fn custom_board_parameters_converge_to_steady_climb_current() {
        let params = BoardParams::parse(RawBoardParams {
            radius_m: 0.15,
            kt_nm_per_a: 0.72,
            mass_kg: 95.,
            pole_pairs: 15,
            ..BoardParams::pint().to_raw()
        })
        .expect("valid board params");
        let mut ride = Ride::with_params(params);
        let bounds = Bounds::try_symmetric(60.).unwrap();
        let expected = params.weight() * 0.05 * params.radius_m / params.kt_nm_per_a;
        let mut current = 0.;
        for _ in 0..2000 {
            current = ride
                .update(
                    Observation {
                        pitch: 0.,
                        rate: 0.,
                        speed: 3.,
                        iq: expected,
                        dt: 0.002,
                    },
                    0.,
                    bounds,
                )
                .unwrap();
        }
        assert!(
            (current - expected).abs() < 0.05,
            "expected {expected} A, got {current} A"
        );
        assert!((ride.estimated_grade() - 0.05).abs() < 0.001);
        assert!(
            (params.heel_lift_mps() - 200. * core::f32::consts::TAU * 0.15 / 900.).abs()
                < f32::EPSILON
        );
    }

    #[test]
    fn vertical_impulse_adds_support_only_while_rolling_and_resets_on_dropout() {
        for speed in [0., 7.] {
            let mut level = Ride::default();
            let mut rise = Ride::default();
            let bounds = Bounds::try_symmetric(60.).unwrap();
            let mut s = Observation {
                speed,
                pitch: 0.,
                rate: 0.,
                iq: 0.,
                dt: 0.002,
            };
            for _ in 0..30 {
                level.update(s, 0., bounds).unwrap();
                rise.update(s, 0., bounds).unwrap();
                s.pitch = 0.003;
            }
            let base = level.update(s, 0., bounds).unwrap();
            let loaded = rise.update(s, 3., bounds).unwrap();
            if speed > 0. {
                // Proactive vertical acceleration support acts even when attitude feedback is modest,
                // while staying within the reserved actuator headroom.
                assert!(loaded > base + 0.1 && rise.equilibrium_amps() > 0.1);
                assert!(rise.equilibrium_amps() <= 0.70 * bounds.high());
            } else {
                assert_eq!(base.to_bits(), loaded.to_bits());
            }
            assert!(rise.update(s, f32::NAN, bounds).is_none());
            assert!(rise.update(s, 0., bounds).unwrap().abs() < f32::EPSILON);
            assert!(rise.equilibrium_amps().abs() < f32::EPSILON);
        }
    }

    #[test]
    fn physical_equilibrium_holds_steady_climb_with_level_deck_and_releases_at_crest() {
        let mut ride = Ride::default();
        let bounds = Bounds::try_symmetric(60.).unwrap();
        let grade = 0.05_f32;
        let climb_amps = WEIGHT * grade * RADIUS / KT;

        // Climb at steady 3 m/s with a completely level deck (pitch = 0, rate = 0).
        let mut iq = 0_f32;
        for _ in 0..1500 {
            let s = Observation {
                pitch: 0.,
                rate: 0.,
                speed: 3.,
                iq: climb_amps,
                dt: 0.002,
            };
            iq = ride.update(s, 0., bounds).unwrap();
        }
        assert!(
            (iq - climb_amps).abs() < 0.05,
            "expected equilibrium {climb_amps} A at level deck, got {iq} A"
        );
        assert!((ride.estimated_grade() - grade).abs() < 0.001);

        // Crest onto flat ground: motor torque accelerates wheel forward (dv/dt = F/M_eff),
        // so wheel impulse immediately drops to zero and equilibrium releases cleanly.
        let mut speed = 3_f32;
        for _ in 0..600 {
            let accel = (KT / RADIUS) * iq / EFFECTIVE_MASS;
            speed += accel * 0.002;
            let s = Observation {
                pitch: 0.,
                rate: 0.,
                speed,
                iq,
                dt: 0.002,
            };
            iq = ride.update(s, 0., bounds).unwrap();
        }
        assert!(
            iq.abs() < 0.25 && ride.equilibrium_amps().abs() < 0.25,
            "expected equilibrium to release on crest, got iq={iq} eq={}",
            ride.equilibrium_amps()
        );
    }

    #[test]
    fn vertical_dc_bias_does_not_create_steady_state_equilibrium_offset() {
        let mut ride = Ride::default();
        let bounds = Bounds::try_symmetric(60.).unwrap();
        let mut iq = 0_f32;
        for _ in 0..8000 {
            let s = Observation {
                pitch: 0.,
                rate: 0.,
                speed: 3.,
                iq: 0.,
                dt: 0.002,
            };
            iq = ride.update(s, 0.25, bounds).unwrap();
        }
        assert!(
            iq.abs() < 0.05,
            "DC vertical bias should wash out cleanly, got {iq} A"
        );
    }

    #[test]
    fn independent_posture_gain_shifts_reference_without_fighting_equilibrium() {
        let mut level = Ride::default();
        let mut pitched = Ride::default().with_posture_gain(PostureGain::parse(20.0).unwrap());
        let bounds = Bounds::try_symmetric(60.).unwrap();
        let climb_amps = WEIGHT * 0.05 * RADIUS / KT;
        for _ in 0..1500 {
            let s = Observation {
                pitch: 0.,
                rate: 0.,
                speed: 3.,
                iq: climb_amps,
                dt: 0.002,
            };
            level.update(s, 0., bounds).unwrap();
            pitched.update(s, 0., bounds).unwrap();
        }
        // On a 5% grade, 20 deg/grade requests 1.0 deg nose-up (-1.0 deg in nose-down positive),
        // so at pitch = 0 the deck pitches nose-up (lower positive drive current than level).
        let level_out = level
            .update(
                Observation {
                    pitch: 0.,
                    rate: 0.,
                    speed: 3.,
                    iq: climb_amps,
                    dt: 0.002,
                },
                0.,
                bounds,
            )
            .unwrap();
        let pitched_at_target = pitched
            .update(
                Observation {
                    pitch: (-1.0_f32).to_radians(),
                    rate: 0.,
                    speed: 3.,
                    iq: climb_amps,
                    dt: 0.002,
                },
                0.,
                bounds,
            )
            .unwrap();
        // Run a few ticks so the 25 Hz EMA settles to the new pitch reference.
        let mut settled = pitched_at_target;
        for _ in 0..40 {
            settled = pitched
                .update(
                    Observation {
                        pitch: (-1.0_f32).to_radians(),
                        rate: 0.,
                        speed: 3.,
                        iq: climb_amps,
                        dt: 0.002,
                    },
                    0.,
                    bounds,
                )
                .unwrap();
        }
        assert!(
            (settled - level_out).abs() < 0.25,
            "at its 1 deg nose-up target, pitched equilibrium should match level climb current: {settled} vs {level_out}"
        );
    }

    #[test]
    fn physical_equilibrium_converges_for_mismatched_rider_masses_without_flat_windup() {
        let bounds = Bounds::try_symmetric(60.).unwrap();
        for true_mass_kg in [55.0_f32, 85.0, 115.0] {
            let mut ride = Ride::default();
            let grade = 0.05_f32;
            let climb_amps = true_mass_kg * 9.81 * grade * RADIUS / KT;
            let mut iq = 0.0_f32;
            for _ in 0..2000 {
                let s = Observation {
                    pitch: 0.,
                    rate: 0.,
                    speed: 3.,
                    iq: climb_amps,
                    dt: 0.002,
                };
                iq = ride.update(s, 0., bounds).unwrap();
            }
            assert!(
                (iq - climb_amps).abs() < 0.05,
                "mass={true_mass_kg}: expected {climb_amps} A, got {iq} A"
            );
        }
    }

    #[test]
    fn integral_baseline_holds_level_climb_but_persists_at_crest_without_pitch_error() {
        let mut integral = Ride::new(EquilibriumMode::Integral);
        let bounds = Bounds::try_symmetric(60.).unwrap();
        // Accumulate uphill integral from sustained nose-down pitch error.
        for _ in 0..1000 {
            let s = Observation {
                pitch: 0.02,
                rate: 0.,
                speed: 3.,
                iq: 8.3,
                dt: 0.002,
            };
            integral.update(s, 0., bounds).unwrap();
        }
        let held = integral.equilibrium_amps();
        assert!(held > 5.0, "expected accumulated integral, got {held}");
        // At a crest with pitch = 0 and accelerating wheel, conventional integral stays stuck.
        let mut speed = 3.0_f32;
        for _ in 0..300 {
            speed += 0.5 * 0.002;
            let s = Observation {
                pitch: 0.,
                rate: 0.,
                speed,
                iq: held,
                dt: 0.002,
            };
            integral.update(s, 0., bounds).unwrap();
        }
        assert!(
            (integral.equilibrium_amps() - held).abs() < 1e-4,
            "conventional integral cannot unwind at zero pitch error"
        );
    }

    #[test]
    fn wheelslip_spike_does_not_drive_equilibrium_negative() {
        let mut ride = Ride::default();
        let bounds = Bounds::try_symmetric(60.).unwrap();
        let climb_amps = WEIGHT * 0.05 * RADIUS / KT;
        for _ in 0..1000 {
            let s = Observation {
                pitch: 0.,
                rate: 0.,
                speed: 3.,
                iq: climb_amps,
                dt: 0.002,
            };
            ride.update(s, 0., bounds).unwrap();
        }
        let before = ride.equilibrium_amps();
        // Sudden free-spin wheel slip (+20 m/s^2 for 40 ms)
        let mut speed = 3.0_f32;
        for _ in 0..20 {
            speed += 20.0 * 0.002;
            let s = Observation {
                pitch: 0.,
                rate: 0.,
                speed,
                iq: climb_amps,
                dt: 0.002,
            };
            ride.update(s, 0., bounds).unwrap();
        }
        assert!(
            (ride.equilibrium_amps() - before).abs() < 0.5,
            "wheelslip should freeze momentum update: before={before} after={}",
            ride.equilibrium_amps()
        );
    }

    #[test]
    fn physical_equilibrium_is_continuous_across_assistance_sweep_in_both_directions() {
        let bounds = Bounds::try_symmetric(60.).unwrap();
        for direction in [-1., 1.] {
            let mut ride = Ride::default();
            let s = Observation {
                pitch: 0.,
                rate: 0.,
                speed: direction * 3.,
                iq: 6.,
                dt: 0.002,
            };
            for _ in 0..1000 {
                ride.update(s, 0., bounds).unwrap();
            }
            let levels = [1., 0.75, 0.5, 0.25, 0.1, 0.01, 0., 0.01, 0.5, 1.];
            let mut previous: Option<f32> = None;
            for assistance in levels {
                ride.control(s, context(bounds, assistance, 0., 0.))
                    .unwrap();
                let equilibrium = ride.equilibrium_amps();
                if let Some(before) = previous {
                    assert!(
                        (equilibrium - before).abs() < 0.05,
                        "assistance {assistance}: {before} -> {equilibrium}"
                    );
                }
                previous = Some(equilibrium);
            }
        }
    }

    #[test]
    fn vertical_impulse_and_wheelslip_do_not_corrupt_load_or_bias() {
        let mut ride = Ride::default();
        let bounds = Bounds::try_symmetric(60.).unwrap();
        let sample = |speed, iq| Observation {
            pitch: 0.,
            rate: 0.,
            speed,
            iq,
            dt: 0.002,
        };
        for _ in 0..1000 {
            ride.update(sample(3., 5.), 0., bounds).unwrap();
        }
        let bias = ride.vertical_bias;
        ride.update(sample(3., 5.), 30., bounds).unwrap();
        assert_eq!(ride.vertical_bias.to_bits(), bias.to_bits());
        let load = ride.load_n;
        ride.update(sample(3.1, 5.), 0., bounds).unwrap();
        assert_eq!(ride.load_n.to_bits(), load.to_bits());
        assert!(ride.slip_active());
        for i in 1..=25 {
            ride.update(sample(3.1, 5.), 0., bounds).unwrap();
            assert_eq!(
                ride.load_n.to_bits(),
                load.to_bits(),
                "load changed during reacquisition interval {i}"
            );
        }
        assert!(!ride.slip_active());
    }

    #[test]
    fn sustained_carve_gates_vertical_prediction_and_prevents_bias_rebound() {
        let mut ride = Ride::default();
        let bounds = Bounds::try_symmetric(60.).unwrap();
        let s = Observation {
            pitch: 0.,
            rate: 0.,
            speed: 3.,
            iq: 0.,
            dt: 0.002,
        };
        for i in 0..1000 {
            let roll = 25_f32.to_radians();
            ride.control(s, context(bounds, 1., 0.4, roll)).unwrap();
            if i > 10 {
                assert!(ride.equilibrium_amps().abs() < 0.3);
            }
        }
        for i in 0_u16..1000 {
            let roll = (25.0 * (1.0 - (f32::from(i) / 999.0))).to_radians();
            ride.control(s, context(bounds, 1., 0., roll)).unwrap();
        }
        assert!(
            ride.equilibrium_amps().abs() < 0.3,
            "{} A",
            ride.equilibrium_amps()
        );
        assert!(
            ride.vertical_bias.abs() < 0.01,
            "bias {}",
            ride.vertical_bias
        );
    }

    #[test]
    fn rapid_bank_transition_suppresses_crown_radius_dv_spike_while_steady_bank_learns_drag() {
        let mut ride = Ride::default();
        let bounds = Bounds::try_symmetric(60.).unwrap();
        let mut s = Observation {
            pitch: 0.,
            rate: 0.,
            speed: 3.,
            iq: 0.,
            dt: 0.002,
        };
        for _ in 0..100 {
            ride.control(s, context(bounds, 1., 0., 0.)).unwrap();
        }
        for i in 0_u16..250 {
            s.speed += 0.4 / 250.0;
            let roll = (30.0 * (f32::from(i) + 1.0) / 250.0).to_radians();
            ride.control(s, context(bounds, 1., 0., roll)).unwrap();
        }
        assert!(
            ride.equilibrium_amps().abs() < 1.5,
            "transition {} A",
            ride.equilibrium_amps()
        );
        // A persistent 2.5 A resisting scrub force is visible to the settled observer.
        s.iq = 2.5;
        for _ in 0..1200 {
            ride.control(s, context(bounds, 1., 0., 30_f32.to_radians()))
                .unwrap();
        }
        assert!(
            (ride.equilibrium_amps() - 2.5).abs() < 0.15,
            "steady {} A",
            ride.equilibrium_amps()
        );
    }
}
