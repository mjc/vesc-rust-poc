//! Analytical 2D coupled rigid-body mechanics for a synthetic exploration
//! electric unicycle (EUC) model.
//!
//! **Important scope note:** This module implements an analytical **synthetic
//! exploration model** for coupled wheel, chassis, and rider dynamics. It is
//! **not** a measured hardware qualification specification for any physical EUC.
//!
//! The generalized coordinates are `q = [s, phi, psi]` with velocities
//! `qd = [s_dot, phi_dot, psi_dot]`:
//! - `s`: axle position along the road (`m`), rolling without slip
//!   (`theta_w = s / wheel_radius_m`).
//! - `phi`: chassis pitch angle (`rad`), nose-down positive from the road
//!   normal.
//! - `psi`: rider lean angle (`rad`), forward positive from the road normal.

#![allow(clippy::similar_names)]

use core::fmt;

/// Standard gravitational acceleration (`m/s²`).
const GRAVITY_MPS2: f64 = 9.81;

/// Minimum pivot magnitude accepted during 3x3 Gaussian elimination.
const SINGULAR_PIVOT_EPS: f64 = 1e-14;

/// Validation or numerical evaluation error for the synthetic EUC model.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EucError {
    /// Wheel mass must be finite and strictly positive.
    InvalidWheelMass,
    /// Wheel rolling radius must be finite and strictly positive.
    InvalidWheelRadius,
    /// Wheel axial moment of inertia must be finite and strictly positive.
    InvalidWheelInertia,
    /// Chassis mass must be finite and strictly positive.
    InvalidChassisMass,
    /// Chassis pitch moment of inertia must be finite and strictly positive.
    InvalidChassisInertia,
    /// Chassis center-of-mass offsets must be finite.
    InvalidChassisComOffset,
    /// Pedal pivot offsets must be finite.
    InvalidPedalOffset,
    /// Rider mass must be finite and strictly positive.
    InvalidRiderMass,
    /// Rider center-of-mass height above the pedal pivot must be finite and strictly positive.
    InvalidRiderHeight,
    /// Rider moment of inertia about the center of mass must be finite and strictly positive.
    InvalidRiderInertia,
    /// Passive ankle stiffness must be finite and non-negative.
    InvalidAnkleStiffness,
    /// Passive ankle damping must be finite and non-negative.
    InvalidAnkleDamping,
    /// Power-pad dead zone must be finite and non-negative.
    InvalidPadDeadZone,
    /// Power-pad stiffness must be finite and non-negative.
    InvalidPadStiffness,
    /// Power-pad damping must be finite and non-negative.
    InvalidPadDamping,
    /// Road grade must be finite with magnitude at most `1.0`.
    InvalidRoadGrade,
    /// Rolling resistance coefficient must be finite and non-negative.
    InvalidRollingResistance,
    /// Air density must be finite and non-negative.
    InvalidAirDensity,
    /// Aerodynamic drag area must be finite and non-negative.
    InvalidDragArea,
    /// Headwind speed must be finite.
    InvalidHeadwind,
    /// Rolling regularization speed must be finite and strictly positive.
    InvalidRollingRegularization,
    /// State vector contains a non-finite component.
    InvalidState,
    /// Integration time step must be finite and strictly positive.
    InvalidTimeStep,
    /// Applied motor or rider torque must be finite.
    InvalidInputTorque,
    /// Coupled 3x3 inertia matrix is singular or numerically degenerate.
    SingularMassMatrix,
    /// Dynamics evaluation or integration produced a non-finite value.
    NonFiniteOutput,
}

impl fmt::Display for EucError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidWheelMass => f.write_str("wheel mass must be finite and positive"),
            Self::InvalidWheelRadius => f.write_str("wheel radius must be finite and positive"),
            Self::InvalidWheelInertia => f.write_str("wheel inertia must be finite and positive"),
            Self::InvalidChassisMass => f.write_str("chassis mass must be finite and positive"),
            Self::InvalidChassisInertia => {
                f.write_str("chassis inertia must be finite and positive")
            }
            Self::InvalidChassisComOffset => {
                f.write_str("chassis center-of-mass offsets must be finite")
            }
            Self::InvalidPedalOffset => f.write_str("pedal pivot offsets must be finite"),
            Self::InvalidRiderMass => f.write_str("rider mass must be finite and positive"),
            Self::InvalidRiderHeight => f.write_str("rider COM height must be finite and positive"),
            Self::InvalidRiderInertia => f.write_str("rider inertia must be finite and positive"),
            Self::InvalidAnkleStiffness => {
                f.write_str("ankle stiffness must be finite and non-negative")
            }
            Self::InvalidAnkleDamping => {
                f.write_str("ankle damping must be finite and non-negative")
            }
            Self::InvalidPadDeadZone => {
                f.write_str("power-pad dead zone must be finite and non-negative")
            }
            Self::InvalidPadStiffness => {
                f.write_str("power-pad stiffness must be finite and non-negative")
            }
            Self::InvalidPadDamping => {
                f.write_str("power-pad damping must be finite and non-negative")
            }
            Self::InvalidRoadGrade => f.write_str("road grade must be finite with |grade| <= 1.0"),
            Self::InvalidRollingResistance => {
                f.write_str("rolling resistance coefficient must be finite and non-negative")
            }
            Self::InvalidAirDensity => f.write_str("air density must be finite and non-negative"),
            Self::InvalidDragArea => f.write_str("drag area `CdA` must be finite and non-negative"),
            Self::InvalidHeadwind => f.write_str("headwind speed must be finite"),
            Self::InvalidRollingRegularization => {
                f.write_str("rolling regularization speed must be finite and positive")
            }
            Self::InvalidState => f.write_str("state coordinates and velocities must be finite"),
            Self::InvalidTimeStep => f.write_str("time step `dt_s` must be finite and positive"),
            Self::InvalidInputTorque => {
                f.write_str("applied motor and rider torques must be finite")
            }
            Self::SingularMassMatrix => f.write_str("coupled 3x3 mass matrix is singular"),
            Self::NonFiniteOutput => {
                f.write_str("dynamics evaluation or integration produced a non-finite value")
            }
        }
    }
}

impl core::error::Error for EucError {}

fn require_positive(value: f64, error: EucError) -> Result<(), EucError> {
    if value.is_finite() && value > 0.0 {
        Ok(())
    } else {
        Err(error)
    }
}

fn require_non_negative(value: f64, error: EucError) -> Result<(), EucError> {
    if value.is_finite() && value >= 0.0 {
        Ok(())
    } else {
        Err(error)
    }
}

fn require_finite(value: f64, error: EucError) -> Result<(), EucError> {
    if value.is_finite() {
        Ok(())
    } else {
        Err(error)
    }
}

/// Validated wheel, chassis, center-of-mass, and pedal-pivot geometry for the
/// synthetic EUC model.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct EucChassis {
    /// Wheel assembly mass (`kg`, `> 0`).
    pub wheel_mass_kg: f64,
    /// Tire rolling radius (`m`, `> 0`).
    pub wheel_radius_m: f64,
    /// Wheel rotational inertia about the axle (`kg·m²`, `> 0`).
    pub wheel_inertia_kg_m2: f64,
    /// Suspended chassis mass (`kg`, `> 0`).
    pub chassis_mass_kg: f64,
    /// Chassis pitch inertia about its own center of mass (`kg·m²`, `> 0`).
    pub chassis_inertia_kg_m2: f64,
    /// Longitudinal chassis COM offset in the chassis frame (`m`, nose-forward positive).
    pub chassis_com_x_m: f64,
    /// Vertical chassis COM offset above the axle in the chassis frame (`m`).
    pub chassis_com_z_m: f64,
    /// Longitudinal pedal-pivot offset in the chassis frame (`m`, nose-forward positive).
    pub pedal_offset_x_m: f64,
    /// Vertical pedal-pivot offset relative to the axle (`m`, negative below axle).
    pub pedal_offset_z_m: f64,
}

impl EucChassis {
    /// Representative synthetic 18-inch exploration EUC chassis parameters.
    ///
    /// Not calibrated against any specific physical hardware unit.
    #[must_use]
    pub const fn synthetic_18in() -> Self {
        Self {
            wheel_mass_kg: 4.5,
            wheel_radius_m: 0.2286,
            wheel_inertia_kg_m2: 0.08,
            chassis_mass_kg: 18.0,
            chassis_inertia_kg_m2: 0.45,
            chassis_com_x_m: 0.015,
            chassis_com_z_m: 0.14,
            pedal_offset_x_m: 0.02,
            pedal_offset_z_m: -0.06,
        }
    }

    /// Validate all chassis mass, inertia, radius, and offset parameters.
    ///
    /// # Errors
    ///
    /// Returns [`EucError`] if any parameter fails positivity or finiteness checks.
    pub fn validate(&self) -> Result<(), EucError> {
        require_positive(self.wheel_mass_kg, EucError::InvalidWheelMass)?;
        require_positive(self.wheel_radius_m, EucError::InvalidWheelRadius)?;
        require_positive(self.wheel_inertia_kg_m2, EucError::InvalidWheelInertia)?;
        require_positive(self.chassis_mass_kg, EucError::InvalidChassisMass)?;
        require_positive(self.chassis_inertia_kg_m2, EucError::InvalidChassisInertia)?;
        require_finite(self.chassis_com_x_m, EucError::InvalidChassisComOffset)?;
        require_finite(self.chassis_com_z_m, EucError::InvalidChassisComOffset)?;
        require_finite(self.pedal_offset_x_m, EucError::InvalidPedalOffset)?;
        require_finite(self.pedal_offset_z_m, EucError::InvalidPedalOffset)?;
        Ok(())
    }
}

impl Default for EucChassis {
    fn default() -> Self {
        Self::synthetic_18in()
    }
}

/// Unilateral Kelvin–Voigt contact parameters for one side of a power pad.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct PowerPadSide {
    /// Angular dead zone before pad contact engages (`rad`, `>= 0`).
    pub dead_zone_rad: f64,
    /// Contact stiffness beyond `dead_zone_rad` (`N·m/rad`, `>= 0`).
    pub stiffness_nm_per_rad: f64,
    /// Contact damping while engaged (`N·m·s/rad`, `>= 0`).
    pub damping_nms_per_rad: f64,
}

impl PowerPadSide {
    /// Construct and validate a [`PowerPadSide`].
    ///
    /// # Errors
    ///
    /// Returns [`EucError`] if any parameter is negative or non-finite.
    pub fn try_new(
        dead_zone_rad: f64,
        stiffness_nm_per_rad: f64,
        damping_nms_per_rad: f64,
    ) -> Result<Self, EucError> {
        let side = Self {
            dead_zone_rad,
            stiffness_nm_per_rad,
            damping_nms_per_rad,
        };
        side.validate()?;
        Ok(side)
    }

    /// Validate that dead zone, stiffness, and damping are finite and non-negative.
    ///
    /// # Errors
    ///
    /// Returns [`EucError`] if any field is negative or non-finite.
    pub fn validate(&self) -> Result<(), EucError> {
        require_non_negative(self.dead_zone_rad, EucError::InvalidPadDeadZone)?;
        require_non_negative(self.stiffness_nm_per_rad, EucError::InvalidPadStiffness)?;
        require_non_negative(self.damping_nms_per_rad, EucError::InvalidPadDamping)?;
        Ok(())
    }
}

/// Rider inertial properties and asymmetric ankle/power-pad coupling.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct EucRiderCoupling {
    /// Rider body mass (`kg`, `> 0`).
    pub rider_mass_kg: f64,
    /// Distance from pedal pivot to rider center of mass (`m`, `> 0`).
    pub rider_com_height_m: f64,
    /// Rider moment of inertia about the rider center of mass (`kg·m²`, `> 0`).
    pub rider_inertia_kg_m2: f64,
    /// Linearized ankle stiffness between chassis and rider (`N·m/rad`, `>= 0`).
    pub ankle_stiffness_nm_per_rad: f64,
    /// Linearized ankle damping between chassis and rider (`N·m·s/rad`, `>= 0`).
    pub ankle_damping_nms_per_rad: f64,
    /// Asymmetric forward/shin acceleration pad (`psi - phi > dead_zone_rad`).
    pub accel_pad: PowerPadSide,
    /// Asymmetric rear/calf braking pad (`phi - psi > dead_zone_rad`).
    pub brake_pad: PowerPadSide,
}

impl EucRiderCoupling {
    /// Construct and validate [`EucRiderCoupling`].
    ///
    /// # Errors
    ///
    /// Returns [`EucError`] if any inertial, stiffness, damping, or pad parameter is invalid.
    pub fn try_new(
        rider_mass_kg: f64,
        rider_com_height_m: f64,
        rider_inertia_kg_m2: f64,
        ankle_stiffness_nm_per_rad: f64,
        ankle_damping_nms_per_rad: f64,
        accel_pad: PowerPadSide,
        brake_pad: PowerPadSide,
    ) -> Result<Self, EucError> {
        let coupling = Self {
            rider_mass_kg,
            rider_com_height_m,
            rider_inertia_kg_m2,
            ankle_stiffness_nm_per_rad,
            ankle_damping_nms_per_rad,
            accel_pad,
            brake_pad,
        };
        coupling.validate()?;
        Ok(coupling)
    }

    /// Representative synthetic exploration rider and asymmetric power-pad coupling.
    #[must_use]
    pub const fn synthetic_default() -> Self {
        Self {
            rider_mass_kg: 75.0,
            rider_com_height_m: 0.95,
            rider_inertia_kg_m2: 10.0,
            ankle_stiffness_nm_per_rad: 60.0,
            ankle_damping_nms_per_rad: 8.0,
            accel_pad: PowerPadSide {
                dead_zone_rad: 0.05,
                stiffness_nm_per_rad: 320.0,
                damping_nms_per_rad: 16.0,
            },
            brake_pad: PowerPadSide {
                dead_zone_rad: 0.07,
                stiffness_nm_per_rad: 480.0,
                damping_nms_per_rad: 22.0,
            },
        }
    }

    /// Validate all rider inertial, ankle, and power-pad parameters.
    ///
    /// # Errors
    ///
    /// Returns [`EucError`] if any parameter is out of range or non-finite.
    pub fn validate(&self) -> Result<(), EucError> {
        require_positive(self.rider_mass_kg, EucError::InvalidRiderMass)?;
        require_positive(self.rider_com_height_m, EucError::InvalidRiderHeight)?;
        require_positive(self.rider_inertia_kg_m2, EucError::InvalidRiderInertia)?;
        require_non_negative(
            self.ankle_stiffness_nm_per_rad,
            EucError::InvalidAnkleStiffness,
        )?;
        require_non_negative(
            self.ankle_damping_nms_per_rad,
            EucError::InvalidAnkleDamping,
        )?;
        self.accel_pad.validate()?;
        self.brake_pad.validate()?;
        Ok(())
    }
}

impl Default for EucRiderCoupling {
    fn default() -> Self {
        Self::synthetic_default()
    }
}

/// Road slope, rolling resistance, and aerodynamic environment parameters.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RoadEnvironment {
    /// Road slope `tan(alpha)` (`|grade| <= 1.0`).
    pub grade: f64,
    /// Dimensionless rolling resistance coefficient (`>= 0.0`).
    pub c_rr: f64,
    /// Ambient air density (`kg/m³`, standard `1.225`).
    pub air_density_kg_m3: f64,
    /// Aerodynamic drag area `Cd * A` (`m²`, `>= 0.0`).
    pub cda_m2: f64,
    /// Headwind speed along the road (`m/s`, positive opposes `+s` travel).
    pub headwind_mps: f64,
    /// Smoothness velocity scale for `tanh(s_dot / v_reg)` rolling friction (`m/s`, `> 0.0`).
    pub rolling_regularization_mps: f64,
}

impl RoadEnvironment {
    /// Construct and validate a [`RoadEnvironment`].
    ///
    /// # Errors
    ///
    /// Returns [`EucError`] if any environmental parameter is out of bounds or non-finite.
    pub fn try_new(
        grade: f64,
        c_rr: f64,
        air_density_kg_m3: f64,
        cda_m2: f64,
        headwind_mps: f64,
        rolling_regularization_mps: f64,
    ) -> Result<Self, EucError> {
        let env = Self {
            grade,
            c_rr,
            air_density_kg_m3,
            cda_m2,
            headwind_mps,
            rolling_regularization_mps,
        };
        env.validate()?;
        Ok(env)
    }

    /// Ideal level road with zero rolling resistance, zero drag area, and zero wind.
    #[must_use]
    pub const fn level_ideal() -> Self {
        Self {
            grade: 0.0,
            c_rr: 0.0,
            air_density_kg_m3: 1.225,
            cda_m2: 0.0,
            headwind_mps: 0.0,
            rolling_regularization_mps: 0.05,
        }
    }

    /// Validate all road grade, rolling resistance, and aerodynamic parameters.
    ///
    /// # Errors
    ///
    /// Returns [`EucError`] if any parameter is non-finite or outside its valid domain.
    pub fn validate(&self) -> Result<(), EucError> {
        if !self.grade.is_finite() || self.grade.abs() > 1.0 {
            return Err(EucError::InvalidRoadGrade);
        }
        require_non_negative(self.c_rr, EucError::InvalidRollingResistance)?;
        require_non_negative(self.air_density_kg_m3, EucError::InvalidAirDensity)?;
        require_non_negative(self.cda_m2, EucError::InvalidDragArea)?;
        require_finite(self.headwind_mps, EucError::InvalidHeadwind)?;
        require_positive(
            self.rolling_regularization_mps,
            EucError::InvalidRollingRegularization,
        )?;
        Ok(())
    }

    /// Road inclination angle `alpha = atan(grade)` in radians.
    #[must_use]
    pub fn slope_angle_rad(&self) -> f64 {
        self.grade.atan()
    }
}

impl Default for RoadEnvironment {
    fn default() -> Self {
        Self::level_ideal()
    }
}

/// Instantaneous generalized coordinates and velocities for [`EucPlant`].
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct EucState {
    /// Axle position along the road (`m`).
    pub s_m: f64,
    /// Chassis pitch angle (`rad`, nose-down positive).
    pub phi_rad: f64,
    /// Rider lean angle (`rad`, forward positive).
    pub psi_rad: f64,
    /// Axle speed along the road (`m/s`).
    pub s_dot_mps: f64,
    /// Chassis pitch angular velocity (`rad/s`).
    pub phi_dot_rad_s: f64,
    /// Rider lean angular velocity (`rad/s`).
    pub psi_dot_rad_s: f64,
}

impl EucState {
    /// Construct and validate a [`EucState`].
    ///
    /// # Errors
    ///
    /// Returns [`EucError::InvalidState`] if any coordinate or velocity is non-finite.
    pub fn try_new(
        s_m: f64,
        phi_rad: f64,
        psi_rad: f64,
        s_dot_mps: f64,
        phi_dot_rad_s: f64,
        psi_dot_rad_s: f64,
    ) -> Result<Self, EucError> {
        let state = Self {
            s_m,
            phi_rad,
            psi_rad,
            s_dot_mps,
            phi_dot_rad_s,
            psi_dot_rad_s,
        };
        state.validate()?;
        Ok(state)
    }

    /// Equilibrium-origin state with zero coordinates and zero velocities.
    #[must_use]
    pub const fn at_rest() -> Self {
        Self {
            s_m: 0.0,
            phi_rad: 0.0,
            psi_rad: 0.0,
            s_dot_mps: 0.0,
            phi_dot_rad_s: 0.0,
            psi_dot_rad_s: 0.0,
        }
    }

    /// Validate that every state component is finite.
    ///
    /// # Errors
    ///
    /// Returns [`EucError::InvalidState`] if any field is non-finite.
    pub fn validate(&self) -> Result<(), EucError> {
        if self.s_m.is_finite()
            && self.phi_rad.is_finite()
            && self.psi_rad.is_finite()
            && self.s_dot_mps.is_finite()
            && self.phi_dot_rad_s.is_finite()
            && self.psi_dot_rad_s.is_finite()
        {
            Ok(())
        } else {
            Err(EucError::InvalidState)
        }
    }

    fn advance_scaled(self, deriv: EucDerivatives, dt_s: f64) -> Self {
        Self {
            s_m: self.s_m + dt_s * deriv.s_dot_mps,
            phi_rad: self.phi_rad + dt_s * deriv.phi_dot_rad_s,
            psi_rad: self.psi_rad + dt_s * deriv.psi_dot_rad_s,
            s_dot_mps: self.s_dot_mps + dt_s * deriv.s_ddot_mps2,
            phi_dot_rad_s: self.phi_dot_rad_s + dt_s * deriv.phi_ddot_rad_s2,
            psi_dot_rad_s: self.psi_dot_rad_s + dt_s * deriv.psi_ddot_rad_s2,
        }
    }
}

/// Time derivatives of [`EucState`] produced by [`EucPlant::derivatives`].
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct EucDerivatives {
    /// Axle velocity along the road (`m/s`).
    pub s_dot_mps: f64,
    /// Chassis pitch angular velocity (`rad/s`).
    pub phi_dot_rad_s: f64,
    /// Rider lean angular velocity (`rad/s`).
    pub psi_dot_rad_s: f64,
    /// Axle linear acceleration along the road (`m/s²`).
    pub s_ddot_mps2: f64,
    /// Chassis pitch angular acceleration (`rad/s²`).
    pub phi_ddot_rad_s2: f64,
    /// Rider lean angular acceleration (`rad/s²`).
    pub psi_ddot_rad_s2: f64,
}

/// Mechanical energy breakdown at a state in [`RoadEnvironment`].
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct EucEnergy {
    /// Total translational and rotational kinetic energy `T` (`J`).
    pub kinetic_j: f64,
    /// Gravitational potential energy `V_g` (`J`).
    pub gravity_potential_j: f64,
    /// Elastic potential energy stored in ankle and power pads `V_k` (`J`).
    pub elastic_potential_j: f64,
    /// Combined potential energy `V_g + V_k` (`J`).
    pub potential_j: f64,
    /// Total mechanical energy `T + V_g + V_k` (`J`).
    pub total_j: f64,
}

/// Instantaneous mechanical power balance terms (`dE/dt = net_power_w`).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct EucPowerBalance {
    /// Mechanical power delivered by the motor across axle and chassis (`W`).
    pub motor_power_w: f64,
    /// Mechanical power delivered by voluntary rider ankle torque (`W`).
    pub rider_power_w: f64,
    /// Power dissipated in ankle and unilateral power-pad dampers (`W`, `>= 0`).
    pub damping_power_w: f64,
    /// Power dissipated by rolling resistance (`W`, `>= 0`).
    pub rolling_power_w: f64,
    /// Power removed by aerodynamic drag (`W`, may be negative in a strong tailwind).
    pub aero_power_w: f64,
    /// Net instantaneous rate of mechanical energy change (`W`).
    pub net_power_w: f64,
}

/// Decomposed longitudinal resistive forces and apparent grade at a state.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ExternalLoads {
    /// Longitudinal gravity resistance `m_total * g * sin(alpha)` (`N`, positive uphill).
    pub gravity_force_n: f64,
    /// Rolling resistance opposing `+s` travel (`N`, `-F_roll`).
    pub rolling_force_n: f64,
    /// Aerodynamic drag opposing `+s` travel (`N`, `-F_aero`).
    pub aero_force_n: f64,
    /// Sum of gravity, rolling, and aerodynamic resistance (`N`).
    pub total_resistance_n: f64,
    /// True geometric road grade `env.grade`.
    pub true_grade: f64,
    /// Apparent grade inferred from total longitudinal load `total_resistance_n / (m_total * g)`.
    pub apparent_grade_from_load: f64,
}

/// Unilateral ankle and power-pad contact state and coupling torques.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct PadContactStatus {
    /// `true` when the forward acceleration pad is transmitting positive contact torque.
    pub accel_active: bool,
    /// `true` when the rear braking pad is transmitting positive contact torque.
    pub brake_active: bool,
    /// Forward penetration past `accel_pad.dead_zone_rad` (`rad`, `>= 0`).
    pub accel_penetration_rad: f64,
    /// Rearward penetration past `brake_pad.dead_zone_rad` (`rad`, `>= 0`).
    pub brake_penetration_rad: f64,
    /// Magnitude of unilateral acceleration-pad contact torque (`N·m`, `>= 0`).
    pub accel_torque_nm: f64,
    /// Magnitude of unilateral braking-pad contact torque (`N·m`, `>= 0`).
    pub brake_torque_nm: f64,
    /// Passive linear ankle spring-damper torque (`N·m`).
    pub ankle_torque_nm: f64,
    /// Net coupling torque acting as `+tau` on `phi` and `-tau` on `psi` (`N·m`).
    pub net_coupling_torque_nm: f64,
}

/// Coupled 2D Lagrangian EUC plant combining [`EucChassis`] and [`EucRiderCoupling`].
///
/// This is a **synthetic exploration model** and does not represent a
/// qualified hardware model.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct EucPlant {
    chassis: EucChassis,
    coupling: EucRiderCoupling,
}

impl EucPlant {
    /// Construct and validate an [`EucPlant`] from chassis and rider coupling parameters.
    ///
    /// # Errors
    ///
    /// Returns [`EucError`] if either `chassis` or `coupling` fails validation.
    pub fn try_new(chassis: EucChassis, coupling: EucRiderCoupling) -> Result<Self, EucError> {
        chassis.validate()?;
        coupling.validate()?;
        Ok(Self { chassis, coupling })
    }

    /// Construct the default synthetic 18-inch exploration EUC plant.
    #[must_use]
    pub const fn synthetic_18in_exploration() -> Self {
        Self {
            chassis: EucChassis::synthetic_18in(),
            coupling: EucRiderCoupling::synthetic_default(),
        }
    }

    /// Borrow the chassis geometry and inertia parameters.
    #[must_use]
    pub const fn chassis(&self) -> &EucChassis {
        &self.chassis
    }

    /// Borrow the rider inertia and power-pad coupling parameters.
    #[must_use]
    pub const fn coupling(&self) -> &EucRiderCoupling {
        &self.coupling
    }

    /// Total combined wheel, chassis, and rider mass (`kg`).
    #[must_use]
    pub const fn total_mass_kg(&self) -> f64 {
        self.chassis.wheel_mass_kg + self.chassis.chassis_mass_kg + self.coupling.rider_mass_kg
    }

    /// Evaluate the unilateral ankle and asymmetric power-pad contact status at `state`.
    #[must_use]
    pub fn pad_contact(&self, state: EucState) -> PadContactStatus {
        let delta = state.psi_rad - state.phi_rad;
        let delta_dot = state.psi_dot_rad_s - state.phi_dot_rad_s;

        let ankle_torque_nm = self.coupling.ankle_stiffness_nm_per_rad * delta
            + self.coupling.ankle_damping_nms_per_rad * delta_dot;

        let accel_penetration_rad = (delta - self.coupling.accel_pad.dead_zone_rad).max(0.0);
        let accel_torque_nm = if accel_penetration_rad > 0.0 {
            let raw = self.coupling.accel_pad.stiffness_nm_per_rad * accel_penetration_rad
                + self.coupling.accel_pad.damping_nms_per_rad * delta_dot;
            raw.max(0.0)
        } else {
            0.0
        };

        let brake_penetration_rad = (-delta - self.coupling.brake_pad.dead_zone_rad).max(0.0);
        let brake_torque_nm = if brake_penetration_rad > 0.0 {
            let raw = self.coupling.brake_pad.stiffness_nm_per_rad * brake_penetration_rad
                - self.coupling.brake_pad.damping_nms_per_rad * delta_dot;
            raw.max(0.0)
        } else {
            0.0
        };

        let net_coupling_torque_nm = ankle_torque_nm + accel_torque_nm - brake_torque_nm;
        PadContactStatus {
            accel_active: accel_penetration_rad > 0.0 && accel_torque_nm > 0.0,
            brake_active: brake_penetration_rad > 0.0 && brake_torque_nm > 0.0,
            accel_penetration_rad,
            brake_penetration_rad,
            accel_torque_nm,
            brake_torque_nm,
            ankle_torque_nm,
            net_coupling_torque_nm,
        }
    }

    /// Evaluate the decomposed road gravity, rolling, and aerodynamic resistance loads.
    #[must_use]
    pub fn external_loads(&self, state: EucState, env: &RoadEnvironment) -> ExternalLoads {
        let m_total = self.total_mass_kg();
        let alpha = env.slope_angle_rad();
        let (sin_alpha, cos_alpha) = alpha.sin_cos();

        let (f_roll, f_aero) = self.road_forces(state.s_dot_mps, cos_alpha, env);
        let gravity_force_n = m_total * GRAVITY_MPS2 * sin_alpha;
        let rolling_force_n = -f_roll;
        let aero_force_n = -f_aero;
        let total_resistance_n = gravity_force_n + rolling_force_n + aero_force_n;
        let apparent_grade_from_load = total_resistance_n / (m_total * GRAVITY_MPS2);

        ExternalLoads {
            gravity_force_n,
            rolling_force_n,
            aero_force_n,
            total_resistance_n,
            true_grade: env.grade,
            apparent_grade_from_load,
        }
    }

    /// Compute the exact coupled 3-DOF time derivatives `[s_dot, phi_dot, psi_dot, s_ddot, phi_ddot, psi_ddot]`.
    ///
    /// # Errors
    ///
    /// Returns [`EucError`] if `state`, `env`, or applied torques are invalid,
    /// if the 3x3 inertia matrix is singular, or if any output acceleration is non-finite.
    pub fn derivatives(
        &self,
        state: EucState,
        motor_torque_nm: f64,
        rider_torque_nm: f64,
        env: &RoadEnvironment,
    ) -> Result<EucDerivatives, EucError> {
        state.validate()?;
        env.validate()?;
        require_finite(motor_torque_nm, EucError::InvalidInputTorque)?;
        require_finite(rider_torque_nm, EucError::InvalidInputTorque)?;

        let geom = self.kinematics(state.phi_rad, state.psi_rad);
        let mass_matrix = self.mass_matrix(&geom);

        let phi_dot = state.phi_dot_rad_s;
        let psi_dot = state.psi_dot_rad_s;
        let rider_lever = self.coupling.rider_mass_kg * self.coupling.rider_com_height_m;

        let coriolis = [
            -(self.chassis.chassis_mass_kg * geom.chassis_u
                + self.coupling.rider_mass_kg * geom.pedal_u)
                * phi_dot
                * phi_dot
                - rider_lever * geom.sin_psi * psi_dot * psi_dot,
            rider_lever * geom.kappa_prime * psi_dot * psi_dot,
            -rider_lever * geom.kappa_prime * phi_dot * phi_dot,
        ];

        let alpha = env.slope_angle_rad();
        let (sin_alpha, cos_alpha) = alpha.sin_cos();
        let m_total = self.total_mass_kg();
        let grav_grad = [
            m_total * GRAVITY_MPS2 * sin_alpha,
            self.chassis.chassis_mass_kg
                * GRAVITY_MPS2
                * (geom.chassis_w * sin_alpha - geom.chassis_u * cos_alpha)
                + self.coupling.rider_mass_kg
                    * GRAVITY_MPS2
                    * (geom.pedal_w * sin_alpha - geom.pedal_u * cos_alpha),
            -rider_lever * GRAVITY_MPS2 * (state.psi_rad - alpha).sin(),
        ];

        let (f_roll, f_aero) = self.road_forces(state.s_dot_mps, cos_alpha, env);
        let coupling = self.pad_contact(state).net_coupling_torque_nm;

        let gen_force_s = motor_torque_nm / self.chassis.wheel_radius_m + f_roll + f_aero;
        let gen_force_phi = -motor_torque_nm - rider_torque_nm + coupling;
        let gen_force_psi = rider_torque_nm - coupling;

        let rhs = [
            gen_force_s - coriolis[0] - grav_grad[0],
            gen_force_phi - coriolis[1] - grav_grad[1],
            gen_force_psi - coriolis[2] - grav_grad[2],
        ];
        let qdd = solve_3x3(mass_matrix, rhs)?;

        Ok(EucDerivatives {
            s_dot_mps: state.s_dot_mps,
            phi_dot_rad_s: state.phi_dot_rad_s,
            psi_dot_rad_s: state.psi_dot_rad_s,
            s_ddot_mps2: qdd[0],
            phi_ddot_rad_s2: qdd[1],
            psi_ddot_rad_s2: qdd[2],
        })
    }

    /// Advance `state` by one classical fourth-order Runge–Kutta step of `dt_s` seconds.
    ///
    /// # Errors
    ///
    /// Returns [`EucError::InvalidTimeStep`] if `dt_s` is non-finite or `<= 0.0`,
    /// or propagates any [`EucError`] from derivative evaluations or non-finite updates.
    pub fn step_rk4(
        &self,
        state: EucState,
        dt_s: f64,
        motor_torque_nm: f64,
        rider_torque_nm: f64,
        env: &RoadEnvironment,
    ) -> Result<EucState, EucError> {
        require_positive(dt_s, EucError::InvalidTimeStep)?;

        let k1 = self.derivatives(state, motor_torque_nm, rider_torque_nm, env)?;
        let k2 = self.derivatives(
            state.advance_scaled(k1, 0.5 * dt_s),
            motor_torque_nm,
            rider_torque_nm,
            env,
        )?;
        let k3 = self.derivatives(
            state.advance_scaled(k2, 0.5 * dt_s),
            motor_torque_nm,
            rider_torque_nm,
            env,
        )?;
        let k4 = self.derivatives(
            state.advance_scaled(k3, dt_s),
            motor_torque_nm,
            rider_torque_nm,
            env,
        )?;

        let sixth_dt = dt_s / 6.0;
        let next = EucState {
            s_m: state.s_m
                + sixth_dt
                    * (k1.s_dot_mps + 2.0 * k2.s_dot_mps + 2.0 * k3.s_dot_mps + k4.s_dot_mps),
            phi_rad: state.phi_rad
                + sixth_dt
                    * (k1.phi_dot_rad_s
                        + 2.0 * k2.phi_dot_rad_s
                        + 2.0 * k3.phi_dot_rad_s
                        + k4.phi_dot_rad_s),
            psi_rad: state.psi_rad
                + sixth_dt
                    * (k1.psi_dot_rad_s
                        + 2.0 * k2.psi_dot_rad_s
                        + 2.0 * k3.psi_dot_rad_s
                        + k4.psi_dot_rad_s),
            s_dot_mps: state.s_dot_mps
                + sixth_dt
                    * (k1.s_ddot_mps2
                        + 2.0 * k2.s_ddot_mps2
                        + 2.0 * k3.s_ddot_mps2
                        + k4.s_ddot_mps2),
            phi_dot_rad_s: state.phi_dot_rad_s
                + sixth_dt
                    * (k1.phi_ddot_rad_s2
                        + 2.0 * k2.phi_ddot_rad_s2
                        + 2.0 * k3.phi_ddot_rad_s2
                        + k4.phi_ddot_rad_s2),
            psi_dot_rad_s: state.psi_dot_rad_s
                + sixth_dt
                    * (k1.psi_ddot_rad_s2
                        + 2.0 * k2.psi_ddot_rad_s2
                        + 2.0 * k3.psi_ddot_rad_s2
                        + k4.psi_ddot_rad_s2),
        };
        next.validate().map_err(|_| EucError::NonFiniteOutput)?;
        Ok(next)
    }

    /// Compute total kinetic, gravitational, and elastic energy at `state`.
    #[must_use]
    pub fn energy(&self, state: EucState, env: &RoadEnvironment) -> EucEnergy {
        let geom = self.kinematics(state.phi_rad, state.psi_rad);
        let mass_matrix = self.mass_matrix(&geom);
        let qd = [state.s_dot_mps, state.phi_dot_rad_s, state.psi_dot_rad_s];

        let mut twice_kinetic = 0.0;
        for (i, row) in mass_matrix.iter().enumerate() {
            let mut row_dot = 0.0;
            for (j, entry) in row.iter().enumerate() {
                row_dot += entry * qd[j];
            }
            twice_kinetic += qd[i] * row_dot;
        }
        let kinetic_j = 0.5 * twice_kinetic;

        let alpha = env.slope_angle_rad();
        let (sin_alpha, cos_alpha) = alpha.sin_cos();

        let h_wheel = state.s_m * sin_alpha;
        let h_chassis = (state.s_m + geom.chassis_u) * sin_alpha + geom.chassis_w * cos_alpha;
        let h_rider = (state.s_m + geom.pedal_u + self.coupling.rider_com_height_m * geom.sin_psi)
            * sin_alpha
            + (geom.pedal_w + self.coupling.rider_com_height_m * geom.cos_psi) * cos_alpha;

        let gravity_potential_j = GRAVITY_MPS2
            * (self.chassis.wheel_mass_kg * h_wheel
                + self.chassis.chassis_mass_kg * h_chassis
                + self.coupling.rider_mass_kg * h_rider);

        let delta = state.psi_rad - state.phi_rad;
        let accel_pen = (delta - self.coupling.accel_pad.dead_zone_rad).max(0.0);
        let brake_pen = (-delta - self.coupling.brake_pad.dead_zone_rad).max(0.0);
        let elastic_potential_j = 0.5
            * (self.coupling.ankle_stiffness_nm_per_rad * delta * delta
                + self.coupling.accel_pad.stiffness_nm_per_rad * accel_pen * accel_pen
                + self.coupling.brake_pad.stiffness_nm_per_rad * brake_pen * brake_pen);

        let potential_j = gravity_potential_j + elastic_potential_j;
        let total_j = kinetic_j + potential_j;

        EucEnergy {
            kinetic_j,
            gravity_potential_j,
            elastic_potential_j,
            potential_j,
            total_j,
        }
    }

    /// Compute exact instantaneous mechanical input and dissipation power terms.
    #[must_use]
    pub fn power_balance(
        &self,
        state: EucState,
        motor_torque_nm: f64,
        rider_torque_nm: f64,
        env: &RoadEnvironment,
    ) -> EucPowerBalance {
        let rotor_rate = state.s_dot_mps / self.chassis.wheel_radius_m - state.phi_dot_rad_s;
        let delta_dot = state.psi_dot_rad_s - state.phi_dot_rad_s;

        let motor_power_w = motor_torque_nm * rotor_rate;
        let rider_power_w = rider_torque_nm * delta_dot;

        let pad = self.pad_contact(state);
        let ankle_damping_w = self.coupling.ankle_damping_nms_per_rad * delta_dot * delta_dot;
        let accel_damping_w = if pad.accel_penetration_rad > 0.0 {
            let spring = self.coupling.accel_pad.stiffness_nm_per_rad * pad.accel_penetration_rad;
            (pad.accel_torque_nm - spring) * delta_dot
        } else {
            0.0
        };
        let brake_damping_w = if pad.brake_penetration_rad > 0.0 {
            let spring = self.coupling.brake_pad.stiffness_nm_per_rad * pad.brake_penetration_rad;
            (pad.brake_torque_nm - spring) * (-delta_dot)
        } else {
            0.0
        };
        let damping_power_w = ankle_damping_w + accel_damping_w + brake_damping_w;

        let cos_alpha = env.slope_angle_rad().cos();
        let (f_roll, f_aero) = self.road_forces(state.s_dot_mps, cos_alpha, env);
        let rolling_power_w = -f_roll * state.s_dot_mps;
        let aero_power_w = -f_aero * state.s_dot_mps;
        let net_power_w =
            motor_power_w + rider_power_w - damping_power_w - rolling_power_w - aero_power_w;

        EucPowerBalance {
            motor_power_w,
            rider_power_w,
            damping_power_w,
            rolling_power_w,
            aero_power_w,
            net_power_w,
        }
    }

    fn road_forces(&self, s_dot_mps: f64, cos_alpha: f64, env: &RoadEnvironment) -> (f64, f64) {
        let normal_force = self.total_mass_kg() * GRAVITY_MPS2 * cos_alpha;
        let f_roll = -env.c_rr * normal_force * (s_dot_mps / env.rolling_regularization_mps).tanh();
        let relative_air_speed = s_dot_mps + env.headwind_mps;
        let f_aero = -0.5
            * env.air_density_kg_m3
            * env.cda_m2
            * relative_air_speed
            * relative_air_speed.abs();
        (f_roll, f_aero)
    }

    fn kinematics(&self, phi_rad: f64, psi_rad: f64) -> FrameKinematics {
        let (sin_phi, cos_phi) = phi_rad.sin_cos();
        let (sin_psi, cos_psi) = psi_rad.sin_cos();
        let delta = psi_rad - phi_rad;
        let (sin_delta, cos_delta) = delta.sin_cos();

        let chassis_u =
            self.chassis.chassis_com_x_m * cos_phi + self.chassis.chassis_com_z_m * sin_phi;
        let chassis_w =
            -self.chassis.chassis_com_x_m * sin_phi + self.chassis.chassis_com_z_m * cos_phi;
        let pedal_u =
            self.chassis.pedal_offset_x_m * cos_phi + self.chassis.pedal_offset_z_m * sin_phi;
        let pedal_w =
            -self.chassis.pedal_offset_x_m * sin_phi + self.chassis.pedal_offset_z_m * cos_phi;

        let kappa =
            self.chassis.pedal_offset_x_m * sin_delta + self.chassis.pedal_offset_z_m * cos_delta;
        let kappa_prime =
            self.chassis.pedal_offset_x_m * cos_delta - self.chassis.pedal_offset_z_m * sin_delta;

        FrameKinematics {
            sin_psi,
            cos_psi,
            chassis_u,
            chassis_w,
            pedal_u,
            pedal_w,
            kappa,
            kappa_prime,
        }
    }

    fn mass_matrix(&self, geom: &FrameKinematics) -> [[f64; 3]; 3] {
        let r = self.chassis.wheel_radius_m;
        let m_c = self.chassis.chassis_mass_kg;
        let m_r = self.coupling.rider_mass_kg;
        let l_r = self.coupling.rider_com_height_m;

        let r_chassis_sq = self.chassis.chassis_com_x_m * self.chassis.chassis_com_x_m
            + self.chassis.chassis_com_z_m * self.chassis.chassis_com_z_m;
        let r_pedal_sq = self.chassis.pedal_offset_x_m * self.chassis.pedal_offset_x_m
            + self.chassis.pedal_offset_z_m * self.chassis.pedal_offset_z_m;

        let m00 =
            self.chassis.wheel_mass_kg + self.chassis.wheel_inertia_kg_m2 / (r * r) + m_c + m_r;
        let m01 = m_c * geom.chassis_w + m_r * geom.pedal_w;
        let m02 = m_r * l_r * geom.cos_psi;
        let m11 = self.chassis.chassis_inertia_kg_m2 + m_c * r_chassis_sq + m_r * r_pedal_sq;
        let m12 = m_r * l_r * geom.kappa;
        let m22 = self.coupling.rider_inertia_kg_m2 + m_r * l_r * l_r;

        [[m00, m01, m02], [m01, m11, m12], [m02, m12, m22]]
    }
}

struct FrameKinematics {
    sin_psi: f64,
    cos_psi: f64,
    chassis_u: f64,
    chassis_w: f64,
    pedal_u: f64,
    pedal_w: f64,
    kappa: f64,
    kappa_prime: f64,
}

fn solve_3x3(mut matrix: [[f64; 3]; 3], mut rhs: [f64; 3]) -> Result<[f64; 3], EucError> {
    for col in 0..3 {
        let mut pivot_row = col;
        let mut pivot_abs = matrix[col][col].abs();
        for (row_idx, row) in matrix.iter().enumerate().skip(col + 1) {
            let candidate = row[col].abs();
            if candidate > pivot_abs {
                pivot_abs = candidate;
                pivot_row = row_idx;
            }
        }
        if !pivot_abs.is_finite() || pivot_abs <= SINGULAR_PIVOT_EPS {
            return Err(EucError::SingularMassMatrix);
        }
        if pivot_row != col {
            matrix.swap(col, pivot_row);
            rhs.swap(col, pivot_row);
        }

        let pivot_vals = matrix[col];
        let inv_pivot = 1.0 / pivot_vals[col];
        for row in (col + 1)..3 {
            let factor = matrix[row][col] * inv_pivot;
            matrix[row][col] = 0.0;
            for (dst, src) in matrix[row][(col + 1)..]
                .iter_mut()
                .zip(&pivot_vals[(col + 1)..])
            {
                *dst -= factor * *src;
            }
            rhs[row] -= factor * rhs[col];
        }
    }

    let x2 = rhs[2] / matrix[2][2];
    let x1 = (rhs[1] - matrix[1][2] * x2) / matrix[1][1];
    let x0 = (rhs[0] - matrix[0][1] * x1 - matrix[0][2] * x2) / matrix[0][0];
    if x0.is_finite() && x1.is_finite() && x2.is_finite() {
        Ok([x0, x1, x2])
    } else {
        Err(EucError::NonFiniteOutput)
    }
}
