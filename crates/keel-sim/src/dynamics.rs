//! Coupled rigid-body dynamics, energetics, and sensor projection for [`Plant`].

use core::error::Error;
use core::fmt;

use vescpkg_rs_units::mechanics::{
    Acceleration, Angle, AngularAcceleration, AngularVelocity, Curvature, Energy, Force, Power,
    Speed, Torque,
};

use crate::state::{AppliedLoads, AxleObservation, PlantState, Response, StateDerivative};
use crate::terrain::TrackSample;
use crate::vehicle::{BoardMechanics, GRAVITY, Plant, RiderMechanics};

/// Failure returned when evaluating plant dynamics or projecting observations.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PhysicsError {
    /// Track curvature creates a rolling-surface cusp at this wheel radius.
    CurvatureCusp,
    /// Coupled translation-lean mass matrix is singular or non-positive.
    SingularMassMatrix,
    /// Dynamics evaluation or projection produced a non-finite quantity.
    NonFiniteOutput,
}

impl fmt::Display for PhysicsError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::CurvatureCusp => {
                f.write_str("track curvature creates a rolling-surface cusp at this wheel radius")
            }
            Self::SingularMassMatrix => {
                f.write_str("coupled translation-lean mass matrix is singular or non-positive")
            }
            Self::NonFiniteOutput => {
                f.write_str("dynamics evaluation produced a non-finite quantity")
            }
        }
    }
}

impl Error for PhysicsError {}

impl Plant {
    /// Solve the coupled translation, deck pitch, and rider lean equations at
    /// `state` under `loads`.
    ///
    /// # Errors
    ///
    /// Returns [`PhysicsError::CurvatureCusp`] when the wheel contact offset
    /// degenerates at a sharp dip, [`PhysicsError::SingularMassMatrix`] when
    /// the coupled inertia matrix is non-positive or non-finite, or
    /// [`PhysicsError::NonFiniteOutput`] when any resulting acceleration or
    /// contact force is non-finite.
    pub fn evaluate(
        self,
        state: PlantState,
        loads: AppliedLoads,
    ) -> Result<Response, PhysicsError> {
        let board = self.board();
        let track = self.terrain().sample(state.position());
        // The wheel contact point traces the normal offset of the axle path.
        // At a cusp that offset no longer defines a rolling surface.
        if 1.0 + board.radius() * track.curvature() <= 0.0 {
            return Err(PhysicsError::CurvatureCusp);
        }

        let normal_accel = centripetal_normal_accel(track.curvature(), state.speed());
        let joint_torque = net_ankle_torque(self.rider(), state, loads);
        let wheel_drive_force = loads.motor() / board.radius();
        let (axle_accel, rider_accel) = solve_coupled_accelerations(
            self,
            state,
            track,
            wheel_drive_force + loads.force(),
            joint_torque,
            normal_accel,
        )?;
        let deck_accel = (-loads.motor() - joint_torque) / board.deck_inertia();
        let (friction, normal) = contact_forces(
            self,
            state,
            track,
            wheel_drive_force,
            normal_accel,
            axle_accel,
            rider_accel,
        );

        Response::try_new(axle_accel, deck_accel, rider_accel, friction, normal)
            .ok_or(PhysicsError::NonFiniteOutput)
    }

    /// Compute the first-order state time derivative at `state` under `loads`.
    ///
    /// # Errors
    ///
    /// Propagates any [`PhysicsError`] returned by [`Plant::evaluate`].
    pub fn derivative(
        self,
        state: PlantState,
        loads: AppliedLoads,
    ) -> Result<StateDerivative, PhysicsError> {
        let response = self.evaluate(state, loads)?;
        Ok(StateDerivative::new(
            state.speed(),
            response.axle(),
            state.deck_rate(),
            response.deck(),
            state.rider_rate(),
            response.rider(),
        ))
    }

    /// Project axle accelerations and rates into board-mounted sensor axes.
    ///
    /// Unknown grade, rider motion, and external forces stay private to the
    /// plant. The sensor is coincident with the axle.
    ///
    /// # Errors
    ///
    /// Propagates [`PhysicsError::CurvatureCusp`] or
    /// [`PhysicsError::SingularMassMatrix`] from [`Plant::evaluate`], or
    /// returns [`PhysicsError::NonFiniteOutput`] when any projected channel is
    /// non-finite.
    pub fn observe(
        self,
        state: PlantState,
        loads: AppliedLoads,
    ) -> Result<AxleObservation, PhysicsError> {
        let response = self.evaluate(state, loads)?;
        let track = self.terrain().sample(state.position());
        let normal_accel = centripetal_normal_accel(track.curvature(), state.speed());
        let (forward, up) = project_specific_force_to_deck(
            response.axle(),
            normal_accel,
            track.angle(),
            state.deck(),
        );
        let rotor_rate = rotor_angular_velocity(self.board(), state);

        AxleObservation::try_new(forward, up, state.deck_rate(), rotor_rate)
            .ok_or(PhysicsError::NonFiniteOutput)
    }

    /// Total mechanical energy at `state`.
    ///
    /// Constructs the rider velocity in world coordinates independently of the
    /// mass matrix used by [`Plant::evaluate`].
    #[must_use]
    pub fn energy(self, state: PlantState) -> Energy {
        let board = self.board();
        let rider = self.rider();
        let track = self.terrain().sample(state.position());
        let (horizontal_speed, vertical_speed) = world_rider_velocity(rider, state, track);

        let axle_speed_mps = state.speed().as_meters_per_second();
        let horizontal_mps = horizontal_speed.as_meters_per_second();
        let vertical_mps = vertical_speed.as_meters_per_second();
        let rider_rate_rad_s = state.rider_rate().as_radians_per_second();
        let deck_rate_rad_s = state.deck_rate().as_radians_per_second();
        let wheel_spin_rad_s = (state.speed() / board.radius()).as_radians_per_second();
        let ankle_deflection_rad = (state.rider() - state.deck()).as_radians();

        let twice_kinetic_joules = board.mass().as_kilograms() * axle_speed_mps.powi(2)
            + rider.mass().as_kilograms()
                * (horizontal_mps * horizontal_mps + vertical_mps * vertical_mps)
            + rider.inertia().as_kilogram_meters_squared() * rider_rate_rad_s.powi(2)
            + board.wheel_inertia().as_kilogram_meters_squared() * wheel_spin_rad_s.powi(2)
            + board.deck_inertia().as_kilogram_meters_squared() * deck_rate_rad_s.powi(2);

        let twice_spring_potential_joules =
            rider.stiffness().as_newton_meters_per_radian() * ankle_deflection_rad.powi(2);
        let gravity_potential_joules = GRAVITY.as_meters_per_second_squared()
            * (self.total_mass().as_kilograms() * track.elevation().as_meters()
                + rider.lever_arm_kg_m() * state.rider().cos());

        Energy::from_joules(
            0.5 * twice_kinetic_joules
                + 0.5 * twice_spring_potential_joules
                + gravity_potential_joules,
        )
    }

    /// Net mechanical power entering the system under `loads`.
    #[must_use]
    pub fn power(self, state: PlantState, loads: AppliedLoads) -> Power {
        let rotor_rate = rotor_angular_velocity(self.board(), state);
        let relative_ankle_rate = state.rider_rate() - state.deck_rate();
        let damping_torque = self.rider().damping() * relative_ankle_rate;

        loads.motor() * rotor_rate
            + loads.force() * state.speed()
            + loads.ankle() * relative_ankle_rate
            - damping_torque * relative_ankle_rate
    }
}

pub(crate) fn net_ankle_torque(
    rider: RiderMechanics,
    state: PlantState,
    loads: AppliedLoads,
) -> Torque {
    let relative_ankle_angle = state.rider() - state.deck();
    let relative_ankle_rate = state.rider_rate() - state.deck_rate();
    loads.ankle() - rider.stiffness() * relative_ankle_angle - rider.damping() * relative_ankle_rate
}

pub(crate) fn centripetal_normal_accel(curvature: Curvature, speed: Speed) -> Acceleration {
    let speed_mps = speed.as_meters_per_second();
    Acceleration::from_meters_per_second_squared(curvature.as_per_meter() * speed_mps.powi(2))
}

fn solve_coupled_accelerations(
    plant: Plant,
    state: PlantState,
    track: TrackSample,
    tangential_drive_force: Force,
    joint_torque: Torque,
    normal_accel: Acceleration,
) -> Result<(Acceleration, AngularAcceleration), PhysicsError> {
    let rider = plant.rider();
    let (lean_on_track_sin, lean_on_track_cos) = (state.rider() + track.angle()).sin_cos();

    let total_translating_mass = plant.effective_translating_mass();
    let rider_lever_arm = rider.lever_arm_kg_m();
    let rider_inertia_about_axle = rider.inertia_about_axle().as_kilogram_meters_squared();
    let coupling_term = rider_lever_arm * lean_on_track_cos;
    let mass_matrix_det = total_translating_mass.as_kilograms() * rider_inertia_about_axle
        - coupling_term * coupling_term;
    if !mass_matrix_det.is_finite() || mass_matrix_det <= 0.0 {
        return Err(PhysicsError::SingularMassMatrix);
    }

    let rider_rate_rad_s = state.rider_rate().as_radians_per_second();
    let gravity_along_track = plant.total_mass() * GRAVITY * track.angle().sin();
    let centrifugal_tangential_force =
        Force::from_newtons(rider_lever_arm * lean_on_track_sin * rider_rate_rad_s.powi(2));
    let generalized_force =
        (tangential_drive_force - gravity_along_track + centrifugal_tangential_force).as_newtons();

    // The rider's forward tangent projects onto the path normal as
    // -sin(rider + angle). Move that acceleration to the right side.
    let gravity_torque = Torque::from_newton_meters(
        rider_lever_arm * GRAVITY.as_meters_per_second_squared() * state.rider().sin(),
    );
    let track_normal_coupling_torque = Torque::from_newton_meters(
        rider_lever_arm * lean_on_track_sin * normal_accel.as_meters_per_second_squared(),
    );
    let generalized_torque =
        (gravity_torque + joint_torque + track_normal_coupling_torque).as_newton_meters();

    let axle_accel = Acceleration::from_meters_per_second_squared(
        (rider_inertia_about_axle * generalized_force - coupling_term * generalized_torque)
            / mass_matrix_det,
    );
    let rider_accel = AngularAcceleration::from_radians_per_second_squared(
        (total_translating_mass.as_kilograms() * generalized_torque
            - coupling_term * generalized_force)
            / mass_matrix_det,
    );
    Ok((axle_accel, rider_accel))
}

fn contact_forces(
    plant: Plant,
    state: PlantState,
    track: TrackSample,
    wheel_drive_force: Force,
    normal_accel: Acceleration,
    axle_accel: Acceleration,
    rider_accel: AngularAcceleration,
) -> (Force, Force) {
    let board = plant.board();
    let rider = plant.rider();
    let (lean_on_track_sin, lean_on_track_cos) = (state.rider() + track.angle()).sin_cos();

    let friction = wheel_drive_force - board.reflected_wheel_mass() * axle_accel;
    let rider_radial_reaction = Force::from_newtons(
        rider.lever_arm_kg_m()
            * (lean_on_track_sin * rider_accel.as_radians_per_second_squared()
                + lean_on_track_cos * state.rider_rate().as_radians_per_second().powi(2)),
    );
    let normal = plant.total_mass() * GRAVITY * track.angle().cos()
        + plant.total_mass() * normal_accel
        - rider_radial_reaction;
    (friction, normal)
}

fn world_rider_velocity(
    rider: RiderMechanics,
    state: PlantState,
    track: TrackSample,
) -> (Speed, Speed) {
    let rider_tangential_speed = rider.height() * state.rider_rate();
    let horizontal_speed =
        state.speed() * track.angle().cos() + rider_tangential_speed * state.rider().cos();
    let vertical_speed =
        state.speed() * track.angle().sin() - rider_tangential_speed * state.rider().sin();
    (horizontal_speed, vertical_speed)
}

fn rotor_angular_velocity(board: BoardMechanics, state: PlantState) -> AngularVelocity {
    state.speed() / board.radius() - state.deck_rate()
}

pub(crate) fn project_specific_force_to_deck(
    axle_accel: Acceleration,
    normal_accel: Acceleration,
    track_angle: Angle,
    deck_angle: Angle,
) -> (Acceleration, Acceleration) {
    let (track_deck_sin, track_deck_cos) = (track_angle + deck_angle).sin_cos();
    let forward =
        axle_accel * track_deck_cos - normal_accel * track_deck_sin - GRAVITY * deck_angle.sin();
    let up =
        axle_accel * track_deck_sin + normal_accel * track_deck_cos + GRAVITY * deck_angle.cos();
    (forward, up)
}

#[cfg(test)]
mod tests;
