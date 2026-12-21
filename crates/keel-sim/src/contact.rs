//! Opt-in rolling, tire-slip, and airborne contact dynamics.

use vescpkg_rs_units::mechanics::{
    Acceleration, Angle, AngularAcceleration, Distance, Force, Seconds, Speed,
};

use crate::dynamics::{
    PhysicsError, centripetal_normal_accel, net_ankle_torque, project_specific_force_to_deck,
};
use crate::state::{AppliedLoads, AxleObservation, FrictionLimit, PlantState, Response, TimeStep};
use crate::terrain::TrackSample;
use crate::vehicle::{GRAVITY, Plant};

const RESTICK_SPEED_M_S: f64 = 1e-8;
const FREE_FLIGHT_SUBSTEPS: u32 = 4;

/// Current wheel/track contact condition.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ContactMode {
    /// The wheel is stationary relative to the track at its contact patch.
    Rolling,
    /// The wheel has tangential relative velocity and contact friction opposes it.
    Slipping,
    /// The wheel is separated from the track and has no tire force.
    Airborne,
}

/// Current wheel/track contact condition with mode-specific coordinates.
#[derive(Clone, Copy, Debug, PartialEq)]
enum ContactModeState {
    Rolling,
    Slipping {
        wheel_speed: Speed,
    },
    Airborne {
        wheel_speed: Speed,
        gap: Distance,
        gap_rate: Speed,
    },
}

/// Plant state with an opt-in wheel-contact model.
///
/// The legacy [`Plant::evaluate`](crate::Plant::evaluate) and
/// [`Plant::step`](crate::Plant::step) APIs retain their original no-slip
/// behavior. `ContactState` adds an independent wheel speed and a normal gap;
/// while rolling, it delegates integration to the legacy plant step exactly.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ContactState {
    plant: Plant,
    state: PlantState,
    limit: FrictionLimit,
    contact: ContactModeState,
}

impl ContactState {
    /// Start a contact simulation with the wheel rolling at the axle speed.
    ///
    /// # Errors
    ///
    /// Returns [`PhysicsError`] if initial plant dynamics evaluation fails.
    pub fn try_new(
        plant: Plant,
        state: PlantState,
        limit: FrictionLimit,
    ) -> Result<Self, PhysicsError> {
        let response = plant.evaluate(state, AppliedLoads::zero())?;
        let contact = if response.normal().as_newtons() <= 0.0 {
            ContactModeState::Airborne {
                wheel_speed: state.speed(),
                gap: Distance::ZERO,
                gap_rate: Speed::ZERO,
            }
        } else {
            ContactModeState::Rolling
        };
        Ok(Self {
            plant,
            state,
            limit,
            contact,
        })
    }

    /// Return the axle-path state used by rider and motion scoring.
    #[must_use]
    pub const fn state(self) -> PlantState {
        self.state
    }

    /// Return wheel circumferential speed (`radius * angular speed`).
    ///
    /// This equals axle speed while rolling and can differ while slipping or
    /// airborne. It is signed in the positive axle-travel direction.
    #[must_use]
    pub const fn wheel_speed(self) -> Speed {
        match self.contact {
            ContactModeState::Rolling => self.state.speed(),
            ContactModeState::Slipping { wheel_speed }
            | ContactModeState::Airborne { wheel_speed, .. } => wheel_speed,
        }
    }

    /// Return separation from the nominal track path along its outward normal.
    #[must_use]
    pub const fn gap(self) -> Distance {
        match self.contact {
            ContactModeState::Rolling | ContactModeState::Slipping { .. } => Distance::ZERO,
            ContactModeState::Airborne { gap, .. } => gap,
        }
    }

    /// Return the current contact mode.
    #[must_use]
    pub const fn mode(self) -> ContactMode {
        match self.contact {
            ContactModeState::Rolling => ContactMode::Rolling,
            ContactModeState::Slipping { .. } => ContactMode::Slipping,
            ContactModeState::Airborne { .. } => ContactMode::Airborne,
        }
    }

    /// Evaluate coupled axle, deck, rider and contact forces.
    ///
    /// # Errors
    ///
    /// Returns [`PhysicsError`] if the coupled dynamics are singular or any
    /// evaluated force or acceleration is non-finite.
    pub fn evaluate(self, loads: AppliedLoads) -> Result<Response, PhysicsError> {
        self.evaluate_with_normal_accel(loads)
            .map(|(response, _)| response)
    }

    /// Project accelerometer and rotor measurements at the axle.
    ///
    /// # Errors
    ///
    /// Returns [`PhysicsError`] if the coupled dynamics are singular or any
    /// projected measurement is non-finite.
    pub fn observe(self, loads: AppliedLoads) -> Result<AxleObservation, PhysicsError> {
        let (response, normal_accel) = self.evaluate_with_normal_accel(loads)?;
        let track = self.plant.terrain().sample(self.state.position());
        let (forward, up) = project_specific_force_to_deck(
            response.axle(),
            normal_accel,
            track.angle(),
            self.state.deck(),
        );
        let radius = self.plant.board().radius().as_meters();
        let rotor_rate = self.wheel_speed().as_meters_per_second() / radius
            - self.state.deck_rate().as_radians_per_second();
        AxleObservation::try_new(
            forward,
            up,
            self.state.deck_rate(),
            vescpkg_rs_units::mechanics::AngularVelocity::from_radians_per_second(rotor_rate),
        )
        .ok_or(PhysicsError::NonFiniteOutput)
    }

    /// Advance contact and plant state by one interval.
    ///
    /// Rolling intervals that remain inside the tire-force limit use
    /// [`Plant::step`](crate::Plant::step) unchanged. Slip and flight use the
    /// independent wheel and normal-gap coordinates and dissipative contact
    /// transitions.
    ///
    /// # Errors
    ///
    /// Returns [`PhysicsError`] if contact or free-flight dynamics become
    /// singular or any integrated state becomes non-finite.
    pub fn step(mut self, loads: AppliedLoads, dt: TimeStep) -> Result<Self, PhysicsError> {
        match self.contact {
            ContactModeState::Rolling => {
                let response = self.plant.evaluate(self.state, loads)?;
                if response.normal().as_newtons() <= 0.0 {
                    self.contact = ContactModeState::Airborne {
                        wheel_speed: self.state.speed(),
                        gap: Distance::ZERO,
                        gap_rate: Speed::ZERO,
                    };
                    return self.step_airborne(loads, dt);
                }
                if exceeds_limit(response, self.limit) {
                    self.contact = ContactModeState::Slipping {
                        wheel_speed: self.state.speed(),
                    };
                    return self.step_slipping(loads, dt);
                }
                self.state = self.plant.step(self.state, loads, dt)?;
                let endpoint = self.plant.evaluate(self.state, loads)?;
                if endpoint.normal().as_newtons() <= 0.0 {
                    self.contact = ContactModeState::Airborne {
                        wheel_speed: self.state.speed(),
                        gap: Distance::ZERO,
                        gap_rate: Speed::ZERO,
                    };
                } else if exceeds_limit(endpoint, self.limit) {
                    self.contact = ContactModeState::Slipping {
                        wheel_speed: self.state.speed(),
                    };
                }
                Ok(self)
            }
            ContactModeState::Slipping { .. } => self.step_slipping(loads, dt),
            ContactModeState::Airborne { .. } => self.step_airborne(loads, dt),
        }
    }

    fn evaluate_with_normal_accel(
        self,
        loads: AppliedLoads,
    ) -> Result<(Response, Acceleration), PhysicsError> {
        match self.contact {
            ContactModeState::Rolling => {
                let response = self.plant.evaluate(self.state, loads)?;
                if response.normal().as_newtons() <= 0.0 {
                    return self.airborne_response(loads);
                }
                if exceeds_limit(response, self.limit) {
                    return self.slipping_response(loads);
                }
                let track = self.plant.terrain().sample(self.state.position());
                Ok((
                    response,
                    centripetal_normal_accel(track.curvature(), self.state.speed()),
                ))
            }
            ContactModeState::Slipping { wheel_speed } => {
                let relative_speed =
                    wheel_speed.as_meters_per_second() - self.state.speed().as_meters_per_second();
                if relative_speed.abs() <= RESTICK_SPEED_M_S
                    && let Ok(rolling) = self.plant.evaluate(self.state, loads)
                    && rolling.normal().as_newtons() > 0.0
                    && !exceeds_limit(rolling, self.limit)
                {
                    let track = self.plant.terrain().sample(self.state.position());
                    return Ok((
                        rolling,
                        centripetal_normal_accel(track.curvature(), self.state.speed()),
                    ));
                }
                self.slipping_response(loads)
            }
            ContactModeState::Airborne { .. } => self.airborne_response(loads),
        }
    }

    fn slipping_response(
        self,
        loads: AppliedLoads,
    ) -> Result<(Response, Acceleration), PhysicsError> {
        let track = self.plant.terrain().sample(self.state.position());
        let normal_accel = centripetal_normal_accel(track.curvature(), self.state.speed());
        let required = self.plant.evaluate(self.state, loads)?;
        let base_mass = self.plant.total_mass().as_kilograms();
        let relative_speed =
            self.wheel_speed().as_meters_per_second() - self.state.speed().as_meters_per_second();
        let force_direction = if relative_speed.abs() > 1e-9 {
            relative_speed.signum()
        } else {
            required.friction().as_newtons().signum()
        };

        let (_, rider_without_friction) =
            self.solve_tangent(loads, Force::ZERO, normal_accel, base_mass)?;
        let normal_without_friction = required_normal_force(
            self.plant,
            self.state,
            track,
            normal_accel,
            rider_without_friction,
        );
        let unit_force = Force::from_newtons(1.0);
        let (_, rider_with_unit_friction) =
            self.solve_tangent(loads, unit_force, normal_accel, base_mass)?;
        let normal_with_unit_friction = required_normal_force(
            self.plant,
            self.state,
            track,
            normal_accel,
            rider_with_unit_friction,
        );
        let normal_force_slope = normal_with_unit_friction - normal_without_friction;
        let denominator = 1.0 - force_direction * self.limit.coefficient() * normal_force_slope;
        if !normal_without_friction.is_finite()
            || !normal_force_slope.is_finite()
            || !denominator.is_finite()
            || denominator <= 1e-12
        {
            return self.airborne_response(loads);
        }
        let normal = normal_without_friction / denominator;
        if !normal.is_finite() || normal <= 0.0 {
            return self.airborne_response(loads);
        }
        let friction = Force::from_newtons(force_direction * self.limit.coefficient() * normal);
        let (axle, rider) = self.solve_tangent(loads, friction, normal_accel, base_mass)?;
        let final_normal =
            required_normal_force(self.plant, self.state, track, normal_accel, rider);
        if !final_normal.is_finite() || final_normal <= 0.0 {
            return self.airborne_response(loads);
        }
        let safe_friction = friction.as_newtons().signum()
            * friction
                .as_newtons()
                .abs()
                .min(self.limit.coefficient() * final_normal);
        let response = self.response(
            loads,
            Force::from_newtons(safe_friction),
            final_normal,
            axle,
            rider,
        )?;
        Ok((response, normal_accel))
    }

    fn airborne_response(
        self,
        loads: AppliedLoads,
    ) -> Result<(Response, Acceleration), PhysicsError> {
        let track = self.plant.terrain().sample(self.state.position());
        let mass = self.plant.total_mass().as_kilograms();
        let zero_accel = Acceleration::ZERO;
        let unit_accel = Acceleration::from_meters_per_second_squared(1.0);
        let (_, rider_at_zero) = self.solve_tangent(loads, Force::ZERO, zero_accel, mass)?;
        let normal_at_zero =
            required_normal_force(self.plant, self.state, track, zero_accel, rider_at_zero);
        let (_, rider_at_unit) = self.solve_tangent(loads, Force::ZERO, unit_accel, mass)?;
        let normal_slope =
            required_normal_force(self.plant, self.state, track, unit_accel, rider_at_unit)
                - normal_at_zero;
        if !normal_at_zero.is_finite() || !normal_slope.is_finite() || normal_slope.abs() <= 1e-12 {
            return Err(PhysicsError::NonFiniteOutput);
        }
        let normal_accel = -normal_at_zero / normal_slope;
        if !normal_accel.is_finite() {
            return Err(PhysicsError::NonFiniteOutput);
        }
        let (axle, rider) = self.solve_tangent(
            loads,
            Force::ZERO,
            Acceleration::from_meters_per_second_squared(normal_accel),
            mass,
        )?;
        let response = self.response(loads, Force::ZERO, 0.0, axle, rider)?;
        Ok((
            response,
            Acceleration::from_meters_per_second_squared(normal_accel),
        ))
    }

    fn solve_tangent(
        self,
        loads: AppliedLoads,
        contact_force: Force,
        normal_accel: Acceleration,
        translating_mass: f64,
    ) -> Result<(Acceleration, AngularAcceleration), PhysicsError> {
        let track = self.plant.terrain().sample(self.state.position());
        let rider = self.plant.rider();
        let (lean_sin, lean_cos) = (self.state.rider() + track.angle()).sin_cos();
        let lever = rider.lever_arm_kg_m();
        let inertia = rider.inertia_about_axle().as_kilogram_meters_squared();
        let coupling = lever * lean_cos;
        let determinant = translating_mass * inertia - coupling * coupling;
        if !determinant.is_finite() || determinant <= 0.0 {
            return Err(PhysicsError::SingularMassMatrix);
        }
        let rate = self.state.rider_rate().as_radians_per_second();
        let generalized_force = loads.force().as_newtons() + contact_force.as_newtons()
            - self.plant.total_mass().as_kilograms()
                * GRAVITY.as_meters_per_second_squared()
                * track.angle().sin()
            + lever * lean_sin * rate.powi(2);
        let ankle = net_ankle_torque(rider, self.state, loads).as_newton_meters();
        let generalized_torque =
            lever * GRAVITY.as_meters_per_second_squared() * self.state.rider().sin()
                + ankle
                + lever * lean_sin * normal_accel.as_meters_per_second_squared();
        let axle = (inertia * generalized_force - coupling * generalized_torque) / determinant;
        let rider_accel =
            (translating_mass * generalized_torque - coupling * generalized_force) / determinant;
        if !axle.is_finite() || !rider_accel.is_finite() {
            return Err(PhysicsError::NonFiniteOutput);
        }
        Ok((
            Acceleration::from_meters_per_second_squared(axle),
            AngularAcceleration::from_radians_per_second_squared(rider_accel),
        ))
    }

    fn response(
        self,
        loads: AppliedLoads,
        friction: Force,
        normal: f64,
        axle: Acceleration,
        rider: AngularAcceleration,
    ) -> Result<Response, PhysicsError> {
        let deck = (-loads.motor() - net_ankle_torque(self.plant.rider(), self.state, loads))
            / self.plant.board().deck_inertia();
        Response::try_new(axle, deck, rider, friction, Force::from_newtons(normal))
            .ok_or(PhysicsError::NonFiniteOutput)
    }

    fn step_slipping(mut self, loads: AppliedLoads, dt: TimeStep) -> Result<Self, PhysicsError> {
        let initial_contact = self.slipping_response(loads)?.0;
        if initial_contact.normal().as_newtons() <= 0.0 {
            self.contact = ContactModeState::Airborne {
                wheel_speed: self.wheel_speed(),
                gap: Distance::ZERO,
                gap_rate: Speed::ZERO,
            };
            return self.step_airborne(loads, dt);
        }
        let relative =
            self.wheel_speed().as_meters_per_second() - self.state.speed().as_meters_per_second();
        if relative.abs() <= RESTICK_SPEED_M_S
            && let Ok(no_slip) = self.plant.evaluate(self.state, loads)
            && no_slip.normal().as_newtons() > 0.0
            && !exceeds_limit(no_slip, self.limit)
            && self.can_restick(relative, no_slip.normal().as_newtons(), dt)
        {
            self.equalize_tangential_speed()?;
            self.state = self.plant.step(self.state, loads, dt)?;
            return Ok(self);
        }

        let interval = dt.duration().as_seconds();
        let substep = interval / f64::from(FREE_FLIGHT_SUBSTEPS);
        let mut remaining = interval;
        for _ in 0..64 {
            if remaining <= 1e-12 {
                break;
            }
            let response = self.slipping_response(loads)?.0;
            if response.normal().as_newtons() <= 0.0 {
                self.contact = ContactModeState::Airborne {
                    wheel_speed: self.wheel_speed(),
                    gap: Distance::ZERO,
                    gap_rate: Speed::ZERO,
                };
                return self.step_airborne(
                    loads,
                    TimeStep::try_new(Seconds::from_seconds(remaining))
                        .map_err(|_| PhysicsError::NonFiniteOutput)?,
                );
            }
            let radius = self.plant.board().radius().as_meters();
            let wheel_mass = self
                .plant
                .board()
                .wheel_inertia()
                .as_kilogram_meters_squared()
                / radius.powi(2);
            let wheel_accel = (loads.motor().as_newton_meters() / radius
                - response.friction().as_newtons())
                / wheel_mass;
            let current_wheel_speed = self.wheel_speed().as_meters_per_second();
            let relative = current_wheel_speed - self.state.speed().as_meters_per_second();
            let relative_accel = wheel_accel - response.axle().as_meters_per_second_squared();
            let mut segment = substep.min(remaining);
            let mut hit_zero = false;
            let relative_is_closing = relative.abs() > 1e-9 && relative * relative_accel < 0.0;
            if relative_is_closing {
                let crossing = -relative / relative_accel;
                if crossing > 1e-12 && crossing <= segment {
                    segment = crossing.min(segment);
                    hit_zero = true;
                }
            }
            self.advance_tangent(response, segment)?;
            let next_wheel = current_wheel_speed + wheel_accel * segment;
            if !next_wheel.is_finite() {
                return Err(PhysicsError::NonFiniteOutput);
            }
            self.contact = ContactModeState::Slipping {
                wheel_speed: Speed::from_meters_per_second(next_wheel),
            };
            remaining -= segment;
            if hit_zero {
                self.contact = ContactModeState::Slipping {
                    wheel_speed: self.state.speed(),
                };
                let required = self.plant.evaluate(self.state, loads)?;
                if required.normal().as_newtons() > 0.0
                    && !exceeds_limit(required, self.limit)
                    && self.can_restick(0.0, required.normal().as_newtons(), dt)
                {
                    self.equalize_tangential_speed()?;
                    if remaining > 1e-12 {
                        self.state = self.plant.step(
                            self.state,
                            loads,
                            TimeStep::try_new(Seconds::from_seconds(remaining))
                                .map_err(|_| PhysicsError::NonFiniteOutput)?,
                        )?;
                    }
                    return Ok(self);
                }
            }
        }
        if remaining > 1e-12 {
            return Err(PhysicsError::NonFiniteOutput);
        }
        self.try_restick(loads, dt)
    }

    fn step_airborne(mut self, loads: AppliedLoads, dt: TimeStep) -> Result<Self, PhysicsError> {
        let h = dt.duration().as_seconds() / f64::from(FREE_FLIGHT_SUBSTEPS);
        for _ in 0..FREE_FLIGHT_SUBSTEPS {
            let ContactModeState::Airborne {
                wheel_speed,
                gap,
                gap_rate,
            } = self.contact
            else {
                self = self.step_contact_substep(loads, h)?;
                continue;
            };
            let (response, normal_accel) = self.airborne_response(loads)?;
            let track = self.plant.terrain().sample(self.state.position());
            let curvature = track.curvature().as_per_meter();
            let speed = self.state.speed().as_meters_per_second();
            let offset_scale = 1.0 - curvature * gap.as_meters();
            if !offset_scale.is_finite() || offset_scale <= 0.0 {
                return Err(PhysicsError::CurvatureCusp);
            }
            let path_speed = speed / offset_scale;
            let gap_accel =
                normal_accel.as_meters_per_second_squared() - curvature * path_speed * speed;
            if !gap_accel.is_finite() {
                return Err(PhysicsError::NonFiniteOutput);
            }
            let old_gap = gap.as_meters();
            let old_gap_rate = gap_rate.as_meters_per_second();
            let next_gap_rate = old_gap_rate + gap_accel * h;
            let next_gap = old_gap + f64::midpoint(old_gap_rate, next_gap_rate) * h;
            if !next_gap_rate.is_finite() || !next_gap.is_finite() {
                return Err(PhysicsError::NonFiniteOutput);
            }
            if old_gap >= 0.0 && next_gap <= 0.0 && next_gap_rate < 0.0 {
                let fraction = if old_gap_rate < 0.0 && gap_accel.abs() < 1e-12 {
                    (old_gap / (old_gap - next_gap)).clamp(0.0, 1.0)
                } else {
                    crossing_fraction(old_gap, old_gap_rate, gap_accel, h)
                };
                let radius = self.plant.board().radius().as_meters();
                let wheel_inertia = self
                    .plant
                    .board()
                    .wheel_inertia()
                    .as_kilogram_meters_squared();
                let impact_dt = h * fraction;
                self.advance_airborne_tangent(response, track, gap, gap_rate, impact_dt)?;
                let impact_wheel = wheel_speed.as_meters_per_second()
                    + loads.motor().as_newton_meters() * radius / wheel_inertia * impact_dt;
                if !impact_wheel.is_finite() {
                    return Err(PhysicsError::NonFiniteOutput);
                }
                let impact_gap_rate = old_gap_rate + gap_accel * impact_dt;
                self.apply_impact_impulse(impact_gap_rate)?;
                self.contact = ContactModeState::Slipping {
                    wheel_speed: Speed::from_meters_per_second(impact_wheel),
                };
                let landing = self.slipping_response(loads)?.0;
                if landing.normal().as_newtons() <= 0.0 {
                    return Err(PhysicsError::NonFiniteOutput);
                }
                let remaining = h * (1.0 - fraction);
                if remaining > 1e-9 {
                    let remaining_dt = TimeStep::try_new(Seconds::from_seconds(remaining))
                        .map_err(|_| PhysicsError::NonFiniteOutput)?;
                    self = self.try_restick(loads, remaining_dt)?;
                    self = self.step_contact_substep(loads, remaining)?;
                }
            } else {
                self.advance_airborne_tangent(response, track, gap, gap_rate, h)?;
                let radius = self.plant.board().radius().as_meters();
                let wheel_inertia = self
                    .plant
                    .board()
                    .wheel_inertia()
                    .as_kilogram_meters_squared();
                let next_wheel = wheel_speed.as_meters_per_second()
                    + loads.motor().as_newton_meters() * radius / wheel_inertia * h;
                if !next_wheel.is_finite() {
                    return Err(PhysicsError::NonFiniteOutput);
                }
                self.contact = ContactModeState::Airborne {
                    wheel_speed: Speed::from_meters_per_second(next_wheel),
                    gap: Distance::from_meters(next_gap.max(0.0)),
                    gap_rate: Speed::from_meters_per_second(next_gap_rate),
                };
            }
        }
        Ok(self)
    }

    fn step_contact_substep(mut self, loads: AppliedLoads, h: f64) -> Result<Self, PhysicsError> {
        let dt = TimeStep::try_new(Seconds::from_seconds(h))
            .map_err(|_| PhysicsError::NonFiniteOutput)?;
        match self.contact {
            ContactModeState::Rolling => {
                let response = self.plant.evaluate(self.state, loads)?;
                if response.normal().as_newtons() <= 0.0 {
                    self.contact = ContactModeState::Airborne {
                        wheel_speed: self.state.speed(),
                        gap: Distance::ZERO,
                        gap_rate: Speed::ZERO,
                    };
                    return self.step_airborne(loads, dt);
                }
                if exceeds_limit(response, self.limit) {
                    self.contact = ContactModeState::Slipping {
                        wheel_speed: self.state.speed(),
                    };
                    return self.step_slipping(loads, dt);
                }
                self.state = self.plant.step(self.state, loads, dt)?;
                Ok(self)
            }
            ContactModeState::Slipping { .. } => self.step_slipping(loads, dt),
            ContactModeState::Airborne { .. } => self.step_airborne(loads, dt),
        }
    }

    fn try_restick(mut self, loads: AppliedLoads, dt: TimeStep) -> Result<Self, PhysicsError> {
        let relative =
            self.wheel_speed().as_meters_per_second() - self.state.speed().as_meters_per_second();
        let Ok(response) = self.plant.evaluate(self.state, loads) else {
            return Ok(self);
        };
        if response.normal().as_newtons() > 0.0
            && relative.abs() <= RESTICK_SPEED_M_S
            && !exceeds_limit(response, self.limit)
            && self.can_restick(relative, response.normal().as_newtons(), dt)
        {
            self.equalize_tangential_speed()?;
        }
        Ok(self)
    }

    fn can_restick(&self, relative: f64, normal: f64, dt: TimeStep) -> bool {
        if relative == 0.0 {
            return true;
        }
        let radius = self.plant.board().radius().as_meters();
        let wheel_mass = self
            .plant
            .board()
            .wheel_inertia()
            .as_kilogram_meters_squared()
            / radius.powi(2);
        let rider = self.plant.rider();
        let track = self.plant.terrain().sample(self.state.position());
        let coupling = rider.lever_arm_kg_m() * (self.state.rider() + track.angle()).cos();
        let inertia = rider.inertia_about_axle().as_kilogram_meters_squared();
        let effective_body_mass =
            self.plant.total_mass().as_kilograms() - coupling.powi(2) / inertia;
        if !wheel_mass.is_finite()
            || !effective_body_mass.is_finite()
            || wheel_mass <= 0.0
            || effective_body_mass <= 0.0
        {
            return false;
        }
        let reduced_mass = 1.0 / (1.0 / wheel_mass + 1.0 / effective_body_mass);
        let required_impulse = reduced_mass * relative.abs();
        let available_impulse = self.limit.coefficient() * normal * dt.duration().as_seconds();
        required_impulse.is_finite()
            && available_impulse.is_finite()
            && required_impulse <= available_impulse
    }

    fn equalize_tangential_speed(&mut self) -> Result<(), PhysicsError> {
        let radius = self.plant.board().radius().as_meters();
        let wheel_mass = self
            .plant
            .board()
            .wheel_inertia()
            .as_kilogram_meters_squared()
            / radius.powi(2);
        let body_mass = self.plant.total_mass().as_kilograms();
        let track = self.plant.terrain().sample(self.state.position());
        let rider = self.plant.rider();
        let cos_lean = (self.state.rider() + track.angle()).cos();
        let coupling = rider.lever_arm_kg_m() * cos_lean;
        let rider_inertia = rider.inertia_about_axle().as_kilogram_meters_squared();
        let effective_mass = body_mass - coupling.powi(2) / rider_inertia;
        if !effective_mass.is_finite() || effective_mass <= 0.0 {
            return Err(PhysicsError::SingularMassMatrix);
        }
        let old_speed = self.state.speed().as_meters_per_second();
        let common = (effective_mass * old_speed
            + wheel_mass * self.wheel_speed().as_meters_per_second())
            / (effective_mass + wheel_mass);
        let delta_speed = common - old_speed;
        let delta_rider_rate = -coupling / rider_inertia * delta_speed;
        self.state = self
            .state
            .try_with_speed(Speed::from_meters_per_second(common))
            .and_then(|state| {
                state.try_with_rider_rate(
                    vescpkg_rs_units::mechanics::AngularVelocity::from_radians_per_second(
                        state.rider_rate().as_radians_per_second() + delta_rider_rate,
                    ),
                )
            })
            .map_err(|_| PhysicsError::NonFiniteOutput)?;
        self.contact = ContactModeState::Rolling;
        Ok(())
    }

    fn apply_impact_impulse(&mut self, incoming_normal_speed: f64) -> Result<(), PhysicsError> {
        let track = self.plant.terrain().sample(self.state.position());
        let rider = self.plant.rider();
        let (sin_lean, cos_lean) = (self.state.rider() + track.angle()).sin_cos();
        let lever = rider.lever_arm_kg_m();
        let tangent_coupling = lever * cos_lean;
        let normal_coupling = lever * sin_lean;
        let mass = self.plant.total_mass().as_kilograms();
        let inertia = rider.inertia_about_axle().as_kilogram_meters_squared();
        let effective_inertia = inertia - tangent_coupling.powi(2) / mass;
        if !incoming_normal_speed.is_finite()
            || !effective_inertia.is_finite()
            || effective_inertia <= 0.0
        {
            return Err(PhysicsError::NonFiniteOutput);
        }
        let delta_gap_rate = -incoming_normal_speed;
        if delta_gap_rate < 0.0 {
            return Err(PhysicsError::NonFiniteOutput);
        }
        let delta_rider_rate = normal_coupling * delta_gap_rate / effective_inertia;
        let delta_tangent_speed = -tangent_coupling / mass * delta_rider_rate;
        if !delta_rider_rate.is_finite() || !delta_tangent_speed.is_finite() {
            return Err(PhysicsError::NonFiniteOutput);
        }
        self.state = self
            .state
            .try_with_speed(Speed::from_meters_per_second(
                self.state.speed().as_meters_per_second() + delta_tangent_speed,
            ))
            .and_then(|state| {
                state.try_with_rider_rate(
                    vescpkg_rs_units::mechanics::AngularVelocity::from_radians_per_second(
                        state.rider_rate().as_radians_per_second() + delta_rider_rate,
                    ),
                )
            })
            .map_err(|_| PhysicsError::NonFiniteOutput)?;
        Ok(())
    }

    fn advance_tangent(&mut self, response: Response, dt: f64) -> Result<(), PhysicsError> {
        let state = self.state;
        let axle_accel = response.axle().as_meters_per_second_squared();
        let deck_accel = response.deck().as_radians_per_second_squared();
        let rider_accel = response.rider().as_radians_per_second_squared();
        let speed = state.speed().as_meters_per_second();
        let deck_rate = state.deck_rate().as_radians_per_second();
        let rider_rate = state.rider_rate().as_radians_per_second();
        let next = PlantState::try_new(
            Distance::from_meters(
                state.position().as_meters() + (speed + 0.5 * axle_accel * dt) * dt,
            ),
            Speed::from_meters_per_second(speed + axle_accel * dt),
            Angle::from_radians(
                state.deck().as_radians() + (deck_rate + 0.5 * deck_accel * dt) * dt,
            ),
            vescpkg_rs_units::mechanics::AngularVelocity::from_radians_per_second(
                deck_rate + deck_accel * dt,
            ),
            Angle::from_radians(
                state.rider().as_radians() + (rider_rate + 0.5 * rider_accel * dt) * dt,
            ),
            vescpkg_rs_units::mechanics::AngularVelocity::from_radians_per_second(
                rider_rate + rider_accel * dt,
            ),
        )
        .map_err(|_| PhysicsError::NonFiniteOutput)?;
        self.state = next;
        Ok(())
    }

    fn advance_airborne_tangent(
        &mut self,
        response: Response,
        track: TrackSample,
        gap: Distance,
        gap_rate: Speed,
        dt: f64,
    ) -> Result<(), PhysicsError> {
        let state = self.state;
        let curvature = track.curvature().as_per_meter();
        let offset_scale = 1.0 - curvature * gap.as_meters();
        if !offset_scale.is_finite() || offset_scale <= 0.0 {
            return Err(PhysicsError::CurvatureCusp);
        }
        let speed = state.speed().as_meters_per_second();
        let path_speed = speed / offset_scale;
        let tangent_accel = response.axle().as_meters_per_second_squared()
            + curvature * path_speed * gap_rate.as_meters_per_second();
        let deck_rate = state.deck_rate().as_radians_per_second();
        let deck_accel = response.deck().as_radians_per_second_squared();
        let rider_rate = state.rider_rate().as_radians_per_second();
        let rider_accel = response.rider().as_radians_per_second_squared();
        let next = PlantState::try_new(
            Distance::from_meters(state.position().as_meters() + path_speed * dt),
            Speed::from_meters_per_second(speed + tangent_accel * dt),
            Angle::from_radians(
                state.deck().as_radians() + (deck_rate + 0.5 * deck_accel * dt) * dt,
            ),
            vescpkg_rs_units::mechanics::AngularVelocity::from_radians_per_second(
                deck_rate + deck_accel * dt,
            ),
            Angle::from_radians(
                state.rider().as_radians() + (rider_rate + 0.5 * rider_accel * dt) * dt,
            ),
            vescpkg_rs_units::mechanics::AngularVelocity::from_radians_per_second(
                rider_rate + rider_accel * dt,
            ),
        )
        .map_err(|_| PhysicsError::NonFiniteOutput)?;
        self.state = next;
        Ok(())
    }
}

fn exceeds_limit(response: Response, limit: FrictionLimit) -> bool {
    response.normal().as_newtons() > 0.0
        && response.friction().as_newtons().abs()
            > limit.coefficient() * response.normal().as_newtons()
}

fn required_normal_force(
    plant: Plant,
    state: PlantState,
    track: TrackSample,
    normal_accel: Acceleration,
    rider_accel: AngularAcceleration,
) -> f64 {
    plant.total_mass().as_kilograms() * GRAVITY.as_meters_per_second_squared() * track.angle().cos()
        + plant.total_mass().as_kilograms() * normal_accel.as_meters_per_second_squared()
        - rider_radial_force(plant, state, track, rider_accel)
}

fn rider_radial_force(
    plant: Plant,
    state: PlantState,
    track: TrackSample,
    rider_accel: AngularAcceleration,
) -> f64 {
    let rider = plant.rider();
    let (sin_lean, cos_lean) = (state.rider() + track.angle()).sin_cos();
    rider.lever_arm_kg_m()
        * (sin_lean * rider_accel.as_radians_per_second_squared()
            + cos_lean * state.rider_rate().as_radians_per_second().powi(2))
}

fn crossing_fraction(gap: f64, rate: f64, accel: f64, dt: f64) -> f64 {
    let mut low = 0.0;
    let mut high = dt;
    for _ in 0..24 {
        let mid = f64::midpoint(low, high);
        let at_mid = gap + rate * mid + 0.5 * accel * mid.powi(2);
        if at_mid > 0.0 {
            low = mid;
        } else {
            high = mid;
        }
    }
    (f64::midpoint(low, high) / dt).clamp(0.0, 1.0)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::vehicle::{BoardMechanics, RiderMechanics};
    use vescpkg_rs_units::mechanics::{Seconds, Torque};

    fn plant() -> Plant {
        Plant::new(
            BoardMechanics::default_fixture(),
            RiderMechanics::default_fixture(),
            crate::terrain::TerrainProfile::flat(),
        )
    }

    fn dt(seconds: f64) -> TimeStep {
        TimeStep::try_new(Seconds::from_seconds(seconds)).unwrap()
    }

    #[test]
    fn rolling_delegates_to_the_existing_step_exactly() {
        let plant = plant();
        let state = PlantState::at_rest()
            .try_with_speed(Speed::from_meters_per_second(3.0))
            .unwrap();
        let loads = AppliedLoads::try_new(
            Torque::from_newton_meters(2.0),
            Torque::from_newton_meters(0.5),
            Force::ZERO,
        )
        .unwrap();
        let contact =
            ContactState::try_new(plant, state, FrictionLimit::try_new(2.0).unwrap()).unwrap();
        let expected = plant.step(state, loads, dt(0.002)).unwrap();
        let actual = contact.step(loads, dt(0.002)).unwrap();
        assert_eq!(actual.mode(), ContactMode::Rolling);
        assert_eq!(actual.state(), expected);
        assert_eq!(actual.wheel_speed(), expected.speed());
    }

    #[test]
    fn frictionless_surface_does_not_snap_a_small_wheel_speed_difference() {
        let plant = plant();
        let state = PlantState::at_rest()
            .try_with_speed(Speed::from_meters_per_second(2.0))
            .unwrap();
        let mut contact =
            ContactState::try_new(plant, state, FrictionLimit::try_new(0.0).unwrap()).unwrap();
        contact.contact = ContactModeState::Slipping {
            wheel_speed: Speed::from_meters_per_second(state.speed().as_meters_per_second() + 5e-9),
        };

        let next = contact.step(AppliedLoads::zero(), dt(0.002)).unwrap();

        assert_eq!(next.mode(), ContactMode::Slipping);
        assert_eq!(
            next.wheel_speed(),
            Speed::from_meters_per_second(2.0 + 5e-9)
        );
        assert_eq!(next.state().speed(), state.speed());
    }

    #[test]
    fn free_flight_has_zero_contact_force_and_ballistic_specific_force() {
        let plant = plant();
        let state = PlantState::at_rest()
            .try_with_speed(Speed::from_meters_per_second(7.0))
            .unwrap();
        let profile =
            crate::terrain::TerrainProfile::from_grade(crate::terrain::GradeProfile::constant(
                crate::terrain::GradeAngle::try_new(Angle::from_radians(0.05_f64.atan())).unwrap(),
            ));
        let plant = plant.with_terrain(profile);
        let mut contact =
            ContactState::try_new(plant, state, FrictionLimit::try_new(0.8).unwrap()).unwrap();
        contact.contact = ContactModeState::Airborne {
            wheel_speed: state.speed(),
            gap: Distance::from_meters(0.02),
            gap_rate: Speed::ZERO,
        };
        let response = contact.evaluate(AppliedLoads::zero()).unwrap();
        let observation = contact.observe(AppliedLoads::zero()).unwrap();
        assert_eq!(response.friction(), Force::ZERO);
        assert_eq!(response.normal(), Force::ZERO);
        assert!(observation.forward().as_meters_per_second_squared().abs() < 1e-9);
        assert!(observation.up().as_meters_per_second_squared().abs() < 1e-9);
        let next = contact.step(AppliedLoads::zero(), dt(0.002)).unwrap();
        assert!(next.gap().as_meters() < contact.gap().as_meters());
        assert!(next.gap().as_meters() > 0.0);
        assert_eq!(next.mode(), ContactMode::Airborne);
    }

    #[test]
    fn recontact_uses_a_dissipative_wheel_impulse() {
        let plant = plant();
        let state = PlantState::at_rest()
            .try_with_speed(Speed::from_meters_per_second(2.0))
            .unwrap();
        let mut contact =
            ContactState::try_new(plant, state, FrictionLimit::try_new(0.8).unwrap()).unwrap();
        contact.contact = ContactModeState::Slipping {
            wheel_speed: Speed::from_meters_per_second(2.01),
        };
        let before = plant.energy(state).as_joules()
            + 0.5
                * plant.board().reflected_wheel_mass().as_kilograms()
                * (contact.wheel_speed().as_meters_per_second().powi(2)
                    - state.speed().as_meters_per_second().powi(2));
        contact.equalize_tangential_speed().unwrap();
        let after = plant.energy(contact.state()).as_joules();
        assert_eq!(contact.state.speed(), contact.wheel_speed());
        assert!(after <= before + 1e-10);
        assert!(
            contact
                .state
                .deck_rate()
                .as_radians_per_second()
                .is_finite()
        );
    }
}
