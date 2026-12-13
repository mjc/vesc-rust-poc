//! Rolling engagement and heel lift. Has no firmware or motor access.
use super::{Decision, Fixture, Frame, Pads, Phase, Ride, Stop};
use crate::ride::{BoardParams, EquilibriumMode};

/// One acquisition stream, including release and remount after an interruption.
#[derive(Default)]
pub struct Rolling {
    session: Fixture<Ride>,
    contact_lost: Option<u32>,
    pushback: f32,
}

impl Rolling {
    /// Create a rolling session with the selected equilibrium torque strategy.
    #[must_use]
    pub fn with_mode(mode: EquilibriumMode) -> Self {
        Self::with_ride(Ride::new(mode))
    }

    /// Create a rolling session with a validated board profile.
    #[must_use]
    pub fn with_params(params: BoardParams) -> Option<Self> {
        let controller = Ride::with_params(params)?;
        Some(Self {
            session: Fixture {
                controller,
                ..Fixture::default()
            },
            contact_lost: None,
            pushback: 0.,
        })
    }

    /// Board and rider configuration for this session.
    #[must_use]
    pub const fn params(&self) -> BoardParams {
        self.session.controller.params()
    }

    /// Create a rolling session with an explicit `Ride` configuration.
    #[must_use]
    pub fn with_ride(ride: Ride) -> Self {
        Self {
            session: Fixture {
                controller: ride,
                ..Fixture::default()
            },
            contact_lost: None,
            pushback: 0.,
        }
    }

    /// The signed nose-up offset after rate limiting, in degrees.
    #[must_use]
    pub const fn pushback_deg(&self) -> f32 {
        self.pushback
    }

    /// Last equilibrium current contribution in amps.
    #[must_use]
    pub const fn equilibrium_amps(&self) -> f32 {
        self.session.controller.equilibrium_amps()
    }

    /// Last attitude PD demand in amps before equilibrium summation.
    #[must_use]
    pub const fn attitude_amps(&self) -> f32 {
        self.session.controller.attitude_amps()
    }

    /// Estimated external longitudinal load normalized by nominal weight (`sin(grade)`).
    #[must_use]
    pub const fn estimated_grade(&self) -> f32 {
        self.session.controller.estimated_grade()
    }

    /// Consume a paired observation. A stop revokes the proposal and all
    /// controller history. A new engagement needs fresh evidence of release.
    /// Margin runs from one in ordinary riding to zero at a warning limit.
    pub fn tick(&mut self, f: Frame, now: u32, margin: f32) -> Decision {
        match self.advance(f, now, margin) {
            Ok(result) => result,
            Err(reason) => {
                let cleared = self.session.controller.cleared();
                *self = Self::with_ride(cleared);
                Decision::Stopped(reason)
            }
        }
    }

    /// Independent watchdog for a completely silent acquisition stream.
    pub fn expire(&mut self, now: u32) -> Option<Stop> {
        let cleared = self.session.controller.cleared();
        let reason = self.session.expire(now)?;
        *self = Self::with_ride(cleared);
        Some(reason)
    }

    /// Access the configured `Ride` strategy and static posture settings.
    #[must_use]
    pub const fn ride(&self) -> &Ride {
        &self.session.controller
    }

    fn advance(&mut self, f: Frame, now: u32, margin: f32) -> Result<Decision, Stop> {
        let bounds = self.session.acquire(f, now, 0.)?;
        if !(0. ..=1.).contains(&margin) {
            return Err(Stop::Limits);
        }
        let s = f.sample;
        let time = f.acquired_us;
        let params = self.params();
        let phase = &mut self.session.phase;
        if !matches!(phase, Phase::Engaged) {
            if bounds.low >= 0. || bounds.high <= 0. {
                return Err(Stop::Limits);
            }
            // Clear pads can be observed with the tail resting on the ground.
            // Readiness must survive the rider bringing the deck to level.
            if (s.speed - s.rate * params.radius_m).abs() > 0.1 {
                *phase = Phase::Locked;
                return Ok(Decision::Waiting);
            }
            if matches!(phase, Phase::Locked | Phase::Releasing(_)) {
                if f.pads != Pads::Released {
                    *phase = Phase::Locked;
                    return Ok(Decision::Waiting);
                }
                let since = if let Phase::Releasing(t) = phase {
                    *t
                } else {
                    time
                };
                if time.wrapping_sub(since) < 100_000 {
                    *phase = Phase::Releasing(since);
                    return Ok(Decision::Waiting);
                }
                *phase = Phase::Ready;
            }
            if f.pads != Pads::Both
                || s.pitch.abs() > 4_f32.to_radians()
                || f.roll.abs() > 45_f32.to_radians()
                || s.rate.abs() > 0.15
                || margin <= 0.
            {
                *phase = Phase::Ready;
                return Ok(Decision::Ready);
            }
            let since = if let Phase::Settling(t) = phase {
                *t
            } else {
                time
            };
            if time.wrapping_sub(since) < 150_000 {
                *phase = Phase::Settling(since);
                return Ok(Decision::Settling);
            }
            *phase = Phase::Engaged;
        }
        if s.pitch.abs() > 0.27 || f.roll.abs() > 60_f32.to_radians() {
            return Err(Stop::Attitude);
        }
        let rotor_speed = s.speed - params.radius_m * s.rate;
        let slow = rotor_speed.abs() < params.heel_lift_mps();
        // Pitch is nose-down positive in Keel. A tail drop while rolling
        // forward has the opposite sign to rotor travel.
        if f.pads == Pads::Released
            && slow
            && s.pitch.abs() > 14_f32.to_radians()
            && s.pitch * rotor_speed < 0.
        {
            return Err(Stop::Contact);
        }
        let absent = f.pads == Pads::Released || (f.pads == Pads::One && slow);
        if absent {
            let since = *self.contact_lost.get_or_insert(time);
            if time.wrapping_sub(since) >= 250_000 {
                return Err(Stop::Contact);
            }
        } else {
            self.contact_lost = None;
        }
        // Shed optional terrain assistance before introducing a warning
        // reference. Do not command a direction from encoder noise at rest.
        let target = if margin <= 0. && !slow && !absent {
            5_f32.copysign(rotor_speed)
        } else {
            0.
        };
        let step = 3. * s.dt;
        self.pushback += (target - self.pushback).clamp(-step, step);
        let optional_assistance = if absent || self.pushback.abs() > f32::EPSILON {
            0.
        } else {
            margin
        };
        self.session
            .controller
            .control(
                s,
                f.vertical,
                bounds,
                !absent,
                optional_assistance,
                self.pushback,
            )
            .map(Decision::Request)
            .ok_or(Stop::Sensor)
    }
}
