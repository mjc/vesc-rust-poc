//! Rolling engagement and heel lift. Has no firmware or motor access.
use super::{Decision, Fixture, Frame, Pads, Phase, Protection, Ride, Stop};
use crate::ride::{BoardParams, EquilibriumMode};

/// One acquisition stream, including release and remount after an interruption.
#[derive(Default)]
pub struct Rolling {
    session: Fixture<Ride>,
    contact_lost: Option<u32>,
    pushback: f32,
    one_sided: bool,
    timing_glitches: u8,
    unloaded_since: Option<u32>,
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
            one_sided: false,
            timing_glitches: 0,
            unloaded_since: None,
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
            one_sided: false,
            timing_glitches: 0,
            unloaded_since: None,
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

    /// Whether current authority is available in only one direction.
    #[must_use]
    pub const fn one_sided_authority(&self) -> bool {
        self.one_sided
    }

    /// Hold a zero-current proposal during brief unloading, stopping after 150 ms.
    pub fn tick_unloaded(&mut self, f: Frame, now: u32) -> Decision {
        if !matches!(self.session.phase, Phase::Engaged) {
            return Decision::Stopped(Stop::Limits);
        }
        if let Err(reason) = self.validate_timing(f, now) {
            *self = Self::with_ride(self.session.controller.cleared());
            return Decision::Stopped(reason);
        }
        let since = *self.unloaded_since.get_or_insert(now);
        if now.wrapping_sub(since) >= 150_000 {
            *self = Self::with_ride(self.session.controller.cleared());
            return Decision::Stopped(Stop::Limits);
        }
        Decision::Request(0.0)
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

    fn validate_frame(
        &mut self,
        f: Frame,
        now: u32,
        margin: f32,
    ) -> Result<crate::balance::Bounds, Stop> {
        self.validate_timing(f, now)?;
        let Protection::Available(bounds) = f.protection else {
            return Err(Stop::Limits);
        };
        if !bounds.usable() {
            return Err(Stop::Limits);
        }
        let s = f.sample;
        if !(s.pitch.is_finite()
            && f.roll.is_finite()
            && f.vertical.is_finite()
            && s.speed.is_finite()
            && s.rate.abs() <= 12.
            && s.iq.abs() <= 150.)
        {
            return Err(Stop::Sensor);
        }
        if f.pads == Pads::Invalid {
            return Err(Stop::Contact);
        }
        if !(0. ..=1.).contains(&margin) {
            return Err(Stop::Limits);
        }
        Ok(bounds)
    }

    fn validate_timing(&mut self, f: Frame, now: u32) -> Result<(), Stop> {
        let time = f.acquired_us;
        let age = now.wrapping_sub(time);
        let gap = self
            .session
            .last_acquired
            .map_or(2000, |last| time.wrapping_sub(last));
        let clean =
            age <= 4000 && (500..=3000).contains(&gap) && (0.0005..=0.003).contains(&f.sample.dt);
        let glitch =
            age <= 8000 && (500..=10_000).contains(&gap) && (0.0005..=0.010).contains(&f.sample.dt);
        if clean {
            self.timing_glitches = 0;
        } else {
            if !glitch || self.timing_glitches >= 2 {
                return Err(Stop::Timing);
            }
            self.timing_glitches += 1;
        }
        if age > 8000 {
            return Err(Stop::Timing);
        }
        self.session.last_acquired = Some(time);
        self.session.last_arrival = Some(now);
        Ok(())
    }

    fn advance(&mut self, f: Frame, now: u32, margin: f32) -> Result<Decision, Stop> {
        let time = f.acquired_us;
        let bounds = self.validate_frame(f, now, margin)?;
        let s = f.sample;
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
        self.advance_engaged(f, time, margin, bounds)
    }

    fn advance_engaged(
        &mut self,
        f: Frame,
        time: u32,
        margin: f32,
        bounds: crate::balance::Bounds,
    ) -> Result<Decision, Stop> {
        let s = f.sample;
        let params = self.params();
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
        self.unloaded_since = None;
        self.one_sided = !bounds.bidirectional();
        let absent = f.pads == Pads::Released
            || f.pads == Pads::Indeterminate
            || (f.pads == Pads::One && slow);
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
        let target =
            if (margin <= 0. || self.one_sided || self.timing_glitches > 0) && !slow && !absent {
                5_f32.copysign(rotor_speed)
            } else {
                0.
            };
        let step = 3. * s.dt;
        self.pushback += crate::clamp_f32(target - self.pushback, -step, step);
        let optional_assistance = if absent
            || self.pushback.abs() > f32::EPSILON
            || self.one_sided
            || self.timing_glitches > 0
        {
            0.
        } else {
            margin
        };
        let mut control_sample = s;
        if self.timing_glitches > 0 {
            control_sample.dt = crate::clamp_f32(control_sample.dt, 0.0005, 0.003);
        }
        let output = self
            .session
            .controller
            .control(
                control_sample,
                f.vertical,
                bounds,
                !absent,
                optional_assistance,
                self.pushback,
                f.roll,
            )
            .ok_or(Stop::Sensor)?;
        if self.timing_glitches > 0 {
            return Ok(Decision::Request(crate::clamp_f32(output, -2.0, 2.0)));
        }
        Ok(Decision::Request(output))
    }
}
