//! Rolling engagement and heel lift. Has no firmware or motor access.
use super::{Decision, Fixture, Frame, Pads, Phase, Protection, Ride, Stop, TimingOutcome};
use crate::balance::Bounds;
use crate::ride::{Assistance, BoardParams, ContactInput, ControlContext, EquilibriumMode};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum RollingContact {
    Present,
    Absent,
    TailDrop,
}

fn classify_contact(pads: Pads, slow: bool, pitch: f32, rotor_speed: f32) -> RollingContact {
    match pads {
        Pads::One if slow => RollingContact::Absent,
        Pads::Both | Pads::One => RollingContact::Present,
        Pads::Released if slow && pitch.abs() > 14_f32.to_radians() && pitch * rotor_speed < 0. => {
            RollingContact::TailDrop
        }
        Pads::Released | Pads::Indeterminate | Pads::Invalid => RollingContact::Absent,
    }
}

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

    /// Create a rolling session with a proven-valid board profile.
    #[must_use]
    pub fn with_params(params: BoardParams) -> Self {
        Self::with_ride(Ride::with_params(params))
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
        if !self.session.phase.engaged() {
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
    ) -> Result<(Bounds, TimingOutcome), Stop> {
        let timing = self.validate_timing(f, now)?;
        let Protection::Available(bounds) = f.protection else {
            return Err(Stop::Limits);
        };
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
        Ok((bounds, timing))
    }

    fn validate_timing(&mut self, f: Frame, now: u32) -> Result<TimingOutcome, Stop> {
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
        let outcome = if clean {
            self.timing_glitches = 0;
            TimingOutcome::Clean
        } else {
            if !glitch || self.timing_glitches >= 2 {
                return Err(Stop::Timing);
            }
            self.timing_glitches += 1;
            TimingOutcome::ToleratedGlitch
        };
        self.session.last_acquired = Some(time);
        self.session.last_arrival = Some(now);
        Ok(outcome)
    }

    fn advance(&mut self, f: Frame, now: u32, margin: f32) -> Result<Decision, Stop> {
        let time = f.acquired_us;
        let (bounds, timing) = self.validate_frame(f, now, margin)?;
        match self.session.phase {
            Phase::Locked => self.advance_locked(f, time, margin, bounds, timing),
            Phase::Releasing(since) => {
                self.advance_releasing(f, time, since, margin, bounds, timing)
            }
            Phase::Ready => self.advance_ready(f, time, margin, bounds, timing),
            Phase::Settling(since) => self.advance_settling(f, time, since, margin, bounds, timing),
            Phase::Engaged => self.advance_engaged(f, time, margin, bounds, timing),
        }
    }

    fn advance_locked(
        &mut self,
        f: Frame,
        time: u32,
        margin: f32,
        bounds: Bounds,
        timing: TimingOutcome,
    ) -> Result<Decision, Stop> {
        self.advance_releasing(f, time, time, margin, bounds, timing)
    }

    fn advance_releasing(
        &mut self,
        f: Frame,
        time: u32,
        since: u32,
        margin: f32,
        bounds: Bounds,
        timing: TimingOutcome,
    ) -> Result<Decision, Stop> {
        if !self.check_unengaged(f, bounds)? {
            return Ok(Decision::Waiting);
        }
        if f.pads != Pads::Released {
            self.session.phase = Phase::Locked;
            return Ok(Decision::Waiting);
        }
        if time.wrapping_sub(since) < 100_000 {
            self.session.phase = Phase::Releasing(since);
            return Ok(Decision::Waiting);
        }
        self.session.phase = Phase::Ready;
        self.advance_ready(f, time, margin, bounds, timing)
    }

    fn advance_ready(
        &mut self,
        f: Frame,
        time: u32,
        margin: f32,
        bounds: Bounds,
        timing: TimingOutcome,
    ) -> Result<Decision, Stop> {
        self.advance_settling(f, time, time, margin, bounds, timing)
    }

    fn advance_settling(
        &mut self,
        f: Frame,
        time: u32,
        since: u32,
        margin: f32,
        bounds: Bounds,
        timing: TimingOutcome,
    ) -> Result<Decision, Stop> {
        if !self.check_unengaged(f, bounds)? {
            return Ok(Decision::Waiting);
        }
        if !Self::ready_to_engage(f, margin) {
            self.session.phase = Phase::Ready;
            return Ok(Decision::Ready);
        }
        if time.wrapping_sub(since) < 150_000 {
            self.session.phase = Phase::Settling(since);
            return Ok(Decision::Settling);
        }
        self.session.phase = Phase::Engaged;
        self.advance_engaged(f, time, margin, bounds, timing)
    }

    fn check_unengaged(&mut self, f: Frame, bounds: Bounds) -> Result<bool, Stop> {
        if !bounds.bidirectional() {
            return Err(Stop::Limits);
        }
        let params = self.params();
        if (f.sample.speed - f.sample.rate * params.radius_m()).abs() > 0.1 {
            self.session.phase = Phase::Locked;
            return Ok(false);
        }
        Ok(true)
    }

    fn ready_to_engage(f: Frame, margin: f32) -> bool {
        let s = f.sample;
        f.pads == Pads::Both
            && s.pitch.abs() <= 4_f32.to_radians()
            && f.roll.abs() <= 45_f32.to_radians()
            && s.rate.abs() <= 0.15
            && margin > 0.
    }

    fn advance_engaged(
        &mut self,
        f: Frame,
        time: u32,
        margin: f32,
        bounds: crate::balance::Bounds,
        timing: TimingOutcome,
    ) -> Result<Decision, Stop> {
        let s = f.sample;
        let params = self.params();
        if s.pitch.abs() > 0.27 || f.roll.abs() > 60_f32.to_radians() {
            return Err(Stop::Attitude);
        }
        let rotor_speed = s.speed - params.radius_m() * s.rate;
        let slow = rotor_speed.abs() < params.heel_lift_mps();
        // Pitch is nose-down positive in Keel. A tail drop while rolling
        // forward has the opposite sign to rotor travel.
        let contact = classify_contact(f.pads, slow, s.pitch, rotor_speed);
        if contact == RollingContact::TailDrop {
            return Err(Stop::Contact);
        }
        self.unloaded_since = None;
        self.one_sided = !bounds.bidirectional();
        let absent = contact == RollingContact::Absent;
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
        let target = if (margin <= 0. || self.one_sided || timing == TimingOutcome::ToleratedGlitch)
            && !slow
            && !absent
        {
            5_f32.copysign(rotor_speed)
        } else {
            0.
        };
        let step = 3. * s.dt;
        self.pushback += crate::clamp_f32(target - self.pushback, -step, step);
        let contact = if absent {
            ContactInput::Released
        } else if self.pushback.abs() > f32::EPSILON
            || self.one_sided
            || timing == TimingOutcome::ToleratedGlitch
        {
            ContactInput::Active(Assistance::Off)
        } else {
            ContactInput::Active(Assistance::from_factor(margin))
        };
        let mut control_sample = s;
        if timing == TimingOutcome::ToleratedGlitch {
            control_sample.dt = crate::clamp_f32(control_sample.dt, 0.0005, 0.003);
        }
        let output = self
            .session
            .controller
            .control(
                control_sample,
                ControlContext {
                    vertical: f.vertical,
                    bounds,
                    contact,
                    pushback_deg: self.pushback,
                    roll: f.roll,
                },
            )
            .ok_or(Stop::Sensor)?;
        if timing == TimingOutcome::ToleratedGlitch {
            return Ok(Decision::Request(crate::clamp_f32(output, -2.0, 2.0)));
        }
        Ok(Decision::Request(output))
    }
}
