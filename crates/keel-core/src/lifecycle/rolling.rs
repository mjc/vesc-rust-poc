//! Rolling engagement and heel lift. Has no firmware or motor access.
use super::{
    Decision, Fixture, Frame, IMU_PERIOD, MAX_IQ, MAX_RATE_RAD_S, Phase, Ride, Stop, TimingOutcome,
    ValidPads, parse_available_bounds, parse_bounded_abs, parse_finite_f32,
};
use crate::balance::{Bounds, Observation};
use crate::ride::{Assistance, BoardParams, ContactInput, ControlContext, EquilibriumMode};
use vescpkg_rs_units::{Angle, Ratio, Speed};

mod timing {
    use core::ops::RangeInclusive;
    use vescpkg_rs_units::Current;

    pub(super) const INITIAL_GAP_US: u32 = 2000;
    pub(super) const MAX_CLEAN_AGE_US: u32 = 4000;
    pub(super) const MIN_GAP_US: u32 = 500;
    pub(super) const MAX_CLEAN_GAP_US: u32 = 3000;
    pub(super) const MAX_GLITCH_AGE_US: u32 = 8000;
    pub(super) const MAX_GLITCH_GAP_US: u32 = 10_000;
    pub(super) const GLITCH_DT_RANGE: RangeInclusive<f32> = 0.0005..=0.010;
    pub(super) const MAX_GLITCH_STREAK: u8 = 2;
    pub(super) const GLITCH_MAX_CURRENT: Current = Current::from_amps(2.0);
    pub(super) const UNLOADED_HOLD_US: u32 = 150_000;
}

mod engagement {
    use vescpkg_rs_units::{Angle, Speed};

    pub(super) const RELEASE_HOLD_US: u32 = 100_000;
    pub(super) const SETTLE_HOLD_US: u32 = 150_000;
    pub(super) const CONTACT_LOSS_HOLD_US: u32 = 250_000;
    pub(super) const MAX_UNENGAGED_ROTOR_SPEED: Speed = Speed::from_meters_per_second(0.1);
    pub(super) const MAX_SETTLE_PITCH: Angle = Angle::from_degrees(4.0);
    pub(super) const MAX_SETTLE_ROLL: Angle = Angle::from_degrees(45.0);
    pub(super) const MAX_SETTLE_RATE_RAD_S: f32 = 0.15;
}

mod pushback {
    use vescpkg_rs_units::Angle;

    pub(super) const TARGET: Angle = Angle::from_degrees(5.0);
    pub(super) const SLEW_RATE_DEG_PER_S: f32 = 3.0;
}

mod attitude {
    use vescpkg_rs_units::Angle;

    pub(super) const MAX_PITCH_RAD: f32 = 0.27;
    pub(super) const MAX_ROLL: Angle = Angle::from_degrees(60.0);
    pub(super) const TAIL_DROP_PITCH: Angle = Angle::from_degrees(14.0);
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum RollingContact {
    Present,
    Absent,
    TailDrop,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum SpeedBand {
    Slow,
    Moving,
}

impl SpeedBand {
    fn from_rotor_speed(rotor_speed: Speed, heel_lift_threshold: Speed) -> Self {
        if rotor_speed.abs() < heel_lift_threshold {
            Self::Slow
        } else {
            Self::Moving
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
enum AuthorityState {
    #[default]
    Bidirectional,
    OneSided,
}

impl AuthorityState {
    const fn from_bounds(bounds: Bounds) -> Self {
        if bounds.bidirectional() {
            Self::Bidirectional
        } else {
            Self::OneSided
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum UnengagedReady {
    Hold,
    Ready,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum EngageReadiness {
    Waiting,
    Ready,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum RideAlert {
    Clear,
    Warning,
}

impl RideAlert {
    const fn classify(authority: AuthorityState, timing: TimingOutcome, margin: Ratio) -> Self {
        match (authority, timing) {
            (AuthorityState::Bidirectional, TimingOutcome::Clean) if !margin.is_zero() => {
                Self::Clear
            }
            (AuthorityState::Bidirectional, TimingOutcome::Clean)
            | (AuthorityState::OneSided, _)
            | (_, TimingOutcome::ToleratedGlitch) => Self::Warning,
        }
    }
}

#[derive(Clone, Copy, Debug)]
struct ValidatedRollingFrame {
    sample: Observation,
    vertical: f32,
    roll: Angle,
    acquired_us: u32,
    pads: ValidPads,
    bounds: Bounds,
    margin: Ratio,
    timing: TimingOutcome,
}

fn classify_timing(age_us: u32, gap_us: u32, dt: f32) -> Result<TimingOutcome, Stop> {
    if age_us > timing::MAX_GLITCH_AGE_US {
        return Err(Stop::Timing);
    }
    if !(timing::MIN_GAP_US..=timing::MAX_GLITCH_GAP_US).contains(&gap_us) {
        return Err(Stop::Timing);
    }
    if !timing::GLITCH_DT_RANGE.contains(&dt) {
        return Err(Stop::Timing);
    }
    if age_us <= timing::MAX_CLEAN_AGE_US
        && gap_us <= timing::MAX_CLEAN_GAP_US
        && IMU_PERIOD.contains(&dt)
    {
        Ok(TimingOutcome::Clean)
    } else {
        Ok(TimingOutcome::ToleratedGlitch)
    }
}

fn classify_contact(
    pads: ValidPads,
    speed_band: SpeedBand,
    pitch_rad: f32,
    rotor_speed: Speed,
) -> RollingContact {
    match (pads, speed_band) {
        (ValidPads::Both, _) | (ValidPads::One, SpeedBand::Moving) => RollingContact::Present,
        (ValidPads::Released, SpeedBand::Slow)
            if pitch_rad.abs() > attitude::TAIL_DROP_PITCH.as_radians()
                && pitch_rad * rotor_speed.as_meters_per_second() < 0.0 =>
        {
            RollingContact::TailDrop
        }
        (ValidPads::One, SpeedBand::Slow) | (ValidPads::Released | ValidPads::Indeterminate, _) => {
            RollingContact::Absent
        }
    }
}

fn ready_to_engage(frame: ValidatedRollingFrame) -> EngageReadiness {
    if frame.pads != ValidPads::Both {
        return EngageReadiness::Waiting;
    }
    if frame.sample.pitch.abs() > engagement::MAX_SETTLE_PITCH.as_radians() {
        return EngageReadiness::Waiting;
    }
    if frame.roll.abs() > engagement::MAX_SETTLE_ROLL {
        return EngageReadiness::Waiting;
    }
    if frame.sample.rate.abs() > engagement::MAX_SETTLE_RATE_RAD_S {
        return EngageReadiness::Waiting;
    }
    if frame.margin.is_zero() {
        return EngageReadiness::Waiting;
    }
    EngageReadiness::Ready
}

fn pushback_target(
    contact: RollingContact,
    speed_band: SpeedBand,
    alert: RideAlert,
    rotor_speed: Speed,
) -> Angle {
    match (contact, speed_band, alert) {
        (RollingContact::Present, SpeedBand::Moving, RideAlert::Warning) => Angle::from_degrees(
            pushback::TARGET
                .as_degrees()
                .copysign(rotor_speed.as_meters_per_second()),
        ),
        (RollingContact::Present, SpeedBand::Moving, RideAlert::Clear)
        | (RollingContact::Present, SpeedBand::Slow, _)
        | (RollingContact::Absent | RollingContact::TailDrop, _, _) => Angle::ZERO,
    }
}

fn contact_input(
    contact: RollingContact,
    authority: AuthorityState,
    timing: TimingOutcome,
    pushback: Angle,
    margin: Ratio,
) -> ContactInput {
    match (contact, authority, timing) {
        (RollingContact::Absent | RollingContact::TailDrop, _, _) => ContactInput::Released,
        (RollingContact::Present, AuthorityState::OneSided, _)
        | (RollingContact::Present, _, TimingOutcome::ToleratedGlitch) => {
            ContactInput::Active(Assistance::Off)
        }
        (RollingContact::Present, AuthorityState::Bidirectional, TimingOutcome::Clean) => {
            if pushback.abs().as_degrees() > f32::EPSILON {
                ContactInput::Active(Assistance::Off)
            } else {
                ContactInput::Active(Assistance::from_factor(margin.as_ratio()))
            }
        }
    }
}

/// One acquisition stream, including release and remount after an interruption.
#[derive(Default)]
pub struct Rolling {
    session: Fixture<Ride>,
    contact_lost: Option<u32>,
    pushback: Angle,
    authority: AuthorityState,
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
            pushback: Angle::ZERO,
            authority: AuthorityState::Bidirectional,
            timing_glitches: 0,
            unloaded_since: None,
        }
    }

    /// The signed nose-up offset after rate limiting, in degrees.
    #[must_use]
    pub const fn pushback_deg(&self) -> f32 {
        self.pushback.as_degrees()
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
        match self.authority {
            AuthorityState::Bidirectional => false,
            AuthorityState::OneSided => true,
        }
    }

    /// Hold a zero-current proposal during brief unloading, stopping after 150 ms.
    pub fn tick_unloaded(&mut self, f: Frame, now: u32) -> Decision {
        match self.session.phase {
            Phase::Engaged => {}
            Phase::Locked | Phase::Releasing(_) | Phase::Ready | Phase::Settling(_) => {
                return Decision::Stopped(Stop::Limits);
            }
        }
        if let Err(reason) = self.validate_timing(f.acquired_us, f.sample.dt, now) {
            *self = Self::with_ride(self.session.controller.cleared());
            return Decision::Stopped(reason);
        }
        let since = *self.unloaded_since.get_or_insert(now);
        if now.wrapping_sub(since) >= timing::UNLOADED_HOLD_US {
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

    fn parse_frame(
        &mut self,
        f: Frame,
        now: u32,
        margin: f32,
    ) -> Result<ValidatedRollingFrame, Stop> {
        let timing = self.validate_timing(f.acquired_us, f.sample.dt, now)?;
        let bounds = parse_available_bounds(f.protection)?;
        let sample = Observation {
            pitch: parse_finite_f32(f.sample.pitch)?,
            rate: parse_bounded_abs(f.sample.rate, MAX_RATE_RAD_S)?,
            speed: parse_finite_f32(f.sample.speed)?,
            iq: parse_bounded_abs(f.sample.iq, MAX_IQ.as_amps())?,
            dt: f.sample.dt,
        };
        let roll = Angle::from_radians(parse_finite_f32(f.roll)?);
        let vertical = parse_finite_f32(f.vertical)?;
        let pads = ValidPads::parse(f.pads)?;
        let margin = Ratio::from_ratio(margin).map_err(|_| Stop::Limits)?;

        Ok(ValidatedRollingFrame {
            sample,
            vertical,
            roll,
            acquired_us: f.acquired_us,
            pads,
            bounds,
            margin,
            timing,
        })
    }

    fn validate_timing(
        &mut self,
        acquired_us: u32,
        dt: f32,
        now: u32,
    ) -> Result<TimingOutcome, Stop> {
        let age_us = now.wrapping_sub(acquired_us);
        let gap_us = self
            .session
            .last_acquired
            .map_or(timing::INITIAL_GAP_US, |last| {
                acquired_us.wrapping_sub(last)
            });
        let outcome = match classify_timing(age_us, gap_us, dt)? {
            TimingOutcome::Clean => {
                self.timing_glitches = 0;
                TimingOutcome::Clean
            }
            TimingOutcome::ToleratedGlitch => {
                if self.timing_glitches >= timing::MAX_GLITCH_STREAK {
                    return Err(Stop::Timing);
                }
                self.timing_glitches += 1;
                TimingOutcome::ToleratedGlitch
            }
        };
        self.session.last_acquired = Some(acquired_us);
        self.session.last_arrival = Some(now);
        Ok(outcome)
    }

    fn advance(&mut self, f: Frame, now: u32, margin: f32) -> Result<Decision, Stop> {
        let frame = self.parse_frame(f, now, margin)?;
        match self.session.phase {
            Phase::Locked => self.advance_locked(frame),
            Phase::Releasing(since) => self.advance_releasing(frame, since),
            Phase::Ready => self.advance_ready(frame),
            Phase::Settling(since) => self.advance_settling(frame, since),
            Phase::Engaged => self.advance_engaged(frame),
        }
    }

    fn advance_locked(&mut self, frame: ValidatedRollingFrame) -> Result<Decision, Stop> {
        self.advance_releasing(frame, frame.acquired_us)
    }

    fn advance_releasing(
        &mut self,
        frame: ValidatedRollingFrame,
        since: u32,
    ) -> Result<Decision, Stop> {
        let UnengagedReady::Ready = self.check_unengaged(frame.sample, frame.bounds)? else {
            return Ok(Decision::Waiting);
        };
        if frame.pads != ValidPads::Released {
            self.session.phase = Phase::Locked;
            return Ok(Decision::Waiting);
        }
        if frame.acquired_us.wrapping_sub(since) < engagement::RELEASE_HOLD_US {
            self.session.phase = Phase::Releasing(since);
            return Ok(Decision::Waiting);
        }
        self.session.phase = Phase::Ready;
        self.advance_ready(frame)
    }

    fn advance_ready(&mut self, frame: ValidatedRollingFrame) -> Result<Decision, Stop> {
        self.advance_settling(frame, frame.acquired_us)
    }

    fn advance_settling(
        &mut self,
        frame: ValidatedRollingFrame,
        since: u32,
    ) -> Result<Decision, Stop> {
        let UnengagedReady::Ready = self.check_unengaged(frame.sample, frame.bounds)? else {
            return Ok(Decision::Waiting);
        };
        let EngageReadiness::Ready = ready_to_engage(frame) else {
            self.session.phase = Phase::Ready;
            return Ok(Decision::Ready);
        };
        if frame.acquired_us.wrapping_sub(since) < engagement::SETTLE_HOLD_US {
            self.session.phase = Phase::Settling(since);
            return Ok(Decision::Settling);
        }
        self.session.phase = Phase::Engaged;
        self.advance_engaged(frame)
    }

    fn check_unengaged(
        &mut self,
        sample: Observation,
        bounds: Bounds,
    ) -> Result<UnengagedReady, Stop> {
        if !bounds.bidirectional() {
            return Err(Stop::Limits);
        }
        let rotor_speed = Speed::from_meters_per_second(
            (sample.speed - sample.rate * self.params().radius_m()).abs(),
        );
        if rotor_speed > engagement::MAX_UNENGAGED_ROTOR_SPEED {
            self.session.phase = Phase::Locked;
            return Ok(UnengagedReady::Hold);
        }
        Ok(UnengagedReady::Ready)
    }

    fn advance_engaged(&mut self, frame: ValidatedRollingFrame) -> Result<Decision, Stop> {
        let s = frame.sample;
        let params = self.params();
        if s.pitch.abs() > attitude::MAX_PITCH_RAD || frame.roll.abs() > attitude::MAX_ROLL {
            return Err(Stop::Attitude);
        }
        let rotor_speed = Speed::from_meters_per_second(s.speed - params.radius_m() * s.rate);
        let speed_band = SpeedBand::from_rotor_speed(
            rotor_speed,
            Speed::from_meters_per_second(params.heel_lift_mps()),
        );
        // Pitch is nose-down positive in Keel. A tail drop while rolling
        // forward has the opposite sign to rotor travel.
        let contact = classify_contact(frame.pads, speed_band, s.pitch, rotor_speed);
        match contact {
            RollingContact::TailDrop => return Err(Stop::Contact),
            RollingContact::Absent => {
                let since = *self.contact_lost.get_or_insert(frame.acquired_us);
                if frame.acquired_us.wrapping_sub(since) >= engagement::CONTACT_LOSS_HOLD_US {
                    return Err(Stop::Contact);
                }
            }
            RollingContact::Present => {
                self.contact_lost = None;
            }
        }
        self.unloaded_since = None;
        let authority = AuthorityState::from_bounds(frame.bounds);
        self.authority = authority;
        // Shed optional terrain assistance before introducing a warning
        // reference. Do not command a direction from encoder noise at rest.
        let alert = RideAlert::classify(authority, frame.timing, frame.margin);
        let target = pushback_target(contact, speed_band, alert, rotor_speed);
        let step = pushback::SLEW_RATE_DEG_PER_S * s.dt;
        let next_deg = self.pushback.as_degrees()
            + crate::clamp_f32(
                target.as_degrees() - self.pushback.as_degrees(),
                -step,
                step,
            );
        self.pushback = Angle::from_degrees(next_deg);
        let ride_contact = contact_input(
            contact,
            authority,
            frame.timing,
            self.pushback,
            frame.margin,
        );
        let control_sample = match frame.timing {
            TimingOutcome::Clean => s,
            TimingOutcome::ToleratedGlitch => Observation {
                dt: crate::clamp_f32(s.dt, *IMU_PERIOD.start(), *IMU_PERIOD.end()),
                ..s
            },
        };
        let output = self
            .session
            .controller
            .control(
                control_sample,
                ControlContext {
                    vertical: frame.vertical,
                    bounds: frame.bounds,
                    contact: ride_contact,
                    pushback_deg: self.pushback.as_degrees(),
                    roll: frame.roll.as_radians(),
                },
            )
            .ok_or(Stop::Sensor)?;
        match frame.timing {
            TimingOutcome::Clean => Ok(Decision::Request(output)),
            TimingOutcome::ToleratedGlitch => {
                let limit = timing::GLITCH_MAX_CURRENT.as_amps();
                Ok(Decision::Request(crate::clamp_f32(output, -limit, limit)))
            }
        }
    }
}
