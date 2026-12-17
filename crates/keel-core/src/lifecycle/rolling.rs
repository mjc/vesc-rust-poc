//! Rolling engagement and heel lift. Has no firmware or motor access.
use super::{
    Decision, Frame, IMU_PERIOD, MAX_IQ, Protection, RollingLimit, Stop, TimingOutcome, ValidPads,
    parse_bounded_current, parse_bounded_rate, parse_finite_acceleration, parse_finite_angle,
    parse_finite_speed,
};
use crate::balance::{Bounds, Observation};
use crate::ride::{Assistance, BoardParams, ContactInput, ControlContext, EquilibriumMode, Ride};
use crate::{SystemInstant, TickDuration};
use vescpkg_rs_units::{Acceleration, Angle, Current, Ratio, Speed, VescSeconds};

mod timing {
    use core::ops::RangeInclusive;

    use crate::TickDuration;
    use vescpkg_rs_units::{Current, VescSeconds};

    pub(super) const INITIAL_GAP: TickDuration = TickDuration::from_ticks(20);
    pub(super) const MAX_CLEAN_AGE: TickDuration = TickDuration::from_ticks(40);
    pub(super) const MIN_GAP: TickDuration = TickDuration::from_ticks(5);
    pub(super) const MAX_CLEAN_GAP: TickDuration = TickDuration::from_ticks(30);
    pub(super) const MAX_GLITCH_AGE: TickDuration = TickDuration::from_ticks(80);
    pub(super) const MAX_GLITCH_GAP: TickDuration = TickDuration::from_ticks(100);
    pub(super) const GLITCH_DT_RANGE: RangeInclusive<VescSeconds> =
        VescSeconds::from_seconds(0.0005)..=VescSeconds::from_seconds(0.010);
    pub(super) const MAX_GLITCH_STREAK: u8 = 2;
    pub(super) const GLITCH_MAX_CURRENT: Current = Current::from_amps(2.0);
    pub(super) const UNLOADED_HOLD: TickDuration = TickDuration::from_ticks(1_500);
}

mod engagement {
    use crate::TickDuration;
    use vescpkg_rs_units::{Angle, Speed};

    pub(super) const RELEASE_HOLD: TickDuration = TickDuration::from_ticks(1_000);
    pub(super) const SETTLE_HOLD: TickDuration = TickDuration::from_ticks(1_500);
    pub(super) const CONTACT_LOSS_HOLD: TickDuration = TickDuration::from_ticks(2_500);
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
    vertical: Acceleration,
    roll: Angle,
    acquired: SystemInstant,
    pads: ValidPads,
    bounds: Bounds,
    margin: Ratio,
    timing: TimingOutcome,
}

fn classify_timing(
    age: TickDuration,
    gap: TickDuration,
    dt: VescSeconds,
) -> Result<TimingOutcome, Stop> {
    if age > timing::MAX_GLITCH_AGE {
        return Err(Stop::Timing);
    }
    if !(timing::MIN_GAP..=timing::MAX_GLITCH_GAP).contains(&gap) {
        return Err(Stop::Timing);
    }
    if !timing::GLITCH_DT_RANGE.contains(&dt) {
        return Err(Stop::Timing);
    }
    if age <= timing::MAX_CLEAN_AGE && gap <= timing::MAX_CLEAN_GAP && IMU_PERIOD.contains(&dt) {
        Ok(TimingOutcome::Clean)
    } else {
        Ok(TimingOutcome::ToleratedGlitch)
    }
}

fn classify_contact(
    pads: ValidPads,
    speed_band: SpeedBand,
    pitch: Angle,
    rotor_speed: Speed,
) -> RollingContact {
    match (pads, speed_band) {
        (ValidPads::Both, _) | (ValidPads::One, SpeedBand::Moving) => RollingContact::Present,
        (ValidPads::Released, SpeedBand::Slow)
            if pitch.abs() > attitude::TAIL_DROP_PITCH
                && pitch.as_radians() * rotor_speed.as_meters_per_second() < 0.0 =>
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
    if frame.sample.pitch.abs() >= engagement::MAX_SETTLE_PITCH {
        return EngageReadiness::Waiting;
    }
    if frame.roll.abs() >= engagement::MAX_SETTLE_ROLL {
        return EngageReadiness::Waiting;
    }
    if frame.sample.rate.as_radians_per_second().abs() > engagement::MAX_SETTLE_RATE_RAD_S {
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

#[derive(Clone, Copy, Debug, Default)]
struct EngagedState {
    contact_lost: Option<SystemInstant>,
    pushback: Angle,
    authority: AuthorityState,
    unloaded_since: Option<SystemInstant>,
}

#[derive(Clone, Copy, Default)]
enum Phase {
    #[default]
    Locked,
    Releasing(SystemInstant),
    Ready,
    Settling(SystemInstant),
    Engaged(EngagedState),
}

/// One acquisition stream, including release and remount after an interruption.
#[derive(Default)]
pub struct Rolling {
    phase: Phase,
    last_acquired: Option<SystemInstant>,
    last_arrival: Option<SystemInstant>,
    controller: Ride,
    timing_glitches: u8,
}

impl Rolling {
    /// Continuous loss of both contact zones required for a moving dismount.
    pub const CONTACT_LOSS_HOLD: TickDuration = engagement::CONTACT_LOSS_HOLD;

    /// Create a rolling session with the selected equilibrium torque strategy.
    #[must_use]
    pub fn with_mode(mode: EquilibriumMode) -> Self {
        Self::with_ride(Ride::new(mode))
    }

    /// Create a rolling session with a proven-valid board profile and transient load support enabled.
    #[must_use]
    pub fn with_params(params: BoardParams) -> Self {
        Self::with_ride(Ride::with_params(params).with_transient_support())
    }

    /// Board and rider configuration for this session.
    #[must_use]
    pub const fn params(&self) -> BoardParams {
        self.controller.params()
    }

    /// Create a rolling session with an explicit `Ride` configuration.
    #[must_use]
    pub const fn with_ride(ride: Ride) -> Self {
        Self {
            phase: Phase::Locked,
            last_acquired: None,
            last_arrival: None,
            controller: ride,
            timing_glitches: 0,
        }
    }

    /// The signed nose-up offset after rate limiting.
    #[must_use]
    pub const fn pushback(&self) -> Angle {
        match self.phase {
            Phase::Engaged(state) => state.pushback,
            Phase::Locked | Phase::Releasing(_) | Phase::Ready | Phase::Settling(_) => Angle::ZERO,
        }
    }

    /// The signed nose-up offset after rate limiting, in degrees.
    #[must_use]
    pub const fn pushback_deg(&self) -> f32 {
        self.pushback().as_degrees()
    }

    /// Last equilibrium current contribution.
    #[must_use]
    pub const fn equilibrium_current(&self) -> Current {
        self.controller.equilibrium_current()
    }

    /// Last equilibrium current contribution in amps.
    #[must_use]
    pub const fn equilibrium_amps(&self) -> f32 {
        self.controller.equilibrium_amps()
    }

    /// Last attitude PD demand before equilibrium summation.
    #[must_use]
    pub const fn attitude_current(&self) -> Current {
        self.controller.attitude_current()
    }

    /// Pitch reference used by the last validated ride command.
    #[must_use]
    pub const fn pitch_target(&self) -> Option<Angle> {
        self.controller.pitch_target()
    }

    /// Last attitude PD demand in amps before equilibrium summation.
    #[must_use]
    pub const fn attitude_amps(&self) -> f32 {
        self.controller.attitude_amps()
    }

    /// Estimated external longitudinal load normalized by nominal weight (`sin(grade)`).
    #[must_use]
    pub const fn estimated_grade(&self) -> f32 {
        self.controller.estimated_grade()
    }

    /// Whether current authority is available in only one direction.
    #[must_use]
    pub const fn one_sided_authority(&self) -> bool {
        match self.phase {
            Phase::Engaged(EngagedState {
                authority: AuthorityState::OneSided,
                ..
            }) => true,
            Phase::Engaged(EngagedState {
                authority: AuthorityState::Bidirectional,
                ..
            })
            | Phase::Locked
            | Phase::Releasing(_)
            | Phase::Ready
            | Phase::Settling(_) => false,
        }
    }

    /// Consume a paired observation. A stop revokes the proposal and all
    /// controller history. A new engagement needs fresh evidence of release.
    /// Margin runs from one in ordinary riding to zero at a warning limit.
    pub fn tick(&mut self, f: Frame, now: SystemInstant, margin: Ratio) -> Decision {
        let result = match f.protection {
            Protection::Unloaded => self.advance_unloaded(f, now),
            Protection::Blocked(reason) => Err(Stop::Limit(reason)),
            Protection::Available(bounds) => self.advance(f, bounds, now, margin),
        };
        match result {
            Ok(decision) => decision,
            Err(reason) => {
                *self = Self::with_ride(self.controller.cleared());
                Decision::Stopped(reason)
            }
        }
    }

    fn advance_unloaded(&mut self, f: Frame, now: SystemInstant) -> Result<Decision, Stop> {
        let Phase::Engaged(mut state) = self.phase else {
            return Err(Stop::Limit(RollingLimit::Unloaded));
        };
        self.validate_timing(f.acquired, f.sample.dt, now)?;
        let since = *state.unloaded_since.get_or_insert(now);
        if now.wrapping_duration_since(since) >= timing::UNLOADED_HOLD {
            return Err(Stop::Limit(RollingLimit::Unloaded));
        }
        self.phase = Phase::Engaged(state);
        self.controller.clear_pitch_target();
        Ok(Decision::Request(Current::ZERO))
    }

    /// Independent watchdog for a completely silent acquisition stream.
    pub fn expire(&mut self, now: SystemInstant) -> Option<Stop> {
        let (gap_limit, age_limit) = match self.phase {
            Phase::Engaged(_) if self.timing_glitches < timing::MAX_GLITCH_STREAK => (
                timing::MAX_GLITCH_GAP,
                TickDuration::from_ticks(
                    timing::MAX_GLITCH_GAP
                        .as_ticks()
                        .saturating_add(timing::MAX_GLITCH_AGE.as_ticks()),
                ),
            ),
            Phase::Locked
            | Phase::Releasing(_)
            | Phase::Ready
            | Phase::Settling(_)
            | Phase::Engaged(_) => (
                timing::MAX_CLEAN_GAP,
                TickDuration::from_ticks(
                    timing::MAX_CLEAN_GAP
                        .as_ticks()
                        .saturating_add(timing::MAX_CLEAN_AGE.as_ticks()),
                ),
            ),
        };
        let expired_arrival = self
            .last_arrival
            .is_some_and(|last| now.wrapping_duration_since(last) > gap_limit);
        let expired_acquired = self
            .last_acquired
            .is_some_and(|last| now.wrapping_duration_since(last) > age_limit);
        if expired_arrival || expired_acquired {
            *self = Self::with_ride(self.controller.cleared());
            Some(Stop::Timing)
        } else {
            None
        }
    }

    /// Access the configured `Ride` strategy and static posture settings.
    #[must_use]
    pub const fn ride(&self) -> &Ride {
        &self.controller
    }

    fn parse_frame(
        &mut self,
        f: Frame,
        bounds: Bounds,
        now: SystemInstant,
        margin: Ratio,
    ) -> Result<ValidatedRollingFrame, Stop> {
        let timing = self.validate_timing(f.acquired, f.sample.dt, now)?;
        let sample = Observation {
            pitch: parse_finite_angle(f.sample.pitch)?,
            rate: parse_bounded_rate(f.sample.rate)?,
            speed: parse_finite_speed(f.sample.speed)?,
            iq: parse_bounded_current(f.sample.iq, MAX_IQ)?,
            dt: f.sample.dt,
        };
        let roll = parse_finite_angle(f.roll)?;
        let vertical = parse_finite_acceleration(f.vertical)?;
        let pads = ValidPads::parse(f.pads)?;

        Ok(ValidatedRollingFrame {
            sample,
            vertical,
            roll,
            acquired: f.acquired,
            pads,
            bounds,
            margin,
            timing,
        })
    }

    fn validate_timing(
        &mut self,
        acquired: SystemInstant,
        dt: VescSeconds,
        now: SystemInstant,
    ) -> Result<TimingOutcome, Stop> {
        let age = now.wrapping_duration_since(acquired);
        let gap = self.last_acquired.map_or(timing::INITIAL_GAP, |last| {
            acquired.wrapping_duration_since(last)
        });
        let outcome = match classify_timing(age, gap, dt)? {
            TimingOutcome::Clean => {
                self.timing_glitches = 0;
                TimingOutcome::Clean
            }
            TimingOutcome::ToleratedGlitch => {
                if self.timing_glitches >= timing::MAX_GLITCH_STREAK {
                    return Err(Stop::Timing);
                }
                self.timing_glitches = self.timing_glitches.saturating_add(1);
                TimingOutcome::ToleratedGlitch
            }
        };
        self.last_acquired = Some(acquired);
        self.last_arrival = Some(now);
        Ok(outcome)
    }

    fn advance(
        &mut self,
        f: Frame,
        bounds: Bounds,
        now: SystemInstant,
        margin: Ratio,
    ) -> Result<Decision, Stop> {
        let frame = self.parse_frame(f, bounds, now, margin)?;
        match self.phase {
            Phase::Locked => self.advance_locked(frame),
            Phase::Releasing(since) => self.advance_releasing(frame, since),
            Phase::Ready => self.advance_ready(frame),
            Phase::Settling(since) => self.advance_settling(frame, since),
            Phase::Engaged(state) => self.advance_engaged(frame, state),
        }
    }

    fn advance_locked(&mut self, frame: ValidatedRollingFrame) -> Result<Decision, Stop> {
        self.advance_releasing(frame, frame.acquired)
    }

    fn advance_releasing(
        &mut self,
        frame: ValidatedRollingFrame,
        since: SystemInstant,
    ) -> Result<Decision, Stop> {
        let UnengagedReady::Ready = self.check_unengaged(frame.sample, frame.bounds)? else {
            return Ok(Decision::Waiting);
        };
        if frame.pads != ValidPads::Released {
            self.phase = Phase::Locked;
            return Ok(Decision::Waiting);
        }
        if frame.acquired.wrapping_duration_since(since) < engagement::RELEASE_HOLD {
            self.phase = Phase::Releasing(since);
            return Ok(Decision::Waiting);
        }
        self.phase = Phase::Ready;
        self.advance_ready(frame)
    }

    fn advance_ready(&mut self, frame: ValidatedRollingFrame) -> Result<Decision, Stop> {
        self.advance_settling(frame, frame.acquired)
    }

    fn advance_settling(
        &mut self,
        frame: ValidatedRollingFrame,
        since: SystemInstant,
    ) -> Result<Decision, Stop> {
        let UnengagedReady::Ready = self.check_unengaged(frame.sample, frame.bounds)? else {
            return Ok(Decision::Waiting);
        };
        let EngageReadiness::Ready = ready_to_engage(frame) else {
            self.phase = Phase::Ready;
            return Ok(Decision::Ready);
        };
        if frame.acquired.wrapping_duration_since(since) < engagement::SETTLE_HOLD {
            self.phase = Phase::Settling(since);
            return Ok(Decision::Settling);
        }
        self.advance_engaged(frame, EngagedState::default())
    }

    fn check_unengaged(
        &mut self,
        sample: Observation,
        bounds: Bounds,
    ) -> Result<UnengagedReady, Stop> {
        if !bounds.bidirectional() {
            return Err(Stop::Limit(RollingLimit::Bounds));
        }
        let rotor_speed = Speed::from_meters_per_second(
            (sample.speed.as_meters_per_second()
                - sample.rate.as_radians_per_second() * self.params().radius_m())
            .abs(),
        );
        if rotor_speed > engagement::MAX_UNENGAGED_ROTOR_SPEED {
            self.phase = Phase::Locked;
            return Ok(UnengagedReady::Hold);
        }
        Ok(UnengagedReady::Ready)
    }

    /// Attitude envelope for both balancing and post-dismount braking.
    #[must_use]
    pub fn within_attitude_limits(pitch: Angle, roll: Angle) -> bool {
        pitch.as_radians().abs() <= attitude::MAX_PITCH_RAD && roll.abs() <= attitude::MAX_ROLL
    }

    fn advance_engaged(
        &mut self,
        frame: ValidatedRollingFrame,
        mut state: EngagedState,
    ) -> Result<Decision, Stop> {
        let s = frame.sample;
        let params = self.params();
        if !Self::within_attitude_limits(s.pitch, frame.roll) {
            return Err(Stop::Attitude);
        }
        let rotor_speed = Speed::from_meters_per_second(
            s.speed.as_meters_per_second() - params.radius_m() * s.rate.as_radians_per_second(),
        );
        let speed_band = SpeedBand::from_rotor_speed(rotor_speed, params.heel_lift_speed());
        // Pitch is nose-down positive in Keel. A tail drop while rolling
        // forward has the opposite sign to rotor travel.
        let contact = classify_contact(frame.pads, speed_band, s.pitch, rotor_speed);
        match contact {
            RollingContact::TailDrop => return Err(Stop::Contact),
            RollingContact::Absent => {
                let since = *state.contact_lost.get_or_insert(frame.acquired);
                if frame.acquired.wrapping_duration_since(since) >= Self::CONTACT_LOSS_HOLD {
                    return Err(Stop::Contact);
                }
            }
            RollingContact::Present => {
                state.contact_lost = None;
            }
        }
        state.unloaded_since = None;
        let authority = AuthorityState::from_bounds(frame.bounds);
        state.authority = authority;
        // Shed optional terrain assistance before introducing a warning
        // reference. Do not command a direction from encoder noise at rest.
        let alert = RideAlert::classify(authority, frame.timing, frame.margin);
        let target = pushback_target(contact, speed_band, alert, rotor_speed);
        let step = pushback::SLEW_RATE_DEG_PER_S * s.dt.as_seconds();
        let next_deg = state.pushback.as_degrees()
            + crate::clamp_f32(
                target.as_degrees() - state.pushback.as_degrees(),
                -step,
                step,
            );
        state.pushback = Angle::from_degrees(next_deg);
        let ride_contact = contact_input(
            contact,
            authority,
            frame.timing,
            state.pushback,
            frame.margin,
        );
        let control_sample = match frame.timing {
            TimingOutcome::Clean => s,
            TimingOutcome::ToleratedGlitch => Observation {
                dt: s.dt.clamp(*IMU_PERIOD.start(), *IMU_PERIOD.end()),
                ..s
            },
        };
        self.phase = Phase::Engaged(state);
        let output = self
            .controller
            .control(
                control_sample,
                ControlContext {
                    vertical: frame.vertical,
                    roll: frame.roll,
                    contact: ride_contact,
                    bounds: frame.bounds,
                    pushback: state.pushback,
                },
            )
            .ok_or(Stop::Sensor)?;
        match frame.timing {
            TimingOutcome::Clean => Ok(Decision::Request(output)),
            TimingOutcome::ToleratedGlitch => Ok(Decision::Request(
                output.clamp(-timing::GLITCH_MAX_CURRENT, timing::GLITCH_MAX_CURRENT),
            )),
        }
    }
}
