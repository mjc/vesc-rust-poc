//! Pluggable vehicle engagement policies and profile-preserving lifecycle.
//!
//! Separates Onewheel footpad engagement from direct-drive EUC engagement while
//! sharing freshness, monotonic-gap, protection, generation, and static
//! [`BoardParams`] preservation invariants. Direct-drive EUC callers never
//! synthesize `Pads::Both`.

use vescpkg_rs_units::{Acceleration, Angle, Current, Speed};

use crate::balance::Observation;
use crate::lifecycle::{Decision, Pads, Protection, Stop};
use crate::ride::{BoardParams, Ride};
use crate::{SystemInstant, TickDuration};

const MOUNT_PITCH_MAX_DEG: f32 = 5.0;
const MOUNT_ROLL_MAX_DEG: f32 = 12.0;
const RIDE_ATTITUDE_MAX_DEG: f32 = 45.0;
const LOW_SPEED_RELEASE_MPS: f32 = 0.5;
const DEFAULT_MAX_AGE: TickDuration = TickDuration::from_ticks(40);
const DEFAULT_MAX_GAP: TickDuration = TickDuration::from_ticks(30);

/// Lift switch state reported by a direct-drive EUC.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EucLiftSwitch {
    /// Wheel is on the ground.
    Grounded,
    /// Lift handle/switch indicates the wheel is lifted.
    Lifted,
    /// Switch reading is missing, contradictory, or out of range.
    Invalid,
}

/// Operating mode switch state reported by a direct-drive EUC.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EucModeSwitch {
    /// Active ride mode.
    Ride,
    /// Walk-assist / trolley mode (distinct from active ride engagement).
    Trolley,
    /// Powered off / motor-off transport.
    Off,
    /// Switch reading is invalid.
    Invalid,
}

/// Typed direct-drive EUC engagement evidence, with no footpad representation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct EucEngagement {
    /// Lift switch state.
    pub lift: EucLiftSwitch,
    /// Operating mode switch state.
    pub mode: EucModeSwitch,
    /// Independent upright detector confirmation.
    pub upright_confirmed: bool,
    /// Power-latch / safety-relay health confirmation.
    pub power_latch_ok: bool,
}

/// Result of evaluating a vehicle's engagement evidence for one frame.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EngagementStatus {
    /// Not engaged; motor output must remain released.
    Disengaged,
    /// Waiting for engagement criteria (e.g., upright settle or both zones).
    Arming,
    /// Active balance control is engaged.
    Engaged,
    /// Explicit trolley walk-assist state, distinct from active ride control.
    TrolleyAssist,
    /// Engagement fault requiring reset and re-arming.
    Fault(Stop),
}

/// Vehicle-specific engagement state machine.
pub trait EngagementPolicy {
    /// Typed engagement evidence accepted by this policy.
    type Evidence: Copy;

    /// Evaluate evidence and kinematics to update internal engagement state.
    fn evaluate(
        &mut self,
        evidence: Self::Evidence,
        speed: Speed,
        pitch: Angle,
        roll: Angle,
        now: SystemInstant,
    ) -> EngagementStatus;

    /// Return the policy to its initial disengaged/locked state.
    fn reset(&mut self);
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
enum FootpadPhase {
    #[default]
    Locked,
    Ready,
    Engaged,
}

/// Onewheel footpad engagement policy.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct BoardFootpadPolicy {
    phase: FootpadPhase,
}

impl BoardFootpadPolicy {
    /// Create a fresh locked footpad policy requiring pad release before arming.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            phase: FootpadPhase::Locked,
        }
    }
}

impl EngagementPolicy for BoardFootpadPolicy {
    type Evidence = Pads;

    fn evaluate(
        &mut self,
        evidence: Pads,
        speed: Speed,
        pitch: Angle,
        roll: Angle,
        _now: SystemInstant,
    ) -> EngagementStatus {
        if !speed.is_finite() || !pitch.is_finite() || !roll.is_finite() {
            self.reset();
            return EngagementStatus::Fault(Stop::Sensor);
        }
        let low_speed = speed.abs() <= Speed::from_meters_per_second(LOW_SPEED_RELEASE_MPS);
        let pitch_deg = pitch.as_degrees().abs();
        let roll_deg = roll.as_degrees().abs();

        match evidence {
            Pads::Invalid => {
                self.reset();
                EngagementStatus::Fault(Stop::Contact)
            }
            Pads::Released => match self.phase {
                FootpadPhase::Locked | FootpadPhase::Ready => {
                    if low_speed {
                        self.phase = FootpadPhase::Ready;
                    }
                    EngagementStatus::Disengaged
                }
                FootpadPhase::Engaged => {
                    if low_speed {
                        self.phase = FootpadPhase::Ready;
                        EngagementStatus::Disengaged
                    } else {
                        self.reset();
                        EngagementStatus::Fault(Stop::Contact)
                    }
                }
            },
            Pads::One => match self.phase {
                FootpadPhase::Engaged if !low_speed => {
                    if pitch_deg <= RIDE_ATTITUDE_MAX_DEG && roll_deg <= RIDE_ATTITUDE_MAX_DEG {
                        EngagementStatus::Engaged
                    } else {
                        self.reset();
                        EngagementStatus::Fault(Stop::Attitude)
                    }
                }
                FootpadPhase::Engaged => {
                    self.reset();
                    EngagementStatus::Disengaged
                }
                FootpadPhase::Locked | FootpadPhase::Ready => EngagementStatus::Arming,
            },
            Pads::Both => match self.phase {
                FootpadPhase::Locked => EngagementStatus::Disengaged,
                FootpadPhase::Ready => {
                    if pitch_deg <= MOUNT_PITCH_MAX_DEG && roll_deg <= MOUNT_ROLL_MAX_DEG {
                        self.phase = FootpadPhase::Engaged;
                        EngagementStatus::Engaged
                    } else {
                        EngagementStatus::Arming
                    }
                }
                FootpadPhase::Engaged => {
                    if pitch_deg <= RIDE_ATTITUDE_MAX_DEG && roll_deg <= RIDE_ATTITUDE_MAX_DEG {
                        EngagementStatus::Engaged
                    } else {
                        self.reset();
                        EngagementStatus::Fault(Stop::Attitude)
                    }
                }
            },
            Pads::Indeterminate => match self.phase {
                FootpadPhase::Engaged => {
                    self.reset();
                    EngagementStatus::Fault(Stop::Contact)
                }
                FootpadPhase::Locked | FootpadPhase::Ready => EngagementStatus::Arming,
            },
        }
    }

    fn reset(&mut self) {
        self.phase = FootpadPhase::Locked;
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
enum EucPhase {
    #[default]
    Disengaged,
    Engaged,
}

/// Direct-drive EUC engagement policy requiring zero footpad inputs.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct EucEngagementPolicy {
    mount_pitch_max: Angle,
    mount_roll_max: Angle,
    lift_disengage_max_speed: Speed,
    phase: EucPhase,
}

impl EucEngagementPolicy {
    /// Conservative rigid-chassis exploration defaults (not a measured hardware spec).
    #[must_use]
    pub const fn default_rigid() -> Self {
        Self {
            mount_pitch_max: Angle::from_degrees(MOUNT_PITCH_MAX_DEG),
            mount_roll_max: Angle::from_degrees(MOUNT_ROLL_MAX_DEG),
            lift_disengage_max_speed: Speed::from_meters_per_second(LOW_SPEED_RELEASE_MPS),
            phase: EucPhase::Disengaged,
        }
    }

    /// Construct with validated finite non-negative mount and lift-disengage thresholds.
    #[must_use]
    pub fn new(
        mount_pitch_max: Angle,
        mount_roll_max: Angle,
        lift_disengage_max_speed: Speed,
    ) -> Option<Self> {
        if mount_pitch_max.is_finite()
            && mount_roll_max.is_finite()
            && lift_disengage_max_speed.is_finite()
            && mount_pitch_max >= Angle::ZERO
            && mount_roll_max >= Angle::ZERO
            && lift_disengage_max_speed >= Speed::ZERO
        {
            Some(Self {
                mount_pitch_max,
                mount_roll_max,
                lift_disengage_max_speed,
                phase: EucPhase::Disengaged,
            })
        } else {
            None
        }
    }

    /// Maximum wheel speed at which lift-switch activation disengages cleanly without faulting.
    #[must_use]
    pub const fn lift_disengage_max_speed(self) -> Speed {
        self.lift_disengage_max_speed
    }
}

impl Default for EucEngagementPolicy {
    fn default() -> Self {
        Self::default_rigid()
    }
}

impl EngagementPolicy for EucEngagementPolicy {
    type Evidence = EucEngagement;

    fn evaluate(
        &mut self,
        evidence: EucEngagement,
        speed: Speed,
        pitch: Angle,
        roll: Angle,
        _now: SystemInstant,
    ) -> EngagementStatus {
        if !speed.is_finite() || !pitch.is_finite() || !roll.is_finite() {
            self.reset();
            return EngagementStatus::Fault(Stop::Sensor);
        }
        if !evidence.power_latch_ok
            || evidence.lift == EucLiftSwitch::Invalid
            || evidence.mode == EucModeSwitch::Invalid
        {
            self.reset();
            return EngagementStatus::Fault(Stop::Contact);
        }
        if evidence.mode == EucModeSwitch::Off {
            self.reset();
            return EngagementStatus::Disengaged;
        }
        if evidence.lift == EucLiftSwitch::Lifted {
            let was_engaged = self.phase == EucPhase::Engaged;
            self.reset();
            if was_engaged && speed.abs() > self.lift_disengage_max_speed {
                return EngagementStatus::Fault(Stop::Contact);
            }
            return EngagementStatus::Disengaged;
        }
        if evidence.mode == EucModeSwitch::Trolley {
            self.reset();
            return EngagementStatus::TrolleyAssist;
        }

        let pitch_deg = pitch.as_degrees().abs();
        let roll_deg = roll.as_degrees().abs();
        match self.phase {
            EucPhase::Engaged => {
                if pitch_deg <= RIDE_ATTITUDE_MAX_DEG && roll_deg <= RIDE_ATTITUDE_MAX_DEG {
                    EngagementStatus::Engaged
                } else {
                    self.reset();
                    EngagementStatus::Fault(Stop::Attitude)
                }
            }
            EucPhase::Disengaged => {
                if evidence.upright_confirmed
                    && pitch_deg <= self.mount_pitch_max.as_degrees()
                    && roll_deg <= self.mount_roll_max.as_degrees()
                {
                    self.phase = EucPhase::Engaged;
                    EngagementStatus::Engaged
                } else {
                    EngagementStatus::Arming
                }
            }
        }
    }

    fn reset(&mut self) {
        self.phase = EucPhase::Disengaged;
    }
}

/// A vehicle observation paired with its engagement evidence and independent protection status.
#[derive(Clone, Copy, Debug)]
pub struct VehicleFrame<E> {
    /// Deck or chassis attitude and motor observation.
    pub sample: Observation,
    /// Gravity-removed world vertical acceleration.
    pub vertical: Acceleration,
    /// Roll angle.
    pub roll: Angle,
    /// Acquisition timestamp on the wrapping 10 kHz clock.
    pub acquired: SystemInstant,
    /// Vehicle-specific engagement evidence (e.g., [`Pads`] or [`EucEngagement`]).
    pub evidence: E,
    /// Independent electrical and traction protection decision.
    pub protection: Protection,
}

/// Shared freshness, generation, and profile-preserving lifecycle parameterized by policy.
#[derive(Clone, Copy, Debug)]
pub struct VehicleLifecycle<P: EngagementPolicy> {
    params: BoardParams,
    policy: P,
    ride: Ride,
    generation: u32,
    last_acquired: Option<SystemInstant>,
    max_age: TickDuration,
    max_gap: TickDuration,
}

impl<P: EngagementPolicy> VehicleLifecycle<P> {
    /// Create a vehicle lifecycle preserving `params` across all stops and expiries.
    #[must_use]
    pub const fn new(params: BoardParams, policy: P) -> Self {
        Self {
            params,
            policy,
            ride: Ride::with_params(params),
            generation: 0,
            last_acquired: None,
            max_age: DEFAULT_MAX_AGE,
            max_gap: DEFAULT_MAX_GAP,
        }
    }

    /// Configured static vehicle parameters, preserved across stops and expiry.
    #[must_use]
    pub const fn params(&self) -> BoardParams {
        self.params
    }

    /// Read-only view of the active balance controller.
    #[must_use]
    pub const fn ride(&self) -> &Ride {
        &self.ride
    }

    /// Monotonic generation counter incremented on every stop or expiry.
    #[must_use]
    pub const fn generation(&self) -> u32 {
        self.generation
    }

    /// Expire dynamic controller state while preserving static vehicle parameters.
    pub fn expire(&mut self, _now: SystemInstant) {
        self.stop();
    }

    /// Stop output, increment generation, reset engagement policy, and clear dynamic ride history.
    pub fn stop(&mut self) {
        self.generation = self.generation.wrapping_add(1);
        self.policy.reset();
        self.ride.clear();
        self.last_acquired = None;
    }

    /// Validate timing/protection, evaluate engagement policy, and advance balance control.
    pub fn tick(&mut self, frame: VehicleFrame<P::Evidence>, now: SystemInstant) -> Decision {
        let age = now.checked_duration_since(frame.acquired);
        let gap = match self.last_acquired {
            Some(last) => frame.acquired.checked_duration_since(last),
            None => Some(TickDuration::from_ticks(1)),
        };
        if age.is_none_or(|value| value > self.max_age)
            || gap.is_none_or(|value| value == TickDuration::ZERO || value > self.max_gap)
        {
            self.stop();
            return Decision::Stopped(Stop::Timing);
        }
        self.last_acquired = Some(frame.acquired);

        let status = self.policy.evaluate(
            frame.evidence,
            frame.sample.speed,
            frame.sample.pitch,
            frame.roll,
            now,
        );

        match frame.protection {
            Protection::Blocked(limit) => {
                self.stop();
                Decision::Stopped(Stop::Limit(limit))
            }
            Protection::Unloaded => match status {
                EngagementStatus::Engaged => Decision::Request(Current::ZERO),
                EngagementStatus::Disengaged | EngagementStatus::TrolleyAssist => {
                    self.ride.clear();
                    Decision::Waiting
                }
                EngagementStatus::Arming => {
                    self.ride.clear();
                    Decision::Ready
                }
                EngagementStatus::Fault(stop) => {
                    self.stop();
                    Decision::Stopped(stop)
                }
            },
            Protection::Available(bounds) => match status {
                EngagementStatus::Engaged => {
                    if let Some(current) = self.ride.update(frame.sample, frame.vertical, bounds) {
                        Decision::Request(current)
                    } else {
                        self.stop();
                        Decision::Stopped(Stop::Sensor)
                    }
                }
                EngagementStatus::Disengaged | EngagementStatus::TrolleyAssist => {
                    self.ride.clear();
                    Decision::Waiting
                }
                EngagementStatus::Arming => {
                    self.ride.clear();
                    Decision::Ready
                }
                EngagementStatus::Fault(stop) => {
                    self.stop();
                    Decision::Stopped(stop)
                }
            },
        }
    }
}

#[cfg(test)]
mod tests {
    use vescpkg_rs_units::{Acceleration, Angle, AngularVelocity, Current, Speed, VescSeconds};

    use super::{
        BoardFootpadPolicy, EngagementPolicy, EngagementStatus, EucEngagement, EucEngagementPolicy,
        EucLiftSwitch, EucModeSwitch, VehicleFrame, VehicleLifecycle,
    };
    use crate::SystemInstant;
    use crate::balance::{Bounds, Observation};
    use crate::lifecycle::{Decision, Pads, Protection, RollingLimit, Stop};
    use crate::ride::BoardParams;

    fn level_obs(speed_mps: f32, pitch_deg: f32) -> Observation {
        Observation {
            pitch: Angle::from_degrees(pitch_deg),
            rate: AngularVelocity::ZERO,
            iq: Current::ZERO,
            speed: Speed::from_meters_per_second(speed_mps),
            dt: VescSeconds::from_seconds(0.002),
        }
    }

    fn bounds_40a() -> Bounds {
        Bounds::parse(-40.0, 40.0).expect("valid bounds")
    }

    fn euc_ride_grounded() -> EucEngagement {
        EucEngagement {
            lift: EucLiftSwitch::Grounded,
            mode: EucModeSwitch::Ride,
            upright_confirmed: true,
            power_latch_ok: true,
        }
    }

    #[test]
    fn board_footpad_policy_preserves_release_mount_and_low_speed_dismount() {
        let mut policy = BoardFootpadPolicy::new();
        let t = SystemInstant::from_ticks(100);

        // Must see release before mounting.
        assert_eq!(
            policy.evaluate(Pads::Both, Speed::ZERO, Angle::ZERO, Angle::ZERO, t),
            EngagementStatus::Disengaged
        );
        assert_eq!(
            policy.evaluate(Pads::Released, Speed::ZERO, Angle::ZERO, Angle::ZERO, t),
            EngagementStatus::Disengaged
        );
        assert_eq!(
            policy.evaluate(Pads::Both, Speed::ZERO, Angle::ZERO, Angle::ZERO, t),
            EngagementStatus::Engaged
        );
        // Single pad while rolling stays engaged.
        assert_eq!(
            policy.evaluate(
                Pads::One,
                Speed::from_meters_per_second(2.0),
                Angle::ZERO,
                Angle::ZERO,
                t
            ),
            EngagementStatus::Engaged
        );
        // Low-speed release disengages cleanly without faulting.
        assert_eq!(
            policy.evaluate(
                Pads::Released,
                Speed::from_meters_per_second(0.1),
                Angle::ZERO,
                Angle::ZERO,
                t
            ),
            EngagementStatus::Disengaged
        );
        // Invalid pads fail closed.
        assert_eq!(
            policy.evaluate(Pads::Invalid, Speed::ZERO, Angle::ZERO, Angle::ZERO, t),
            EngagementStatus::Fault(Stop::Contact)
        );
    }

    #[test]
    fn euc_policy_requires_no_pads_handles_lift_trolley_and_fail_closed_faults() {
        let mut policy = EucEngagementPolicy::default_rigid();
        let t = SystemInstant::from_ticks(100);

        assert_eq!(
            policy.evaluate(
                euc_ride_grounded(),
                Speed::ZERO,
                Angle::ZERO,
                Angle::ZERO,
                t
            ),
            EngagementStatus::Engaged
        );
        // Stationary lift disengages cleanly without faulting.
        assert_eq!(
            policy.evaluate(
                EucEngagement {
                    lift: EucLiftSwitch::Lifted,
                    ..euc_ride_grounded()
                },
                Speed::from_meters_per_second(0.1),
                Angle::ZERO,
                Angle::ZERO,
                t
            ),
            EngagementStatus::Disengaged
        );
        // Re-engage, then trigger lift at high speed -> fail closed.
        assert_eq!(
            policy.evaluate(
                euc_ride_grounded(),
                Speed::ZERO,
                Angle::ZERO,
                Angle::ZERO,
                t
            ),
            EngagementStatus::Engaged
        );
        assert_eq!(
            policy.evaluate(
                EucEngagement {
                    lift: EucLiftSwitch::Lifted,
                    ..euc_ride_grounded()
                },
                Speed::from_meters_per_second(3.0),
                Angle::ZERO,
                Angle::ZERO,
                t
            ),
            EngagementStatus::Fault(Stop::Contact)
        );
        // Trolley mode is explicitly separate from ride engagement.
        assert_eq!(
            policy.evaluate(
                EucEngagement {
                    mode: EucModeSwitch::Trolley,
                    ..euc_ride_grounded()
                },
                Speed::ZERO,
                Angle::ZERO,
                Angle::ZERO,
                t
            ),
            EngagementStatus::TrolleyAssist
        );
        // Lost power latch or invalid switches fail closed.
        assert_eq!(
            policy.evaluate(
                EucEngagement {
                    power_latch_ok: false,
                    ..euc_ride_grounded()
                },
                Speed::ZERO,
                Angle::ZERO,
                Angle::ZERO,
                t
            ),
            EngagementStatus::Fault(Stop::Contact)
        );
        assert_eq!(
            policy.evaluate(
                EucEngagement {
                    lift: EucLiftSwitch::Invalid,
                    ..euc_ride_grounded()
                },
                Speed::ZERO,
                Angle::ZERO,
                Angle::ZERO,
                t
            ),
            EngagementStatus::Fault(Stop::Contact)
        );
    }

    #[test]
    fn vehicle_lifecycle_preserves_custom_euc_profile_across_stops_and_expiry() {
        let profile = BoardParams::synthetic_euc_exploration();
        let mut lifecycle = VehicleLifecycle::new(profile, EucEngagementPolicy::default_rigid());

        let first = lifecycle.tick(
            VehicleFrame {
                sample: level_obs(0.0, 2.0),
                vertical: Acceleration::ZERO,
                roll: Angle::ZERO,
                acquired: SystemInstant::from_ticks(1_000),
                evidence: euc_ride_grounded(),
                protection: Protection::Available(bounds_40a()),
            },
            SystemInstant::from_ticks(1_010),
        );
        assert!(matches!(first, Decision::Request(_)));
        assert_eq!(lifecycle.params(), profile);
        assert_eq!(lifecycle.generation(), 0);

        // Protection block stops output, increments generation, clears ride history, preserves profile.
        let blocked = lifecycle.tick(
            VehicleFrame {
                sample: level_obs(0.0, 2.0),
                vertical: Acceleration::ZERO,
                roll: Angle::ZERO,
                acquired: SystemInstant::from_ticks(1_020),
                evidence: euc_ride_grounded(),
                protection: Protection::Blocked(RollingLimit::OverVoltage),
            },
            SystemInstant::from_ticks(1_030),
        );
        assert_eq!(
            blocked,
            Decision::Stopped(Stop::Limit(RollingLimit::OverVoltage))
        );
        assert_eq!(lifecycle.generation(), 1);
        assert_eq!(lifecycle.params(), profile);
        assert_eq!(lifecycle.ride().last_equilibrium(), Current::ZERO);

        // Expiry preserves profile and clears dynamic state.
        lifecycle.expire(SystemInstant::from_ticks(5_000));
        assert_eq!(lifecycle.generation(), 2);
        assert_eq!(lifecycle.params(), profile);

        // Stale frame fails with Stop::Timing while keeping profile intact.
        let stale = lifecycle.tick(
            VehicleFrame {
                sample: level_obs(0.0, 1.0),
                vertical: Acceleration::ZERO,
                roll: Angle::ZERO,
                acquired: SystemInstant::from_ticks(5_000),
                evidence: euc_ride_grounded(),
                protection: Protection::Available(bounds_40a()),
            },
            SystemInstant::from_ticks(5_100),
        );
        assert_eq!(stale, Decision::Stopped(Stop::Timing));
        assert_eq!(lifecycle.generation(), 3);
        assert_eq!(lifecycle.params(), profile);
    }
}
