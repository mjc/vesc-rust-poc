//! Motion-domain semantic wrappers.

use crate::units::{Angle, Distance, Rpm, Speed, TachometerSteps};

/// Cumulative vehicle odometer reading in meters.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[repr(transparent)]
pub struct OdometerMeters(u64);

impl OdometerMeters {
    /// Create an odometer reading from meters.
    #[must_use]
    pub const fn from_meters(meters: u64) -> Self {
        Self(meters)
    }

    /// Return this odometer reading in meters.
    #[must_use]
    pub const fn as_meters(self) -> u64 {
        self.0
    }
}

/// Select whether a tachometer read preserves or resets firmware state.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TachometerReset {
    /// Read the current value without changing the firmware counter.
    Preserve,
    /// Read the current value and reset the firmware counter.
    Reset,
}

impl TachometerReset {
    /// Return the ABI reset flag for this semantic choice.
    #[must_use]
    pub const fn resets(self) -> bool {
        match self {
            Self::Preserve => false,
            Self::Reset => true,
        }
    }
}

/// Select whether cumulative energy counters preserve or reset firmware state.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EnergyCounterReset {
    /// Read the current counter without changing firmware state.
    Preserve,
    /// Read the current counter and reset it in firmware.
    Reset,
}

impl EnergyCounterReset {
    /// Return the ABI reset flag for this semantic choice.
    #[must_use]
    pub const fn resets(self) -> bool {
        match self {
            Self::Preserve => false,
            Self::Reset => true,
        }
    }
}

/// Select whether a PID-position offset update remains live-only or is stored.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PidPositionOffsetPersistence {
    /// Update the live value without persisting it to firmware configuration.
    Volatile,
    /// Update the live value and ask firmware to persist it.
    Persistent,
}

impl PidPositionOffsetPersistence {
    /// Return the ABI persistence flag for this semantic choice.
    #[must_use]
    pub const fn stores(self) -> bool {
        match self {
            Self::Volatile => false,
            Self::Persistent => true,
        }
    }
}

macro_rules! speed_type {
    ($name:ident, $doc:literal) => {
        #[doc = $doc]
        #[derive(Debug, Default, Clone, Copy, PartialEq, PartialOrd)]
        #[repr(transparent)]
        pub struct $name(Speed);

        impl $name {
            /// Zero speed in this domain.
            pub const ZERO: Self = Self(Speed::ZERO);

            /// Construct directly from meters per second.
            #[must_use]
            pub const fn from_meters_per_second(value: f32) -> Self {
                Self(Speed::from_meters_per_second(value))
            }

            /// Return the speed in meters per second.
            #[must_use]
            pub const fn as_meters_per_second(self) -> f32 {
                self.0.as_meters_per_second()
            }

            /// Construct directly from kilometers per hour.
            #[must_use]
            pub const fn from_kilometers_per_hour(value: f32) -> Self {
                Self(Speed::from_kilometers_per_hour(value))
            }

            /// Return the speed in kilometers per hour.
            #[must_use]
            pub const fn as_kilometers_per_hour(self) -> f32 {
                self.0.as_kilometers_per_hour()
            }

            /// Construct directly from miles per hour.
            #[must_use]
            pub const fn from_miles_per_hour(value: f32) -> Self {
                Self(Speed::from_miles_per_hour(value))
            }

            /// Return the speed in miles per hour.
            #[must_use]
            pub const fn as_miles_per_hour(self) -> f32 {
                self.0.as_miles_per_hour()
            }

            /// Wrap a generic speed with VESC-domain meaning.
            #[must_use]
            pub const fn new(speed: Speed) -> Self {
                Self(speed)
            }

            /// Return the typed speed without erasing it to a primitive.
            #[must_use]
            pub const fn speed(self) -> Speed {
                self.0
            }
        }
    };
}

macro_rules! distance_type {
    ($name:ident, $doc:literal) => {
        #[doc = $doc]
        #[derive(Debug, Default, Clone, Copy, PartialEq, PartialOrd)]
        #[repr(transparent)]
        pub struct $name(Distance);

        impl $name {
            /// Zero distance in this domain.
            pub const ZERO: Self = Self(Distance::ZERO);

            /// Construct directly from meters.
            #[must_use]
            pub const fn from_meters(meters: f32) -> Self {
                Self(Distance::from_meters(meters))
            }

            /// Return the distance in meters.
            #[must_use]
            pub const fn as_meters(self) -> f32 {
                self.0.as_meters()
            }

            /// Wrap a generic distance with VESC-domain meaning.
            #[must_use]
            pub const fn new(distance: Distance) -> Self {
                Self(distance)
            }

            /// Return the typed distance without erasing it to a primitive.
            #[must_use]
            pub const fn distance(self) -> Distance {
                self.0
            }
        }
    };
}

macro_rules! rpm_type {
    ($name:ident, $doc:literal) => {
        #[doc = $doc]
        #[derive(Debug, Default, Clone, Copy, PartialEq, PartialOrd)]
        #[repr(transparent)]
        pub struct $name(Rpm);

        impl $name {
            /// Zero speed in revolutions per minute.
            pub const ZERO: Self = Self(Rpm::ZERO);

            /// Construct directly from revolutions per minute.
            #[must_use]
            pub const fn from_revolutions_per_minute(rpm: f32) -> Self {
                Self(Rpm::from_revolutions_per_minute(rpm))
            }

            /// Return the speed in revolutions per minute.
            #[must_use]
            pub const fn as_revolutions_per_minute(self) -> f32 {
                self.0.as_revolutions_per_minute()
            }

            /// Return the speed in radians per second.
            #[must_use]
            pub const fn as_radians_per_second(self) -> f32 {
                self.0.as_radians_per_second()
            }

            /// Wrap generic RPM with VESC-domain meaning.
            #[must_use]
            pub const fn new(rpm: Rpm) -> Self {
                Self(rpm)
            }

            /// Return the generic RPM without erasing it to a primitive.
            #[must_use]
            pub const fn rpm(self) -> Rpm {
                self.0
            }
        }
    };
}

/// Absolute tachometer position.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[repr(transparent)]
pub struct AbsoluteTachometerSteps(TachometerSteps);

impl AbsoluteTachometerSteps {
    /// Construct absolute tachometer steps from the firmware's signed step count.
    #[must_use]
    pub const fn from_steps(steps: i32) -> Self {
        Self(TachometerSteps::from_steps(steps))
    }

    /// Return the signed step count.
    #[must_use]
    pub const fn as_steps(self) -> i32 {
        self.0.as_steps()
    }

    /// Wrap generic tachometer steps with absolute-tachometer domain meaning.
    #[must_use]
    pub const fn new(steps: TachometerSteps) -> Self {
        Self(steps)
    }

    /// Return the typed tachometer steps without erasing it to a primitive.
    #[must_use]
    pub const fn steps(self) -> TachometerSteps {
        self.0
    }
}

macro_rules! angle_type {
    ($name:ident, $doc:literal) => {
        #[doc = $doc]
        #[derive(Debug, Default, Clone, Copy, PartialEq, PartialOrd)]
        #[repr(transparent)]
        pub struct $name(Angle);

        impl $name {
            /// Zero angle in this domain.
            pub const ZERO: Self = Self(Angle::ZERO);

            /// Construct directly from degrees.
            #[must_use]
            pub const fn from_degrees(degrees: f32) -> Self {
                Self(Angle::from_degrees(degrees))
            }

            /// Return the angle in degrees.
            #[must_use]
            pub const fn as_degrees(self) -> f32 {
                self.0.as_degrees()
            }

            /// Construct directly from radians.
            #[must_use]
            pub fn from_radians(radians: f32) -> Self {
                Self(Angle::from_radians(radians))
            }

            /// Return the angle in radians.
            #[must_use]
            pub fn as_radians(self) -> f32 {
                self.0.as_radians()
            }

            /// Wrap a generic angle with VESC-domain meaning.
            #[must_use]
            pub const fn new(angle: Angle) -> Self {
                Self(angle)
            }

            /// Return the typed angle without erasing it to a primitive.
            #[must_use]
            pub const fn angle(self) -> Angle {
                self.0
            }
        }
    };
}

speed_type!(VehicleSpeed, "Estimated vehicle speed.");
speed_type!(AverageVehicleSpeed, "Average vehicle speed statistic.");
speed_type!(PeakVehicleSpeed, "Peak vehicle speed statistic.");
distance_type!(TripDistance, "Trip distance travelled by the vehicle.");
distance_type!(
    SignedTripDistance,
    "Signed trip distance travelled by the vehicle."
);
rpm_type!(MechanicalSpeed, "Mechanical motor speed.");
rpm_type!(ElectricalSpeed, "Electrical motor speed.");
angle_type!(PidPosition, "PID motor position command in degrees.");
angle_type!(OpenLoopPhase, "FOC open-loop phase command in degrees.");

#[cfg(test)]
mod tests {
    use super::{ElectricalSpeed, MechanicalSpeed};

    #[test]
    fn speed_wrappers_forward_radians_per_second() {
        assert_f32_eq!(
            ElectricalSpeed::from_revolutions_per_minute(60.0).as_radians_per_second(),
            core::f32::consts::TAU
        );
        assert_f32_eq!(
            MechanicalSpeed::from_revolutions_per_minute(-30.0).as_radians_per_second(),
            -core::f32::consts::PI
        );
    }
}
