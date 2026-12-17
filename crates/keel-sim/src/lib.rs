//! Host-only coupled rider, deck, and wheel mechanics simulation for Keel.
//!
//! All physical quantities use strongly typed SI units from [`units`] with
//! IEEE-754 double precision (`f64`) and angles in radians.

#![forbid(unsafe_code)]

pub mod contact;
pub mod dynamics;
pub mod euc;
pub mod integrator;
pub mod recording;
pub mod state;
pub mod terrain;
pub mod timing;
pub mod vehicle;

pub use contact::{ContactMode, ContactState};
pub use dynamics::PhysicsError;
pub use state::{
    AppliedLoads, AxleObservation, ENVELOPE_ANGLE_LIMIT, EnvelopeExit, FrictionLimit, PlantState,
    Response, StateDerivative, StateError, TimeStep,
};
pub use terrain::{
    GradeAngle, GradeEntry, GradeExit, GradeProfile, GradeTransition, SurfaceFeature, TerrainError,
    TerrainProfile, TrackSample,
};
pub use timing::{
    CurrentAuthority, Delivered, Drive, FiniteCurrent, MotorLag, Reading, Sensor, TimingError,
};
pub use vehicle::{BoardMechanics, GRAVITY, Plant, RiderMechanics, VehicleError};
pub use vescpkg_rs_units::mechanics as units;
