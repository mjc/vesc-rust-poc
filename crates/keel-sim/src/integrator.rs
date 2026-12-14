//! Classical fourth-order Runge–Kutta integrator for [`Plant`] trajectories.

use crate::dynamics::PhysicsError;
use crate::state::{AppliedLoads, PlantState, TimeStep};
use crate::vehicle::Plant;

impl Plant {
    /// Advance the mechanical state by one classical fourth-order Runge–Kutta
    /// step with `loads` held constant over `dt`.
    ///
    /// Callers must check contact and angle envelope limits at each sample.
    ///
    /// # Errors
    ///
    /// Returns any [`PhysicsError`] raised by intermediate derivative
    /// evaluations, or [`PhysicsError::NonFiniteOutput`] if any state update
    /// produces a non-finite quantity.
    pub fn step(
        self,
        state: PlantState,
        loads: AppliedLoads,
        dt: TimeStep,
    ) -> Result<PlantState, PhysicsError> {
        let stage1 = self.derivative(state, loads)?;
        let midpoint1 = state
            .advance_by(stage1, dt.half())
            .map_err(|_| PhysicsError::NonFiniteOutput)?;
        let stage2 = self.derivative(midpoint1, loads)?;
        let midpoint2 = state
            .advance_by(stage2, dt.half())
            .map_err(|_| PhysicsError::NonFiniteOutput)?;
        let stage3 = self.derivative(midpoint2, loads)?;
        let endpoint = state
            .advance_by(stage3, dt.duration())
            .map_err(|_| PhysicsError::NonFiniteOutput)?;
        let stage4 = self.derivative(endpoint, loads)?;

        state
            .advance_by(stage1, dt.sixth())
            .and_then(|acc| acc.advance_by(stage2, dt.third()))
            .and_then(|acc| acc.advance_by(stage3, dt.third()))
            .and_then(|acc| acc.advance_by(stage4, dt.sixth()))
            .map_err(|_| PhysicsError::NonFiniteOutput)
    }
}
