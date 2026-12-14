//! Smooth robot kinematics and numerical integration.
//!
//! `navier` 0.2 exposes finite-volume ODE evolution through
//! [`navier::periodic::PeriodicTransport`] but does not expose a generic ODE
//! integrator trait. The traffic model therefore uses `navier` directly, while
//! this module provides the small velocity integrator required by point robots.

use serde::{Deserialize, Serialize};

/// A two-dimensional point or velocity in grid-cell units.
#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
pub struct KinematicState {
    /// Horizontal (column) coordinate in cell units.
    pub x: f64,
    /// Vertical (row) coordinate in cell units.
    pub y: f64,
    /// Horizontal velocity in cells per second.
    pub vx: f64,
    /// Vertical velocity in cells per second.
    pub vy: f64,
}

impl KinematicState {
    /// Creates a stationary state.
    pub const fn at(x: f64, y: f64) -> Self {
        Self {
            x,
            y,
            vx: 0.0,
            vy: 0.0,
        }
    }
}

/// Selectable integration scheme. The server defaults to velocity Verlet.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum IntegrationKind {
    /// Semi-implicit Euler: update velocity, then position using new velocity.
    Euler,
    /// Velocity Verlet for locally constant acceleration.
    #[default]
    VelocityVerlet,
}

impl IntegrationKind {
    /// Stable display name used by the report and viewer.
    pub const fn label(self) -> &'static str {
        match self {
            Self::Euler => "Semi-implicit Euler",
            Self::VelocityVerlet => "Velocity Verlet",
        }
    }
}

/// Advances a point mass by one fixed time step.
///
/// The acceleration is held constant over the step. Each robot recomputes its
/// steering acceleration on the next simulation tick.
pub fn integrate_kinematics(
    state: &mut KinematicState,
    ax: f64,
    ay: f64,
    dt: f64,
    kind: IntegrationKind,
) {
    match kind {
        IntegrationKind::Euler => {
            state.vx += ax * dt;
            state.vy += ay * dt;
            state.x += state.vx * dt;
            state.y += state.vy * dt;
        }
        IntegrationKind::VelocityVerlet => {
            state.x += state.vx * dt + 0.5 * ax * dt * dt;
            state.y += state.vy * dt + 0.5 * ay * dt * dt;
            state.vx += ax * dt;
            state.vy += ay * dt;
        }
    }
}

