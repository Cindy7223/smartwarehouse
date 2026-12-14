//! Deterministic, networking-independent simulation for the Smart Warehouse.
//!
//! The crate owns the warehouse map, package lifecycle, robot motion, path
//! planning, and traffic-field numerics. It has no Tokio or GUI dependency so
//! the same simulation can be exercised by unit tests, the TCP server, or a
//! future batch-analysis tool.
//!
//! ```
//! use warehouse_core::{FIXED_DT, Simulation};
//!
//! let mut simulation = Simulation::new(7);
//! for _ in 0..120 {
//!     simulation.step(FIXED_DT);
//! }
//! assert!(simulation.snapshot().packages.iter().any(|p| p.status != warehouse_core::PackageStatus::Waiting));
//! ```

#![warn(missing_docs)]

mod motion;
mod path;
mod simulation;
mod traffic;
mod warehouse;

pub use motion::{IntegrationKind, KinematicState, integrate_kinematics};
pub use path::{find_path, path_length};
pub use simulation::{
    FIXED_DT, Package, PackageStatus, Robot, RobotStatus, Simulation, SimulationSnapshot,
    SimulationStats,
};
pub use warehouse::{GridPos, Tile, Warehouse};
