//! Prints a reproducible constant-acceleration error comparison for the two
//! robot integrators.
//!
//! Run with:
//! `cargo run -p warehouse-core --example integrator_benchmark`

use warehouse_core::{IntegrationKind, KinematicState, integrate_kinematics};

fn main() {
    println!("integrator,steps,dt,x_error,velocity_error");
    for kind in [IntegrationKind::Euler, IntegrationKind::VelocityVerlet] {
        for steps in [30_u32, 60, 120, 240, 480, 960] {
            let dt = 1.0 / f64::from(steps);
            let mut state = KinematicState::at(0.0, 0.0);
            for _ in 0..steps {
                // Constant acceleration of 2 cell/s^2 for one simulated second.
                integrate_kinematics(&mut state, 2.0, 0.0, dt, kind);
            }
            println!(
                "{},{steps},{dt:.10},{:.10},{:.10}",
                kind.label(),
                (state.x - 1.0).abs(),
                (state.vx - 2.0).abs()
            );
        }
    }
}
