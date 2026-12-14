//! Fleet traffic pressure integrated by the `navier` finite-volume ODE solver.

use navier::periodic::PeriodicTransport;

const LANES: usize = 12;

/// A small cyclic traffic field. Robot position impulses are inserted into
/// lanes and smoothed by `navier`'s exact periodic transport exponential.
pub(crate) struct TrafficModel {
    transport: PeriodicTransport,
    pressure: Vec<f64>,
}

impl TrafficModel {
    /// Builds a diffusion-only lane model with dimensionless units.
    pub(crate) fn new() -> Self {
        let transport = PeriodicTransport::new(LANES, LANES as f64, 0.035, 0.0)
            .expect("fixed traffic parameters are valid");
        Self {
            transport,
            pressure: vec![0.0; LANES],
        }
    }

    /// Adds traffic impulses, then advances the lane ODE by one simulation step.
    pub(crate) fn update(&mut self, occupied_cells: impl Iterator<Item = usize>, dt: f64) {
        let mut source = self.pressure.clone();
        for cell in occupied_cells {
            source[cell % LANES] += 1.0;
        }
        // A conservative decay keeps the dimensionless pressure bounded over a
        // long-running demonstration while navier retains the transport shape.
        for value in &mut source {
            *value *= 0.92;
        }
        if let Ok(next) = self.transport.evolve(&source, dt) {
            self.pressure = next;
        }
    }

    /// Mean pressure used as a diagnostic in snapshots.
    pub(crate) fn mean_pressure(&self) -> f64 {
        self.pressure.iter().sum::<f64>() / LANES as f64
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn navier_transport_preserves_total_pressure() {
        let transport = PeriodicTransport::new(8, 8.0, 0.02, 0.0).unwrap();
        let source = [0.0, 1.0, 0.0, 2.0, 0.0, 0.0, 1.0, 0.0];
        let evolved = transport.evolve(&source, 0.1).unwrap();
        let before: f64 = source.iter().sum();
        let after: f64 = evolved.iter().sum();
        assert!((before - after).abs() < 1e-10);
        assert!(evolved.iter().all(|value| *value >= -1e-12));
    }
}

