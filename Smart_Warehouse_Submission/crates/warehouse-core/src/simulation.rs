//! Warehouse agents, package dispatch, and fixed-step orchestration.

use crate::path::find_path;
use crate::traffic::TrafficModel;
use crate::warehouse::{GridPos, Tile, Warehouse};
use crate::{IntegrationKind, KinematicState, integrate_kinematics};
use serde::{Deserialize, Serialize};
use std::collections::HashSet;

/// Simulation frequency used by the server (60 Hz).
pub const FIXED_DT: f64 = 1.0 / 60.0;
const MAX_SPEED: f64 = 2.65;
const MAX_ACCELERATION: f64 = 5.2;
const ARRIVAL_RADIUS: f64 = 0.075;

/// Package workflow state.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PackageStatus {
    /// No robot has claimed the package.
    Waiting,
    /// A robot is travelling to the pickup point.
    EnRoutePickup,
    /// The robot carries the package toward its delivery point.
    InTransit,
    /// Delivery completed.
    Delivered,
}

/// Robot task state exposed to clients.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum RobotStatus {
    /// Available for a new package.
    Idle,
    /// Travelling to an assigned pickup.
    ToPickup,
    /// Carrying a package to its destination.
    ToDelivery,
}

/// A package in the warehouse.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct Package {
    /// Stable package identifier.
    pub id: u32,
    /// Pickup station.
    pub pickup: GridPos,
    /// Delivery station.
    pub delivery: GridPos,
    /// Current workflow state.
    pub status: PackageStatus,
    /// Robot currently responsible for the package.
    pub assigned_robot: Option<u32>,
}

/// Simulated robot state, including future route points for client overlays.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Robot {
    /// Stable robot identifier.
    pub id: u32,
    /// Continuously interpolated position in grid-cell units.
    pub position: KinematicState,
    /// Current task state.
    pub status: RobotStatus,
    /// Package currently assigned to the robot.
    pub package_id: Option<u32>,
    /// Remaining waypoints, excluding the current cell.
    pub route: Vec<GridPos>,
}

/// Summary counters optimized for a client status rail.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct SimulationStats {
    /// Number of packages waiting for assignment.
    pub waiting: usize,
    /// Number of robot-to-pickup tasks.
    pub en_route_pickup: usize,
    /// Number of packages currently carried.
    pub in_transit: usize,
    /// Number of completed deliveries.
    pub delivered: usize,
    /// Number of idle robots.
    pub idle_robots: usize,
}

/// Complete state broadcast by the server.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SimulationSnapshot {
    /// Monotonic server sequence number.
    pub sequence: u64,
    /// Deterministic simulation tick.
    pub tick: u64,
    /// Simulated seconds since initialization.
    pub sim_time: f64,
    /// Warehouse geometry.
    pub warehouse: Warehouse,
    /// All robots.
    pub robots: Vec<Robot>,
    /// All packages.
    pub packages: Vec<Package>,
    /// Aggregate task counters.
    pub stats: SimulationStats,
    /// navier-backed dimensionless mean traffic pressure.
    pub traffic_pressure: f64,
    /// Active numerical integration scheme.
    pub integrator: IntegrationKind,
}

/// Authoritative fixed-step warehouse simulation.
pub struct Simulation {
    warehouse: Warehouse,
    robots: Vec<Robot>,
    packages: Vec<Package>,
    tick: u64,
    sim_time: f64,
    traffic: TrafficModel,
    integrator: IntegrationKind,
}

impl Simulation {
    /// Builds a deterministic scenario. The seed selects package destinations
    /// and robot placements while preserving a connected warehouse map.
    pub fn new(seed: u64) -> Self {
        let warehouse = Warehouse::demo();
        let pickups = warehouse.stations(Tile::PickupPoint);
        let deliveries = warehouse.stations(Tile::DeliveryPoint);
        let mut state = SplitMix64(seed.max(1));

        let starts = [
            GridPos::new(2, 2),
            GridPos::new(2, 7),
            GridPos::new(2, 12),
            GridPos::new(14, 8),
            GridPos::new(14, 13),
            GridPos::new(14, 24),
        ];
        let robots = starts
            .into_iter()
            .enumerate()
            .map(|(index, cell)| Robot {
                id: index as u32 + 1,
                position: KinematicState::at(
                    cell.column as f64 + 0.5,
                    cell.row as f64 + 0.5,
                ),
                status: RobotStatus::Idle,
                package_id: None,
                route: Vec::new(),
            })
            .collect();

        let packages = (0..14)
            .map(|index| {
                let pickup = pickups[(index + state.next_usize(3)) % pickups.len()];
                let mut delivery = deliveries[state.next_usize(deliveries.len())];
                if delivery == pickup {
                    delivery = deliveries[(index + 1) % deliveries.len()];
                }
                Package {
                    id: 100 + index as u32,
                    pickup,
                    delivery,
                    status: PackageStatus::Waiting,
                    assigned_robot: None,
                }
            })
            .collect();

        Self {
            warehouse,
            robots,
            packages,
            tick: 0,
            sim_time: 0.0,
            traffic: TrafficModel::new(),
            integrator: IntegrationKind::VelocityVerlet,
        }
    }

    /// Advances exactly one fixed simulation interval.
    ///
    /// The server calls this method at 60 Hz. Keeping the interval explicit
    /// makes experiments deterministic and prevents network latency from
    /// changing the physical trajectory.
    pub fn step(&mut self, dt: f64) {
        assert!(dt.is_finite() && dt > 0.0, "dt must be finite and positive");
        self.dispatch_waiting_packages();
        for robot_index in 0..self.robots.len() {
            self.step_robot(robot_index, dt);
        }
        let occupied = self.robots.iter().map(|robot| {
            (robot.position.y.round() as usize) * self.warehouse.columns()
                + robot.position.x.round() as usize
        });
        self.traffic.update(occupied, dt);
        self.tick += 1;
        self.sim_time += dt;
    }

    /// Returns an immutable, serializable view for network broadcast.
    pub fn snapshot(&self) -> SimulationSnapshot {
        let mut stats = SimulationStats::default();
        for package in &self.packages {
            match package.status {
                PackageStatus::Waiting => stats.waiting += 1,
                PackageStatus::EnRoutePickup => stats.en_route_pickup += 1,
                PackageStatus::InTransit => stats.in_transit += 1,
                PackageStatus::Delivered => stats.delivered += 1,
            }
        }
        stats.idle_robots = self
            .robots
            .iter()
            .filter(|robot| robot.status == RobotStatus::Idle)
            .count();
        SimulationSnapshot {
            sequence: self.tick,
            tick: self.tick,
            sim_time: self.sim_time,
            warehouse: self.warehouse.clone(),
            robots: self.robots.clone(),
            packages: self.packages.clone(),
            stats,
            traffic_pressure: self.traffic.mean_pressure(),
            integrator: self.integrator,
        }
    }

    /// Returns the map without requiring a snapshot allocation.
    pub fn warehouse(&self) -> &Warehouse {
        &self.warehouse
    }

    fn dispatch_waiting_packages(&mut self) {
        let waiting: Vec<usize> = self
            .packages
            .iter()
            .enumerate()
            .filter(|(_, package)| package.status == PackageStatus::Waiting)
            .map(|(index, _)| index)
            .collect();

        for package_index in waiting {
            let pickup = self.packages[package_index].pickup;
            let candidate = self
                .robots
                .iter()
                .enumerate()
                .filter(|(_, robot)| robot.status == RobotStatus::Idle)
                .min_by_key(|(_, robot)| (robot_cell(robot).manhattan(pickup), robot.id))
                .map(|(index, _)| index);
            let Some(robot_index) = candidate else {
                break;
            };
            if self.assign_route(robot_index, pickup) {
                let robot_id = self.robots[robot_index].id;
                self.robots[robot_index].status = RobotStatus::ToPickup;
                self.robots[robot_index].package_id = Some(self.packages[package_index].id);
                self.packages[package_index].status = PackageStatus::EnRoutePickup;
                self.packages[package_index].assigned_robot = Some(robot_id);
            }
        }
    }

    fn assign_route(&mut self, robot_index: usize, goal: GridPos) -> bool {
        let start = robot_cell(&self.robots[robot_index]);
        let occupied: HashSet<GridPos> = self
            .robots
            .iter()
            .enumerate()
            .filter(|(index, _)| *index != robot_index)
            .map(|(_, robot)| robot_cell(robot))
            .collect();
        let path = find_path(&self.warehouse, start, goal, &occupied)
            .or_else(|| find_path(&self.warehouse, start, goal, &HashSet::new()));
        let Some(mut route) = path else {
            return false;
        };
        if route.first() == Some(&start) {
            route.remove(0);
        }
        self.robots[robot_index].route = route;
        true
    }

    fn step_robot(&mut self, robot_index: usize, dt: f64) {
        if self.robots[robot_index].route.is_empty() {
            self.finish_task(robot_index);
            if self.robots[robot_index].route.is_empty() {
                self.slow_to_stop(robot_index, dt);
                return;
            }
        }

        let next = self.robots[robot_index].route[0];
        let state = self.robots[robot_index].position;
        let target_x = next.column as f64 + 0.5;
        let target_y = next.row as f64 + 0.5;
        let dx = target_x - state.x;
        let dy = target_y - state.y;
        let distance = dx.hypot(dy);

        if distance <= ARRIVAL_RADIUS {
            self.robots[robot_index].position.x = target_x;
            self.robots[robot_index].position.y = target_y;
            self.robots[robot_index].route.remove(0);
            if self.robots[robot_index].route.is_empty() {
                self.finish_task(robot_index);
            }
            return;
        }

        let must_yield = self.robots.iter().enumerate().any(|(other_index, other)| {
            other_index != robot_index
                && robot_cell(other) == next
                && other.id < self.robots[robot_index].id
        });
        let (desired_x, desired_y) = if must_yield {
            (0.0, 0.0)
        } else {
            let desired_speed = MAX_SPEED.min(distance * 8.0);
            (
                dx / distance * desired_speed,
                dy / distance * desired_speed,
            )
        };

        let dvx = desired_x - state.vx;
        let dvy = desired_y - state.vy;
        let dv_length = dvx.hypot(dvy);
        let max_change = MAX_ACCELERATION * dt;
        let (ax, ay) = if dv_length > max_change && dv_length > f64::EPSILON {
            (
                dvx / dv_length * MAX_ACCELERATION,
                dvy / dv_length * MAX_ACCELERATION,
            )
        } else {
            (dvx / dt, dvy / dt)
        };

        let mut integrated = state;
        integrate_kinematics(&mut integrated, ax, ay, dt, self.integrator);
        let speed = integrated.vx.hypot(integrated.vy);
        if speed > MAX_SPEED {
            integrated.vx *= MAX_SPEED / speed;
            integrated.vy *= MAX_SPEED / speed;
        }
        self.robots[robot_index].position = integrated;
    }

    fn slow_to_stop(&mut self, robot_index: usize, dt: f64) {
        let state = self.robots[robot_index].position;
        let speed = state.vx.hypot(state.vy);
        if speed < 0.01 {
            self.robots[robot_index].position.vx = 0.0;
            self.robots[robot_index].position.vy = 0.0;
            return;
        }
        let ax = -state.vx / speed * MAX_ACCELERATION;
        let ay = -state.vy / speed * MAX_ACCELERATION;
        integrate_kinematics(
            &mut self.robots[robot_index].position,
            ax,
            ay,
            dt,
            self.integrator,
        );
    }

    fn finish_task(&mut self, robot_index: usize) {
        let Some(package_id) = self.robots[robot_index].package_id else {
            self.robots[robot_index].status = RobotStatus::Idle;
            return;
        };
        let Some(package_index) = self
            .packages
            .iter()
            .position(|package| package.id == package_id)
        else {
            self.robots[robot_index].package_id = None;
            self.robots[robot_index].status = RobotStatus::Idle;
            return;
        };

        match self.robots[robot_index].status {
            RobotStatus::ToPickup => {
                let delivery = self.packages[package_index].delivery;
                self.packages[package_index].status = PackageStatus::InTransit;
                self.robots[robot_index].status = RobotStatus::ToDelivery;
                if !self.assign_route(robot_index, delivery) {
                    self.packages[package_index].status = PackageStatus::Waiting;
                    self.packages[package_index].assigned_robot = None;
                    self.robots[robot_index].package_id = None;
                    self.robots[robot_index].status = RobotStatus::Idle;
                }
            }
            RobotStatus::ToDelivery => {
                self.packages[package_index].status = PackageStatus::Delivered;
                self.packages[package_index].assigned_robot = None;
                self.robots[robot_index].package_id = None;
                self.robots[robot_index].status = RobotStatus::Idle;
            }
            RobotStatus::Idle => {}
        }
    }
}

fn robot_cell(robot: &Robot) -> GridPos {
    GridPos::new(
        robot.position.y.floor().max(0.0) as usize,
        robot.position.x.floor().max(0.0) as usize,
    )
}

/// Small deterministic PRNG used to avoid an extra runtime dependency.
struct SplitMix64(u64);

impl SplitMix64 {
    fn next(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut value = self.0;
        value = (value ^ (value >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        value = (value ^ (value >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        value ^ (value >> 31)
    }

    fn next_usize(&mut self, upper: usize) -> usize {
        (self.next() % upper as u64) as usize
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn simulation_delivers_packages_and_remains_finite() {
        let mut simulation = Simulation::new(42);
        for _ in 0..60 * 90 {
            simulation.step(FIXED_DT);
        }
        let snapshot = simulation.snapshot();
        assert!(snapshot.stats.delivered > 0, "robots should complete work");
        assert!(
            snapshot
                .robots
                .iter()
                .all(|robot| robot.position.x.is_finite() && robot.position.y.is_finite())
        );
        assert!(snapshot.traffic_pressure.is_finite());
    }

    #[test]
    fn velocity_verlet_is_exact_for_constant_acceleration() {
        let mut state = KinematicState::at(0.0, 0.0);
        let dt = 0.01;
        for _ in 0..100 {
            integrate_kinematics(
                &mut state,
                2.0,
                0.0,
                dt,
                IntegrationKind::VelocityVerlet,
            );
        }
        assert!((state.x - 1.0).abs() < 1e-12);
        assert!((state.vx - 2.0).abs() < 1e-12);
    }

    #[test]
    fn euler_has_first_order_endpoint_error() {
        let mut state = KinematicState::at(0.0, 0.0);
        let dt = 0.01;
        for _ in 0..100 {
            integrate_kinematics(&mut state, 2.0, 0.0, dt, IntegrationKind::Euler);
        }
        assert!((state.x - 1.0).abs() > 1e-6);
    }
}
