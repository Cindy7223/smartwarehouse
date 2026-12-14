//! A* path planning on the static warehouse grid.

use crate::{GridPos, Warehouse};
use pathfinding::prelude::astar;
use std::collections::HashSet;

/// Finds a four-neighbor shortest path. Occupied cells receive a soft penalty
/// so robots prefer alternate aisles without making a narrow passage unusable.
///
/// The returned path includes both `start` and `goal`. A start/goal on an
/// obstacle returns `None`.
pub fn find_path(
    warehouse: &Warehouse,
    start: GridPos,
    goal: GridPos,
    occupied: &HashSet<GridPos>,
) -> Option<Vec<GridPos>> {
    if !warehouse.is_walkable(start) || !warehouse.is_walkable(goal) {
        return None;
    }
    let rows = warehouse.rows();
    let columns = warehouse.columns();
    astar(
        &start,
        |position| {
            position
                .neighbors(rows, columns)
                .into_iter()
                .filter(|next| warehouse.is_walkable(*next))
                .map(|next| {
                    let congestion_penalty = if occupied.contains(&next) { 4 } else { 0 };
                    (next, 1 + congestion_penalty)
                })
                .collect::<Vec<_>>()
        },
        |position| position.manhattan(goal),
        |position| *position == goal,
    )
    .map(|(path, _)| path)
}

/// Returns the edge count on a route, or zero for an empty route.
pub fn path_length(path: &[GridPos]) -> usize {
    path.len().saturating_sub(1)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn path_avoids_racks_and_is_connected() {
        let warehouse = Warehouse::demo();
        let pickups = warehouse.stations(crate::Tile::PickupPoint);
        let deliveries = warehouse.stations(crate::Tile::DeliveryPoint);
        let path = find_path(&warehouse, pickups[0], deliveries[4], &HashSet::new())
            .expect("all stations should be reachable");
        assert_eq!(path.first(), Some(&pickups[0]));
        assert_eq!(path.last(), Some(&deliveries[4]));
        assert!(path.iter().all(|position| warehouse.is_walkable(*position)));
    }

    #[test]
    fn path_honors_blocked_endpoints() {
        let warehouse = Warehouse::demo();
        assert!(
            find_path(
                &warehouse,
                GridPos::new(0, 0),
                GridPos::new(1, 1),
                &HashSet::new()
            )
            .is_none()
        );
    }
}

