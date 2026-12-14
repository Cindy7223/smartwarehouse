//! Static warehouse geometry and serializable grid coordinates.

use serde::{Deserialize, Serialize};
use std::collections::VecDeque;

/// A row/column coordinate in the warehouse grid.
#[derive(
    Debug, Clone, Copy, Default, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize,
)]
pub struct GridPos {
    /// Zero-based row.
    pub row: usize,
    /// Zero-based column.
    pub column: usize,
}

impl GridPos {
    /// Creates a grid coordinate.
    pub const fn new(row: usize, column: usize) -> Self {
        Self { row, column }
    }

    /// Returns the four-way neighbors in deterministic north/east/south/west order.
    pub fn neighbors(self, rows: usize, columns: usize) -> Vec<Self> {
        let mut out = Vec::with_capacity(4);
        if self.row > 0 {
            out.push(Self::new(self.row - 1, self.column));
        }
        if self.column + 1 < columns {
            out.push(Self::new(self.row, self.column + 1));
        }
        if self.row + 1 < rows {
            out.push(Self::new(self.row + 1, self.column));
        }
        if self.column > 0 {
            out.push(Self::new(self.row, self.column - 1));
        }
        out
    }

    /// Manhattan distance in grid cells.
    pub fn manhattan(self, other: Self) -> usize {
        self.row.abs_diff(other.row) + self.column.abs_diff(other.column)
    }
}

/// A static tile category displayed by the client.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Tile {
    /// Walkable aisle or staging area.
    Floor,
    /// Non-walkable shelving/rack.
    Obstacle,
    /// Robot pickup station.
    PickupPoint,
    /// Package delivery station.
    DeliveryPoint,
}

/// Immutable warehouse geometry used by simulation, planning, and rendering.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct Warehouse {
    rows: usize,
    columns: usize,
    tiles: Vec<Tile>,
}

impl Warehouse {
    /// Creates the demonstration warehouse with two rack blocks and ten stations.
    pub fn demo() -> Self {
        let rows = 17;
        let columns = 27;
        let mut tiles = vec![Tile::Floor; rows * columns];

        for row in [0, rows - 1] {
            for column in 0..columns {
                tiles[row * columns + column] = Tile::Obstacle;
            }
        }
        for column in [0, columns - 1] {
            for row in 0..rows {
                tiles[row * columns + column] = Tile::Obstacle;
            }
        }

        // Two banks of racks leave cross-aisles at rows 6, 7, and 11 through 14.
        for rack_column in [4, 5, 9, 10, 14, 15, 20, 21] {
            for row in 3..=5 {
                tiles[row * columns + rack_column] = Tile::Obstacle;
            }
            for row in 8..=10 {
                tiles[row * columns + rack_column] = Tile::Obstacle;
            }
        }

        for column in [2, 7, 12, 17, 24] {
            tiles[columns + column] = Tile::PickupPoint;
        }
        for column in [3, 8, 13, 18, 23] {
            tiles[(rows - 2) * columns + column] = Tile::DeliveryPoint;
        }

        Self {
            rows,
            columns,
            tiles,
        }
    }

    /// Number of grid rows.
    pub const fn rows(&self) -> usize {
        self.rows
    }

    /// Number of grid columns.
    pub const fn columns(&self) -> usize {
        self.columns
    }

    /// Borrows the row-major tile array.
    pub fn tiles(&self) -> &[Tile] {
        &self.tiles
    }

    /// Returns the tile at a position, with out-of-bounds positions treated as
    /// obstacles.
    pub fn tile(&self, position: GridPos) -> Tile {
        if position.row >= self.rows || position.column >= self.columns {
            return Tile::Obstacle;
        }
        self.tiles[position.row * self.columns + position.column]
    }

    /// Reports whether a tile can be traversed.
    pub fn is_walkable(&self, position: GridPos) -> bool {
        !matches!(self.tile(position), Tile::Obstacle)
    }

    /// Returns all station positions with the requested category.
    pub fn stations(&self, category: Tile) -> Vec<GridPos> {
        self.tiles
            .iter()
            .enumerate()
            .filter(|(_, tile)| **tile == category)
            .map(|(index, _)| GridPos::new(index / self.columns, index % self.columns))
            .collect()
    }

    /// Returns the open floor cells in row-major order.
    pub fn open_cells(&self) -> Vec<GridPos> {
        self.tiles
            .iter()
            .enumerate()
            .filter(|(_, tile)| **tile != Tile::Obstacle)
            .map(|(index, _)| GridPos::new(index / self.columns, index % self.columns))
            .collect()
    }

    /// Runs breadth-first search to verify map connectivity from a start cell.
    pub fn reachable_cells(&self, start: GridPos) -> Vec<GridPos> {
        if !self.is_walkable(start) {
            return Vec::new();
        }
        let mut seen = vec![false; self.tiles.len()];
        let mut queue = VecDeque::from([start]);
        let mut result = Vec::new();
        seen[start.row * self.columns + start.column] = true;
        while let Some(current) = queue.pop_front() {
            result.push(current);
            for next in current.neighbors(self.rows, self.columns) {
                let index = next.row * self.columns + next.column;
                if !seen[index] && self.is_walkable(next) {
                    seen[index] = true;
                    queue.push_back(next);
                }
            }
        }
        result
    }
}

impl Default for Warehouse {
    fn default() -> Self {
        Self::demo()
    }
}

