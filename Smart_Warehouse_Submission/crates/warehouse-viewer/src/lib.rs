//! Native `egui` presentation layer for the Smart Warehouse.
//!
//! The library target separates reusable UI and reconnecting-network code from
//! the desktop binary. `warehouse-capture` uses the same view tree for
//! headless documentation and visual regression captures.

#![warn(missing_docs)]

pub mod network;
pub mod ui;

