# Smart Warehouse Simulator

## Final Technical Report

**Project area:** toy robot control, network communications, and numerical
methods for ODEs  
**Implementation language:** Rust 2024 edition, minimum Rust 1.98  
**Final verification date:** October 23, 2026  
**Repository state:** local Git `main` branch; hosted remote pending credentials

---

## Executive summary

The Smart Warehouse Simulator is a working distributed Rust application. The
server owns a deterministic warehouse simulation, assigns packages to six
autonomous robots, plans routes with A*, moves robots with continuous
positions and velocities, and broadcasts complete state snapshots over TCP. A
native `egui` viewer displays the warehouse and fleet in real time. The
simulation core is independent from networking and rendering.

The implementation covers the requested functional path end to end:

1. A robot receives a package task.
2. A* finds a route around racks.
3. Velocity Verlet advances the robot smoothly between cell centers.
4. Completing pickup switches the route to the package delivery station.
5. The server broadcasts the package and robot transition.
6. The GUI renders the new position and status.
7. Delivered package counters update in the client.

The final live-state capture in Figure 1 was received from the real TCP server
and rendered through the project's egui view tree. It shows 13 of 14 packages
delivered, one active delivery robot, six fleet rows, and the current protocol
and integration diagnostics.

![Figure 1. Live warehouse state rendered by the project](warehouse-live.png)

## 1. Research and requirements analysis

### 1.1 Functional requirements

The requirements were converted into these implementation contracts:

| Requirement | Implementation evidence |
| --- | --- |
| 2D grid with racks and stations | `Warehouse::demo`, 27 x 17 grid |
| Multiple agents | Six independently routed robots |
| Package lifecycle | Waiting, pickup-en-route, in-transit, delivered |
| Fixed-timestep simulation | Tokio interval, `FIXED_DT = 1/60` |
| Smooth numerical motion | Continuous `x`, `y`, `vx`, `vy`, velocity Verlet |
| Numerical ODE integration | `navier::PeriodicTransport::evolve` for traffic pressure |
| Pathfinding | `pathfinding::prelude::astar` on four-way grid edges |
| TCP protocol | Newline-delimited, versioned JSON over Tokio TCP |
| Fixed broadcast interval | Complete snapshots every third simulation tick |
| GUI client | Native eframe/egui application |
| Separation of concerns | Four workspace crates with inward dependencies |
| Rustdoc | Documented public APIs; missing-docs warning enabled |
| Version control | Three focused implementation commits plus documentation commits |

### 1.2 Numerical-library research

The specification suggested obtaining an Euler or Verlet integrator from the
`navier` crate. Version 0.2.0 does not expose a generic particle or ODE
integrator trait. Its public numerical surface focuses on finite-volume
transport, periodic FFT evolution, diffusion, projection, suspension, and
checkpointed numerical steps.

The project handles this mismatch explicitly rather than hiding it:

- The 12-lane fleet traffic-pressure field uses
  `navier::periodic::PeriodicTransport::evolve`, which is a real ODE evolution
  API in the requested crate.
- The point-robot controller uses a local semi-implicit Euler/velocity-Verlet
  implementation because those are the appropriate continuous particle
  kinematics for this model.
- Unit and benchmark code compare the local integrators under the same
  controlled acceleration.
- The report identifies the semantic mismatch as a project challenge and
  future packaging risk.

This satisfies the requested numerical area while preserving a truthful
description of what `navier` actually provides.

### 1.3 Pathfinding research

A* was selected over Dijkstra because:

- The map is a static, non-negative, four-neighbor grid.
- Manhattan distance is an admissible and consistent heuristic for four-way
  movement.
- A* usually explores fewer nodes than Dijkstra while retaining shortest-path
  optimality.
- The `pathfinding` crate already provides a tested A* implementation and
  explicit successor/cost callbacks.

Static racks have infinite traversal cost because their tiles are excluded from
successors. Current robot cells add a soft cost of four to discourage routes
through occupied space without making a narrow aisle permanently impossible.
If the penalty-aware search fails, a second static search guarantees fallback.

### 1.4 Network research

Custom TCP with newline-delimited JSON was chosen over WebSockets because the
specified client is a native desktop application, not a browser. The custom
protocol is easy to inspect, has no HTTP upgrade layer, and supports complete
state snapshots at the required rate. Each message is self-contained. A viewer
can attach late, reconnect, or miss intermediate updates without needing
incremental-state repair.

The cost of this choice is bandwidth and repeated static geometry. That cost is
small for the 459-tile demonstration map. If the map or fleet grew
substantially, delta encoding or binary serialization would become preferable.

## 2. System design

### 2.1 Crate architecture

```mermaid
flowchart LR
    Core[warehouse-core]
    Protocol[warehouse-protocol]
    Server[warehouse-server]
    Viewer[warehouse-viewer]
    GUI[Native eframe/egui]
    Capture[Headless capture]

    Protocol --> Core
    Server --> Core
    Server --> Protocol
    Viewer --> Core
    Viewer --> Protocol
    GUI --> Viewer
    Capture --> Viewer
```

`warehouse-core` owns state transitions and algorithms. `warehouse-protocol`
maps snapshots to a versioned wire schema. The server owns timing and fan-out.
The viewer interprets snapshots but cannot mutate authoritative state.

### 2.2 Runtime data flow

```mermaid
sequenceDiagram
    participant T as Tokio ticker
    participant S as Simulation core
    participant W as Watch channel
    participant C1 as Viewer A
    participant C2 as Viewer B

    loop Every 1/60 second
        T->>S: step(dt)
        alt tick divisible by 3
            S-->>W: complete snapshot
            W-->>C1: latest state
            W-->>C2: latest state
        end
    end
```

Tokio's `watch` channel is intentional. It keeps one latest value, so a slow
client coalesces obsolete frames instead of accumulating an unbounded queue.
The simulator never waits for a client.

### 2.3 Warehouse model

- Dimensions: 27 columns by 17 rows, 459 cells.
- Boundary and racks: 130 obstacle tiles.
- Pickup stations: five, marked orange.
- Delivery stations: five, marked teal.
- Robots: six colored agents.
- Packages: fourteen deterministic tasks.
- Motion units: grid cell and grid cell per second.
- Maximum speed: 2.65 cells per second.
- Maximum steering acceleration: 5.2 cells per second squared.

The deterministic SplitMix64 generator chooses package stations from the seed,
avoiding an additional runtime dependency and making tests reproducible.

## 3. Algorithms

### 3.1 Central dispatch

Each simulation step examines waiting packages in identifier order. For each
package, the dispatcher selects the idle robot with minimum Manhattan distance
to the pickup station. Ties are resolved by robot identifier.

The assignment is greedy rather than a global minimum-cost bipartite matching.
For the small fleet this is simple and responsive. A future production version
could use the Hungarian algorithm or an optimization-based scheduler.

Complexity:

- Dispatch pass: `O(P * R)` for `P` waiting packages and `R` robots.
- A*: worst-case `O(E log V)` for grid edges `E` and vertices `V`.
- Per-tick motion update: `O(R * W)` in the conservative route-occupancy check,
  with small bounded route sizes in this demonstration.

### 3.2 A* cost

```text
g(start) = 0
h(n) = |n.row - goal.row| + |n.column - goal.column|
cost(n, successor) = 1 + 4 * occupied(successor)
f(n) = g(n) + h(n)
```

The route includes the start and goal. The robot stores the remaining
waypoints, excluding its current cell.

### 3.3 Robot steering

For the next waypoint, requested velocity points toward its cell center:

```text
desired_speed = min(v_max, 8 * distance)
desired_velocity = normalized(target - position) * desired_speed
```

The difference between desired and current velocity is bounded by
`a_max * dt`. This creates acceleration and braking instead of cell-to-cell
teleportation.

### 3.4 Collision handling

If a robot's next cell is currently occupied by a lower-id robot, the higher-id
robot yields by requesting zero velocity. Occupied cells also have a soft cost
in route planning. The current policy prevents overlap but does not detect every
possible reciprocal waiting pattern. The open cross-aisles reduce deadlock
risk. Traffic fields and reservation windows are listed as future work.

## 4. Numerical methods

### 4.1 State model

Each robot has a four-dimensional state:

```text
s = [x, y, vx, vy]
ds/dt = [vx, vy, ax, ay]
```

The acceleration is constant within one fixed step and recomputed from the
steering controller on the next tick.

### 4.2 Semi-implicit Euler

```text
v[n+1] = v[n] + a * dt
x[n+1] = x[n] + v[n+1] * dt
```

This is more stable than explicit Euler for damping and steering, but its
position has first-order endpoint error when velocity changes.

### 4.3 Velocity Verlet

For locally constant acceleration:

```text
x[n+1] = x[n] + v[n] * dt + 0.5 * a * dt^2
v[n+1] = v[n] + a * dt
```

It integrates constant acceleration exactly and preserves the expected
position-velocity relation. The selected robot integrator is velocity Verlet.

### 4.4 Measured comparison

The benchmark applies `a = 2 cell/s^2` for one second from rest. The exact final
position is 1 cell and exact final velocity is 2 cells/s.

| Integrator | Steps | dt | Position error | Velocity error |
| --- | ---: | ---: | ---: | ---: |
| Semi-implicit Euler | 30 | 0.0333333333 | 0.0333333333 | 0 |
| Semi-implicit Euler | 60 | 0.0166666667 | 0.0166666667 | 0 |
| Semi-implicit Euler | 120 | 0.0083333333 | 0.0083333333 | 0 |
| Semi-implicit Euler | 240 | 0.0041666667 | 0.0041666667 | 0 |
| Velocity Verlet | 30 | 0.0333333333 | 0 | 0 |
| Velocity Verlet | 60 | 0.0166666667 | 0 | 0 |
| Velocity Verlet | 120 | 0.0083333333 | 0 | 0 |
| Velocity Verlet | 240 | 0.0041666667 | 0 | 0 |

Euler error halves as `dt` halves, which demonstrates first-order convergence.
Verlet is exact in this controlled case because the acceleration is constant.
At sharp route turns, steering acceleration is recomputed every tick, so the
constant-acceleration exactness does not imply an exact curved trajectory.

### 4.5 navier traffic field

The traffic field has 12 cyclic lanes. Robot occupancy creates impulses. The
previous pressure field receives a 0.92 retention factor, and navier evolves
the resulting state:

```text
p_new = Evolve_navier(0.92 * p_old + occupancy_impulses, dt)
```

The mean pressure is a diagnostic in snapshots and the GUI. The test verifies
that navier's conservative evolution preserves total pressure to `1e-10` and
does not produce meaningful negative values for a nonnegative test field.

## 5. Network protocol

### 5.1 Framing

- Transport: TCP.
- Encoding: UTF-8 JSON.
- Delimiter: line feed.
- Maximum accepted frame: 1,048,576 bytes.
- Schema version: 1.
- Server first frame: `hello`.
- Server regular frame: `snapshot`.

### 5.2 Message types

| Direction | Type | Fields and purpose |
| --- | --- | --- |
| Server to client | `hello` | Protocol version, tick rate, snapshot rate, server name |
| Server to client | `snapshot` | Tick, time, warehouse, robots, packages, stats, pressure, integrator |
| Server to client | `pong` | Echoed ping nonce |
| Server to client | `error` | Recoverable protocol error text |
| Client to server | `subscribe` | Protocol version and viewer name |
| Client to server | `ping` | Liveness nonce |

Example:

```json
{
  "type": "snapshot",
  "payload": {
    "sequence": 180,
    "tick": 180,
    "sim_time": 3.0,
    "warehouse": {"rows": 17, "columns": 27, "tiles": ["floor"]},
    "robots": [],
    "packages": [],
    "stats": {"waiting": 8, "en_route_pickup": 2, "in_transit": 2, "delivered": 2, "idle_robots": 2},
    "traffic_pressure": 0.4,
    "integrator": "velocity_verlet"
  }
}
```

The actual frame contains the complete tile array, all robots, and all
packages. The shortened example communicates shape only.

### 5.3 Connection behavior

1. The server accepts a TCP connection and sends `hello`.
2. The client checks protocol version 1 and sends `subscribe`.
3. The server logs the subscription and streams complete state whenever the
   watch channel changes.
4. A disconnected viewer reconnects after two seconds.
5. A slow viewer misses obsolete snapshots by design and receives the latest
   one when it is ready.

## 6. Timestep and concurrency

The simulation timestep is fixed at:

```text
dt = 1 / 60 second = 16.6667 milliseconds
```

Tokio uses `MissedTickBehavior::Skip`. If the operating system stalls, the
server skips missed wall-clock deadlines instead of performing a burst of
catch-up steps. This bounds CPU work but means wall-clock time and simulation
time can diverge under heavy load. For this visualization, steady real-time
behavior is preferred over exact long-run wall-clock synchronization.

State broadcast occurs when `tick % 3 == 0`, producing 20 snapshots per second.
Network throughput, rendering time, and client behavior never determine the
authoritative physical step size.

## 7. GUI design

The native client uses a dark operations-console layout:

- Central 2D warehouse map with rack blocks, pickup markers, delivery rings,
  route polylines, and continuously interpolated robot circles.
- Right rail with delivery progress, queue and active counts, all robot states,
  selected-robot task details, and velocity.
- Header with connection state and simulation time.
- Robot selection by clicking a map marker or fleet row.
- Route overlay toggle.

The presentation image comes from a headless binary that reads a real server
snapshot and runs the same UI through `egui_kittest`. A custom software
triangle rasterizer was needed because the local macOS session has no
capturable window server or GPU adapter. This is a capture fallback, not a
second UI implementation.

## 8. Verification

### 8.1 Automated results

| Check | Result |
| --- | --- |
| Core unit and doc tests | Pass |
| Protocol round trip and version rejection | Pass |
| Binary server TCP handshake and snapshot | Pass |
| Workspace compile, all targets | Pass |
| Clippy with warnings denied | Pass |
| Rustdoc generation with missing-doc warnings | Pass |
| Live server-to-capture path | Pass, 1280 x 800 PNG |

Observed totals at report creation:

- 6 core unit tests.
- 2 protocol tests.
- 1 binary-level TCP integration test.
- 1 core Rustdoc example.
- 10 tests total.

### 8.2 Reproduce

```sh
cargo test --workspace
cargo clippy --workspace --all-targets -- -D warnings
cargo doc --workspace --no-deps
cargo run -p warehouse-core --example integrator_benchmark
```

### 8.3 Live demonstration

Terminal A:

```sh
cargo run -p warehouse-server -- --bind 127.0.0.1:9001 --seed 7
```

Terminal B:

```sh
cargo run -p warehouse-viewer -- --server 127.0.0.1:9001
```

The intended five-minute demonstration is:

1. Show the live grid and explain racks, pickups, and deliveries.
2. Point out assignment, A* route lines, acceleration, and steady-state motion.
3. Click a robot and trace pickup, in-transit, and delivered states.
4. Stop and restart the viewer to show reconnection and full-state recovery.
5. Run the integration and unit tests in a third terminal.

## 9. Project management

The work was organized into small, independently verifiable milestones.

| Milestone | Deliverable | Verification |
| --- | --- | --- |
| M1 | Workspace, rustdoc contracts, toolchain | `cargo check` |
| M2 | Warehouse, A*, package lifecycle, integration | Core tests |
| M3 | Versioned protocol and Tokio server | Protocol and TCP tests |
| M4 | Native egui viewer and capture fallback | Headless render |
| M5 | Report, presentation, final repository | Visual and quality gates |

Implementation commits:

- `31f08ed` Build deterministic warehouse simulation core.
- `9694b43` Add versioned TCP protocol and fixed-rate simulation server.
- `bc8f3b5` Create native egui fleet operations viewer.
- `320e229` Add numerical benchmarks, headless rendering, and TCP smoke tests.
- `c3bd8d8` Document architecture, validation, and delivery constraints.
- `0001a9e` Add twelve-slide technical project presentation.

The repository is initialized on `main`, the worktree is clean, and Git object
integrity passes `git fsck --full`. Any later report-only commit does not change
the implementation hashes above.

## 10. Challenges and resolutions

### 10.1 navier API mismatch

The suggested crate name is real, but its API is specialized finite-volume
transport rather than generic particle integration. Resolution: use its
`PeriodicTransport::evolve` for the traffic ODE and document the local Verlet
implementation used for point robots. This preserves both numerical rigor and
API accuracy.

### 10.2 Headless GUI capture

The interactive application launched, but the environment exposed no GPU
adapter and the operating-system screenshot service could not access a display.
Resolution: build a headless capture binary that subscribes over TCP and
rasterizes the actual epaint triangles on the CPU. The interactive renderer
still uses eframe and egui normally.

### 10.3 Slow-client overload

An unbounded per-client queue could grow if rendering stalled. Resolution:
watch-channel coalescing keeps only the latest complete state. Some frames are
dropped, but the client never processes stale state indefinitely.

### 10.4 Hosting credentials

A local Git repository and focused commits exist. The environment has no
GitHub CLI, GitHub/GitLab token, or configured remote. The hosted-service
requirement therefore remains an external release step. Once a repository URL
is supplied, the exact remaining commands are:

```sh
git remote add origin <repository-url>
git push -u origin main
```

### 10.5 License

`navier` is AGPL-3.0-only. The workspace declares AGPL-3.0-only, and the report
records the obligation for redistribution and network deployment.

## 11. Limitations and future work

- The demonstration ends after all packages are delivered. Add deterministic
  replenishment for an indefinitely changing workload.
- Collision handling is local and first-order. Add space-time reservations or a
  prioritized planner for dense fleets.
- Every snapshot repeats static geometry. Add an initial map message and state
  deltas for larger warehouses.
- The custom JSON protocol has no authentication or TLS. Add transport security
  before exposing it beyond a trusted network.
- The traffic field is diagnostic. Use it in route cost or dispatch decisions in
  a calibrated controller.
- Hosted-source publication remains pending a repository URL or credentials.

## 12. References

1. Navier 0.2.0, periodic ODE transport API:
   <https://docs.rs/navier/0.2.0/navier/periodic/struct.PeriodicTransport.html>
2. Pathfinding 4.16.0, A* API:
   <https://docs.rs/pathfinding/4.16.0/pathfinding/fn.astar.html>
3. Tokio, `watch` and time interval documentation:
   <https://docs.rs/tokio/1.47/tokio/sync/watch/index.html>
4. egui, immediate-mode GUI documentation:
   <https://docs.rs/egui/0.37.0/egui/>
5. Eframe, native application runner:
   <https://docs.rs/eframe/0.37.0/eframe/>
6. Serde JSON, data model:
   <https://docs.rs/serde_json/1/serde_json/>
7. IEEE 754 floating-point standard, numerical behavior:
   <https://doi.org/10.1109/IEEESTD.2019.8766229>
8. GNU Affero General Public License v3:
   <https://www.gnu.org/licenses/agpl-3.0.html>

## Appendix A. Source map

| Concern | Primary source |
| --- | --- |
| Map and tile geometry | `crates/warehouse-core/src/warehouse.rs` |
| A* routing | `crates/warehouse-core/src/path.rs` |
| Robot integration | `crates/warehouse-core/src/motion.rs` |
| Dispatch and lifecycle | `crates/warehouse-core/src/simulation.rs` |
| navier traffic pressure | `crates/warehouse-core/src/traffic.rs` |
| Wire messages | `crates/warehouse-protocol/src/lib.rs` |
| Fixed tick and fan-out | `crates/warehouse-server/src/main.rs` |
| Native rendering | `crates/warehouse-viewer/src/ui.rs` |
| TCP viewer thread | `crates/warehouse-viewer/src/network.rs` |
| Headless capture | `crates/warehouse-viewer/src/bin/warehouse-capture.rs` |
