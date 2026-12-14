# Smart Warehouse Simulator

A Rust simulation of a multi-robot warehouse. A Tokio server owns the
authoritative 60 Hz simulation and broadcasts complete 20 Hz snapshots over a
versioned TCP protocol. A native `egui` client renders the moving robots,
packages, routes, pickup stations, delivery stations, and fleet telemetry.

![Live warehouse operations](outputs/warehouse-live.png)

## Architecture

| Crate | Responsibility |
| --- | --- |
| `warehouse-core` | Grid, package dispatcher, A* routing, motion, numerical methods |
| `warehouse-protocol` | Versioned serde message types and TCP framing |
| `warehouse-server` | Tokio listener, fixed-rate tick loop, state broadcaster |
| `warehouse-viewer` | Native `egui` client and headless evidence renderer |

The simulation core does not depend on Tokio or egui. Network and rendering
code depend inward on the core, which keeps deterministic tests fast and makes
alternative clients possible.

## Requirements

- Rust 1.98 or newer
- A desktop graphics environment for the interactive viewer

The pinned `navier` release requires Rust 1.98, so that is the workspace MSRV.

## Build and test

```sh
cargo build --workspace
cargo test --workspace
cargo clippy --workspace --all-targets -- -D warnings
cargo doc --workspace --no-deps --open
```

The integration test starts the compiled server on an ephemeral port, performs
the TCP handshake, and verifies a complete snapshot.

## Live demonstration

Start the simulation server:

```sh
cargo run -p warehouse-server -- --bind 127.0.0.1:9001 --seed 7
```

In a second terminal, start the viewer:

```sh
cargo run -p warehouse-viewer -- --server 127.0.0.1:9001
```

Useful server options:

- `--seed N` selects deterministic package destinations.
- `--ticks N` stops after `N` 60 Hz steps; omit it for continuous operation.
- `--bind ADDRESS` changes the listen address.

The viewer reconnects automatically if the stream drops. Click a robot to select
it, and use `SHOW ROUTES` to toggle route overlays.

## Headless evidence capture

The `warehouse-capture` binary connects to a running server, receives a real
snapshot, renders the same egui view through a software epaint rasterizer, and
writes a PNG:

```sh
cargo run -p warehouse-viewer --bin warehouse-capture -- \
  --server 127.0.0.1:9001 \
  --output outputs/warehouse-live.png
```

This path exists for CI and environments without a desktop window server. It
does not replace the interactive viewer.

## Network protocol

Frames are UTF-8 JSON objects followed by a newline. The maximum accepted frame
is 1 MiB. The server sends `hello` before `snapshot` values. Clients send
`subscribe` with the protocol version and may send `ping`. Full snapshots make
late joining and reconnection stateless.

Example server frame:

```json
{"type":"hello","payload":{"protocol_version":1,"tick_rate_hz":60,"snapshot_rate_hz":20,"server_name":"Smart Warehouse Core"}}
```

The authoritative message schema is documented in
`crates/warehouse-protocol/src/lib.rs`.

## Numerical benchmark

```sh
cargo run -p warehouse-core --example integrator_benchmark
```

For constant acceleration over one second, semi-implicit Euler has an endpoint
position error equal to `0.5 * a * dt`; velocity Verlet is exact for this
constant-acceleration case. The robot motion uses velocity Verlet. The separate
traffic model uses `navier`'s finite-volume ODE evolution. See
`outputs/integrator-benchmark.csv`.

## Documentation

- Full report: `outputs/Smart_Warehouse_Report.md`
- Presentation: `outputs/Smart_Warehouse_Simulator_Presentation.pptx`
- Rustdoc: run `cargo doc --workspace --no-deps --open`

## License

AGPL-3.0-only. The `navier` dependency uses the same copyleft license.
