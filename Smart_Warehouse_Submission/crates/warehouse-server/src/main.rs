//! Command-line entry point for the warehouse simulation server.

use std::error::Error;
use std::net::SocketAddr;
use std::time::Duration;
use tokio::io::{AsyncBufReadExt, AsyncWriteExt, BufReader};
use tokio::net::TcpListener;
use tokio::sync::watch;
use tokio::time::{MissedTickBehavior, interval};
use warehouse_core::{FIXED_DT, Simulation};

const DEFAULT_BIND: &str = "127.0.0.1:9001";

/// Runs the authoritative fixed-step simulation and TCP broadcaster.
#[tokio::main]
async fn main() -> Result<(), Box<dyn Error>> {
    let mut args = std::env::args().skip(1);
    let mut bind = DEFAULT_BIND.to_owned();
    let mut seed = 7_u64;
    let mut tick_limit = 0_u64;

    while let Some(argument) = args.next() {
        match argument.as_str() {
            "--bind" => bind = args.next().ok_or("--bind requires an address")?,
            "--seed" => seed = args.next().ok_or("--seed requires a number")?.parse()?,
            "--ticks" => {
                tick_limit = args.next().ok_or("--ticks requires a number")?.parse()?
            }
            "--help" | "-h" => {
                println!(
                    "Smart Warehouse server\n\n\
                     Usage: warehouse-server [--bind ADDRESS] [--seed N] [--ticks N]\n\n\
                     --bind   TCP listen address (default {DEFAULT_BIND})\n\
                     --seed   deterministic scenario seed (default 7)\n\
                     --ticks  stop after N 60 Hz ticks; 0 runs continuously"
                );
                return Ok(());
            }
            unknown => return Err(format!("unknown argument: {unknown}").into()),
        }
    }

    let address: SocketAddr = bind.parse()?;
    let listener = TcpListener::bind(address).await?;
    let bound_address = listener.local_addr()?;
    println!("warehouse-server listening on {bound_address}");

    let mut simulation = Simulation::new(seed);
    let (snapshot_sender, snapshot_receiver) = watch::channel(simulation.snapshot());
    tokio::spawn(accept_loop(listener, snapshot_receiver));

    let mut ticker = interval(Duration::from_secs_f64(FIXED_DT));
    ticker.set_missed_tick_behavior(MissedTickBehavior::Skip);
    // Tokio intervals complete immediately once. Consume that first tick so
    // startup and client attachment happen before the first simulation step.
    ticker.tick().await;

    tokio::select! {
        _ = async {
            loop {
                ticker.tick().await;
                simulation.step(FIXED_DT);
                let tick = simulation.snapshot().tick;
                // The simulation remains 60 Hz while clients receive 20 complete
                // states per second. One watch slot coalesces overload naturally:
                // a slow client skips obsolete snapshots and always renders recent
                // state rather than growing an unbounded queue.
                if tick.is_multiple_of(3) {
                    snapshot_sender.send_replace(simulation.snapshot());
                }
                if tick_limit != 0 && tick >= tick_limit {
                    println!("tick limit reached at t={:.2}s", tick as f64 * FIXED_DT);
                    break;
                }
            }
        } => {}
        _ = tokio::signal::ctrl_c() => {
            println!("shutdown requested");
        }
    }
    Ok(())
}

async fn accept_loop(
    listener: TcpListener,
    snapshots: watch::Receiver<warehouse_core::SimulationSnapshot>,
) {
    loop {
        match listener.accept().await {
            Ok((stream, peer)) => {
                println!("viewer connected: {peer}");
                tokio::spawn(serve_client(stream, snapshots.clone()));
            }
            Err(error) => {
                eprintln!("accept failed: {error}");
                return;
            }
        }
    }
}

async fn serve_client(
    stream: tokio::net::TcpStream,
    mut snapshots: watch::Receiver<warehouse_core::SimulationSnapshot>,
) {
    let (reader, mut writer) = stream.into_split();
    let mut reader = BufReader::new(reader);
    let hello = warehouse_protocol::ServerMessage::Hello(warehouse_protocol::ServerHello {
        protocol_version: warehouse_protocol::PROTOCOL_VERSION,
        tick_rate_hz: warehouse_protocol::TICK_RATE_HZ,
        snapshot_rate_hz: warehouse_protocol::SNAPSHOT_RATE_HZ,
        server_name: "Smart Warehouse Core".to_owned(),
    });
    let Ok(hello) = hello.to_line() else {
        return;
    };
    if writer.write_all(hello.as_bytes()).await.is_err() {
        return;
    }

    let mut line = String::new();
    loop {
        tokio::select! {
            changed = snapshots.changed() => {
                if changed.is_err() {
                    break;
                }
                let message = warehouse_protocol::ServerMessage::Snapshot(snapshots.borrow().clone());
                let Ok(encoded) = message.to_line() else {
                    break;
                };
                if writer.write_all(encoded.as_bytes()).await.is_err() {
                    break;
                }
            }
            read = reader.read_line(&mut line) => {
                match read {
                    Ok(0) | Err(_) => break,
                    Ok(_) => {
                        let response = match warehouse_protocol::ClientMessage::from_json(line.trim_end()) {
                            Ok(warehouse_protocol::ClientMessage::Ping { nonce }) => {
                                warehouse_protocol::ServerMessage::Pong { nonce }
                            }
                            Ok(warehouse_protocol::ClientMessage::Subscribe { client_name, .. }) => {
                                println!("viewer subscribed: {client_name}");
                                line.clear();
                                continue;
                            }
                            Err(error) => warehouse_protocol::ServerMessage::Error {
                                message: error.to_string(),
                            },
                        };
                        line.clear();
                        let Ok(encoded) = response.to_line() else {
                            break;
                        };
                        if writer.write_all(encoded.as_bytes()).await.is_err() {
                            break;
                        }
                    }
                }
            }
        }
    }
    println!("viewer disconnected");
}
