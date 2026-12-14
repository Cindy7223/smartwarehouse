//! Background TCP subscription used by the native viewer.

use std::io::{BufRead, BufReader, Write};
use std::net::TcpStream;
use std::sync::mpsc::{self, Receiver};
use std::thread;
use std::time::Duration;
use warehouse_core::SimulationSnapshot;
use warehouse_protocol::{
    ClientMessage, PROTOCOL_VERSION, ServerMessage, ServerHello,
};

/// Events delivered from the network thread to the render loop.
pub enum ConnectionEvent {
    /// Human-readable connection state for the status rail.
    Status(String),
    /// Complete authoritative simulation state.
    Snapshot(Box<SimulationSnapshot>),
    /// Parsed handshake metadata.
    Hello(ServerHello),
}

/// Starts a reconnecting viewer client and returns its event stream.
pub fn spawn_connection(address: String) -> Receiver<ConnectionEvent> {
    let (sender, receiver) = mpsc::channel();
    thread::spawn(move || {
        loop {
            let _ = sender.send(ConnectionEvent::Status(format!("CONNECTING {address}")));
            match TcpStream::connect(&address) {
                Ok(mut stream) => {
                    stream.set_nodelay(true).ok();
                    let subscribe = ClientMessage::Subscribe {
                        protocol_version: PROTOCOL_VERSION,
                        client_name: "warehouse-egui".to_owned(),
                    };
                    if let Ok(frame) = subscribe.to_line()
                        && stream.write_all(frame.as_bytes()).is_err()
                    {
                        let _ = sender.send(ConnectionEvent::Status(
                            "HANDSHAKE FAILED".to_owned(),
                        ));
                        thread::sleep(Duration::from_secs(2));
                        continue;
                    }
                    let _ = sender.send(ConnectionEvent::Status("CONNECTED".to_owned()));
                    let reader = BufReader::new(stream);
                    for line in reader.lines() {
                        let Ok(line) = line else {
                            break;
                        };
                        let Ok(message) = ServerMessage::from_json(&line) else {
                            continue;
                        };
                        match message {
                            ServerMessage::Hello(hello) => {
                                if hello.protocol_version != PROTOCOL_VERSION {
                                    let _ = sender.send(ConnectionEvent::Status(format!(
                                        "PROTOCOL {} (expected {})",
                                        hello.protocol_version, PROTOCOL_VERSION
                                    )));
                                    break;
                                }
                                let _ = sender.send(ConnectionEvent::Hello(hello));
                            }
                            ServerMessage::Snapshot(snapshot) => {
                                let _ = sender.send(ConnectionEvent::Snapshot(Box::new(snapshot)));
                            }
                            ServerMessage::Error { message } => {
                                let _ = sender.send(ConnectionEvent::Status(format!(
                                    "SERVER ERROR: {message}"
                                )));
                            }
                            ServerMessage::Pong { .. } => {}
                        }
                    }
                }
                Err(error) => {
                    let _ =
                        sender.send(ConnectionEvent::Status(format!("OFFLINE: {error}")));
                }
            }
            thread::sleep(Duration::from_secs(2));
        }
    });
    receiver
}

