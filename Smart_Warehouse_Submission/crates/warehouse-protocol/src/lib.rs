//! Versioned newline-delimited JSON protocol shared by server and viewer.
//!
//! Each frame is one UTF-8 JSON object followed by `\n`. The server sends a
//! [`ServerMessage::Hello`] first, followed by complete
//! [`ServerMessage::Snapshot`] values. Clients may send a versioned
//! [`ClientMessage::Subscribe`] and occasional [`ClientMessage::Ping`] frames.
//! Full-state snapshots make a late joiner immediately useful and keep client
//! reconnection stateless. At 20 Hz on the included demo map, a snapshot remains
//! far below the one-megabyte frame ceiling.

#![warn(missing_docs)]

use serde::{Deserialize, Serialize};
use warehouse_core::SimulationSnapshot;

/// Protocol schema version. Incompatible changes increment this value.
pub const PROTOCOL_VERSION: u16 = 1;

/// Maximum accepted UTF-8 JSON frame size.
pub const MAX_FRAME_BYTES: usize = 1_048_576;

/// Server simulation frequency.
pub const TICK_RATE_HZ: u16 = 60;

/// State broadcast frequency.
pub const SNAPSHOT_RATE_HZ: u16 = 20;

/// Initial server frame.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct ServerHello {
    /// Protocol schema version.
    pub protocol_version: u16,
    /// Authoritative simulation rate.
    pub tick_rate_hz: u16,
    /// Full-state broadcast rate.
    pub snapshot_rate_hz: u16,
    /// Human-readable server identity.
    pub server_name: String,
}

/// Messages sent by the server.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "type", content = "payload", rename_all = "snake_case")]
pub enum ServerMessage {
    /// Version and timing handshake.
    Hello(ServerHello),
    /// Complete authoritative simulation state.
    Snapshot(SimulationSnapshot),
    /// Reply to a client liveness probe.
    Pong {
        /// Nonce echoed from [`ClientMessage::Ping`].
        nonce: u64,
    },
    /// A recoverable protocol or subscription error.
    Error {
        /// Stable human-readable description.
        message: String,
    },
}

/// Messages accepted from a viewer or monitoring client.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum ClientMessage {
    /// Requests the stream after validating the protocol version.
    Subscribe {
        /// Viewer's protocol schema version.
        protocol_version: u16,
        /// Display name included in server logs.
        client_name: String,
    },
    /// Round-trip liveness probe.
    Ping {
        /// Opaque value returned by the server.
        nonce: u64,
    },
}

impl ServerMessage {
    /// Serializes a message as one newline-terminated protocol frame.
    pub fn to_line(&self) -> Result<String, serde_json::Error> {
        let mut encoded = serde_json::to_string(self)?;
        encoded.push('\n');
        Ok(encoded)
    }

    /// Parses one frame without its trailing newline.
    pub fn from_json(line: &str) -> Result<Self, ProtocolError> {
        if line.len() > MAX_FRAME_BYTES {
            return Err(ProtocolError::FrameTooLarge);
        }
        serde_json::from_str(line).map_err(ProtocolError::Json)
    }
}

impl ClientMessage {
    /// Serializes a message as one newline-terminated client frame.
    pub fn to_line(&self) -> Result<String, serde_json::Error> {
        let mut encoded = serde_json::to_string(self)?;
        encoded.push('\n');
        Ok(encoded)
    }

    /// Parses a client frame and validates the shared schema version.
    pub fn from_json(line: &str) -> Result<Self, ProtocolError> {
        if line.len() > MAX_FRAME_BYTES {
            return Err(ProtocolError::FrameTooLarge);
        }
        let message: Self = serde_json::from_str(line).map_err(ProtocolError::Json)?;
        if let Self::Subscribe {
            protocol_version, ..
        } = message
            && protocol_version != PROTOCOL_VERSION
        {
            return Err(ProtocolError::Version {
                expected: PROTOCOL_VERSION,
                actual: protocol_version,
            });
        }
        Ok(message)
    }
}

/// Protocol decoding failure.
#[derive(Debug)]
pub enum ProtocolError {
    /// Frame exceeded [`MAX_FRAME_BYTES`].
    FrameTooLarge,
    /// JSON did not conform to the expected tagged schema.
    Json(serde_json::Error),
    /// Client and server protocol versions differ.
    Version {
        /// Server schema version.
        expected: u16,
        /// Client schema version.
        actual: u16,
    },
}

impl std::fmt::Display for ProtocolError {
    fn fmt(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::FrameTooLarge => write!(formatter, "protocol frame exceeds one MiB"),
            Self::Json(error) => write!(formatter, "invalid protocol JSON: {error}"),
            Self::Version { expected, actual } => write!(
                formatter,
                "protocol version mismatch: server {expected}, client {actual}"
            ),
        }
    }
}

impl std::error::Error for ProtocolError {}

impl From<serde_json::Error> for ProtocolError {
    fn from(error: serde_json::Error) -> Self {
        Self::Json(error)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use warehouse_core::Simulation;

    #[test]
    fn snapshot_round_trips_as_a_tagged_frame() {
        let snapshot = Simulation::new(9).snapshot();
        let frame = ServerMessage::Snapshot(snapshot.clone()).to_line().unwrap();
        assert!(frame.ends_with('\n'));
        let decoded = ServerMessage::from_json(frame.trim_end()).unwrap();
        assert_eq!(decoded, ServerMessage::Snapshot(snapshot));
    }

    #[test]
    fn subscribe_rejects_bad_version() {
        let error = ClientMessage::from_json(
            r#"{"type":"subscribe","protocol_version":99,"client_name":"test"}"#,
        )
        .unwrap_err();
        assert!(matches!(error, ProtocolError::Version { actual: 99, .. }));
    }
}
