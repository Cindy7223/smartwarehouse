//! End-to-end smoke test for the binary server and public wire protocol.

use std::io::{BufRead, BufReader, Write};
use std::process::{Command, Stdio};
use warehouse_protocol::{ClientMessage, PROTOCOL_VERSION, ServerMessage};

#[test]
fn client_receives_hello_and_state_from_binary_server() {
    let executable = env!("CARGO_BIN_EXE_warehouse-server");
    let mut child = Command::new(executable)
        .args(["--bind", "127.0.0.1:0", "--ticks", "12"])
        .stdout(Stdio::piped())
        .stderr(Stdio::inherit())
        .spawn()
        .expect("server should start");
    let stdout = child.stdout.take().expect("server stdout should be piped");
    let mut output = BufReader::new(stdout);
    let mut line = String::new();
    output.read_line(&mut line).expect("startup line");
    let address = line
        .trim()
        .rsplit_once(' ')
        .expect("startup address")
        .1
        .to_owned();

    let mut stream = std::net::TcpStream::connect(address).expect("connect to server");
    let subscription = ClientMessage::Subscribe {
        protocol_version: PROTOCOL_VERSION,
        client_name: "tcp-smoke-test".to_owned(),
    };
    stream
        .write_all(subscription.to_line().expect("encode subscription").as_bytes())
        .expect("send subscription");
    let mut reader = BufReader::new(stream);

    let mut saw_hello = false;
    let mut saw_snapshot = false;
    for _ in 0..4 {
        let mut frame = String::new();
        if reader.read_line(&mut frame).expect("read protocol frame") == 0 {
            break;
        }
        match ServerMessage::from_json(frame.trim_end()).expect("valid protocol message") {
            ServerMessage::Hello(hello) => {
                assert_eq!(hello.protocol_version, PROTOCOL_VERSION);
                saw_hello = true;
            }
            ServerMessage::Snapshot(snapshot) => {
                assert!(!snapshot.robots.is_empty());
                assert_eq!(snapshot.warehouse.rows(), 17);
                saw_snapshot = true;
                break;
            }
            _ => {}
        }
    }
    assert!(saw_hello, "handshake must be the first readable frame");
    assert!(saw_snapshot, "client must receive authoritative state");
    child.wait().expect("server should stop at the tick limit");
}
