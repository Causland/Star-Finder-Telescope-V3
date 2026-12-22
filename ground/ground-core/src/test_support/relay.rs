//! A TCP relay that sits between a `Session` and a telescope so a test can cut the link on
//! demand: `sever` drops every relayed connection, `refuse` turns new ones away.

use std::net::SocketAddr;
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use std::sync::{Arc, Mutex};
use tokio::io::copy_bidirectional;
use tokio::net::{TcpListener, TcpStream};
use tokio::sync::watch;
use tokio::task::JoinHandle;

struct Shared {
    upstream: Mutex<SocketAddr>,
    refusing: AtomicBool,
    connections: AtomicU32,
    /// Bumped by `sever`; a relayed connection ends when it changes.
    sever: watch::Sender<u64>,
}

/// Listens on a local port and forwards each connection to the upstream address.
pub struct Relay {
    addr: SocketAddr,
    shared: Arc<Shared>,
    accept: JoinHandle<()>,
}

impl Relay {
    pub async fn start(upstream: SocketAddr) -> Relay {
        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();
        let shared = Arc::new(Shared {
            upstream: Mutex::new(upstream),
            refusing: AtomicBool::new(false),
            connections: AtomicU32::new(0),
            sever: watch::channel(0).0,
        });
        let accept = tokio::spawn(accept_loop(listener, shared.clone()));
        Relay {
            addr,
            shared,
            accept,
        }
    }

    pub fn addr(&self) -> SocketAddr {
        self.addr
    }

    /// Closes every relayed connection, both directions.
    pub fn sever(&self) {
        self.shared.sever.send_modify(|generation| *generation += 1);
    }

    /// While on, accepted connections are closed at once.
    pub fn refuse(&self, on: bool) {
        self.shared.refusing.store(on, Ordering::SeqCst);
    }

    /// Where the next accepted connection is relayed to.
    pub fn set_upstream(&self, upstream: SocketAddr) {
        *self.shared.upstream.lock().unwrap() = upstream;
    }

    /// Connections accepted and relayed so far.
    pub fn connections(&self) -> u32 {
        self.shared.connections.load(Ordering::SeqCst)
    }
}

impl Drop for Relay {
    fn drop(&mut self) {
        self.accept.abort();
        self.sever();
    }
}

async fn accept_loop(listener: TcpListener, shared: Arc<Shared>) {
    loop {
        let Ok((client, _)) = listener.accept().await else {
            continue;
        };
        if shared.refusing.load(Ordering::SeqCst) {
            drop(client);
            continue;
        }
        // Subscribe before spawning so a sever right after the accept still ends it.
        let severed = shared.sever.subscribe();
        tokio::spawn(relay_connection(client, shared.clone(), severed));
    }
}

async fn relay_connection(
    mut client: TcpStream,
    shared: Arc<Shared>,
    mut severed: watch::Receiver<u64>,
) {
    let upstream = *shared.upstream.lock().unwrap();
    let Ok(mut server) = TcpStream::connect(upstream).await else {
        return;
    };
    shared.connections.fetch_add(1, Ordering::SeqCst);
    tokio::select! {
        _ = copy_bidirectional(&mut client, &mut server) => {}
        _ = severed.changed() => {}
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::Duration;
    use tokio::io::{AsyncReadExt, AsyncWriteExt};
    use tokio::net::{TcpListener, TcpStream};
    use tokio::time::timeout;

    const WAIT: Duration = Duration::from_secs(2);

    async fn upstream() -> (TcpListener, SocketAddr) {
        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();
        (listener, addr)
    }

    /// A client through the relay and the upstream end of the same connection.
    async fn pair(relay: &Relay, listener: &TcpListener) -> (TcpStream, TcpStream) {
        let client = TcpStream::connect(relay.addr()).await.unwrap();
        let (server, _) = timeout(WAIT, listener.accept()).await.unwrap().unwrap();
        (client, server)
    }

    async fn reads_eof(stream: &mut TcpStream) -> bool {
        let mut buf = [0u8; 8];
        matches!(
            timeout(WAIT, stream.read(&mut buf)).await,
            Ok(Ok(0) | Err(_))
        )
    }

    #[tokio::test]
    async fn bytes_pass_both_ways() {
        let (listener, addr) = upstream().await;
        let relay = Relay::start(addr).await;
        let (mut client, mut server) = pair(&relay, &listener).await;
        client.write_all(b"ping").await.unwrap();
        let mut buf = [0u8; 4];
        timeout(WAIT, server.read_exact(&mut buf))
            .await
            .unwrap()
            .unwrap();
        assert_eq!(&buf, b"ping");
        server.write_all(b"pong").await.unwrap();
        timeout(WAIT, client.read_exact(&mut buf))
            .await
            .unwrap()
            .unwrap();
        assert_eq!(&buf, b"pong");
        assert_eq!(relay.connections(), 1);
    }

    #[tokio::test]
    async fn sever_closes_both_sides() {
        let (listener, addr) = upstream().await;
        let relay = Relay::start(addr).await;
        let (mut client, mut server) = pair(&relay, &listener).await;
        relay.sever();
        assert!(reads_eof(&mut client).await);
        assert!(reads_eof(&mut server).await);
        // A later connection works again.
        let (mut client, mut server) = pair(&relay, &listener).await;
        client.write_all(b"x").await.unwrap();
        let mut buf = [0u8; 1];
        timeout(WAIT, server.read_exact(&mut buf))
            .await
            .unwrap()
            .unwrap();
        assert_eq!(relay.connections(), 2);
    }

    #[tokio::test]
    async fn refuse_closes_new_connections_and_off_restores() {
        let (listener, addr) = upstream().await;
        let relay = Relay::start(addr).await;
        relay.refuse(true);
        let mut client = TcpStream::connect(relay.addr()).await.unwrap();
        assert!(reads_eof(&mut client).await);
        assert_eq!(relay.connections(), 0);
        relay.refuse(false);
        let (mut client, mut server) = pair(&relay, &listener).await;
        client.write_all(b"ok").await.unwrap();
        let mut buf = [0u8; 2];
        timeout(WAIT, server.read_exact(&mut buf))
            .await
            .unwrap()
            .unwrap();
        assert_eq!(&buf, b"ok");
        assert_eq!(relay.connections(), 1);
    }

    #[tokio::test]
    async fn set_upstream_applies_to_the_next_connection() {
        let (first, first_addr) = upstream().await;
        let (second, second_addr) = upstream().await;
        let relay = Relay::start(first_addr).await;
        let (_client_a, _server_a) = pair(&relay, &first).await;
        relay.set_upstream(second_addr);
        let (mut client_b, mut server_b) = pair(&relay, &second).await;
        client_b.write_all(b"b").await.unwrap();
        let mut buf = [0u8; 1];
        timeout(WAIT, server_b.read_exact(&mut buf))
            .await
            .unwrap()
            .unwrap();
        assert_eq!(&buf, b"b");
    }
}
