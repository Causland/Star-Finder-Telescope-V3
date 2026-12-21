use super::*;
use ground_core::test_support::{Fake, accept_fake, send_telemetry_to};
use starfinder_proto::{Mode, RejectReason, Telemetry, request};
use std::time::Instant;
use tokio::net::TcpListener;
use tokio::time::timeout;

const WAIT: Duration = Duration::from_secs(2);

fn config() -> ControllerConfig {
    ControllerConfig {
        stop_retry_backoff: Duration::from_millis(20),
        ..ControllerConfig::default()
    }
}

fn spawn() -> ControllerHandle {
    ControllerHandle::spawn(&tokio::runtime::Handle::current(), config())
}

/// A UDP port that was free a moment ago, for the controller to bind telemetry on.
fn free_udp_port() -> u16 {
    let socket = std::net::UdpSocket::bind("127.0.0.1:0").unwrap();
    socket.local_addr().unwrap().port()
}

fn local(port: u16) -> SocketAddr {
    SocketAddr::from(([127, 0, 0, 1], port))
}

async fn wait_snapshot(
    controller: &ControllerHandle,
    f: impl FnMut(&Arc<Snapshot>) -> bool,
) -> Arc<Snapshot> {
    let mut snapshot = controller.snapshot();
    match timeout(WAIT, snapshot.wait_for(f)).await {
        Ok(Ok(snapshot)) => snapshot.clone(),
        _ => panic!(
            "snapshot never matched; last: {:?}",
            controller.snapshot().borrow()
        ),
    }
}

/// Connects the controller to a fake telescope on `listener`, telemetry on `port`.
async fn connect(controller: &ControllerHandle, listener: &TcpListener, port: u16) -> Fake {
    let telescope = listener.local_addr().unwrap();
    controller.send(Intent::Connect {
        telescope,
        telemetry: local(port),
    });
    let (fake, _) = accept_fake(listener, 1).await;
    wait_snapshot(controller, |s| {
        s.connection == ConnectionView::Connected { telescope }
    })
    .await;
    fake
}

async fn connected() -> (ControllerHandle, Fake, u16) {
    let controller = spawn();
    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let port = free_udp_port();
    let fake = connect(&controller, &listener, port).await;
    (controller, fake, port)
}

fn hold(time_us: u64) -> Telemetry {
    Telemetry {
        telescope_time_us: time_us,
        mode: Mode::Hold as i32,
        ..Default::default()
    }
}

fn is_abort(command: &request::Command) -> bool {
    matches!(command, request::Command::TrajectoryAbort(_))
}

fn logged(snapshot: &Snapshot, kind: LogKind) -> bool {
    snapshot.log.iter().any(|entry| entry.kind == kind)
}

#[tokio::test]
async fn connect_publishes_connected_and_telemetry() {
    let (controller, _fake, port) = connected().await;
    send_telemetry_to(port, hold(1_000_000)).await;
    let snapshot = wait_snapshot(&controller, |s| s.telemetry.is_some()).await;
    assert_eq!(snapshot.telemetry.as_ref().unwrap().mode(), Mode::Hold);
    assert!(snapshot.counters.telemetry_count >= 1);
}

#[tokio::test]
async fn connect_failure_is_shown() {
    let controller = spawn();
    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let taken = std::net::UdpSocket::bind("127.0.0.1:0").unwrap();
    let telemetry = taken.local_addr().unwrap();
    let os_error = std::net::UdpSocket::bind(telemetry)
        .unwrap_err()
        .to_string();
    controller.send(Intent::Connect {
        telescope: listener.local_addr().unwrap(),
        telemetry,
    });
    let snapshot = wait_snapshot(&controller, |s| {
        matches!(s.connection, ConnectionView::Failed { .. })
    })
    .await;
    let ConnectionView::Failed { error } = &snapshot.connection else {
        unreachable!()
    };
    assert!(error.contains(&os_error), "{error:?} lacks {os_error:?}");
    assert!(logged(&snapshot, LogKind::Warning));
}

#[tokio::test]
async fn link_close_is_shown_with_reason() {
    let (controller, fake, _) = connected().await;
    drop(fake);
    let snapshot = wait_snapshot(&controller, |s| {
        matches!(s.connection, ConnectionView::Closed { .. })
    })
    .await;
    let ConnectionView::Closed { reason } = &snapshot.connection else {
        unreachable!()
    };
    assert!(!reason.is_empty());
}

#[tokio::test]
async fn stop_when_idle_sends_trajectory_abort() {
    let (controller, mut fake, port) = connected().await;
    send_telemetry_to(port, hold(1_000_000)).await;
    wait_snapshot(&controller, |s| s.telemetry.is_some()).await;
    controller.send(Intent::Stop);
    assert!(is_abort(&fake.next_command().await));
    fake.accept().await;
    wait_snapshot(&controller, |s| logged(s, LogKind::Command)).await;
}

#[tokio::test]
async fn rejected_stop_is_retried_until_accepted() {
    let (controller, mut fake, port) = connected().await;
    send_telemetry_to(port, hold(1_000_000)).await;
    wait_snapshot(&controller, |s| s.telemetry.is_some()).await;
    controller.send(Intent::Stop);

    assert!(is_abort(&fake.next_command().await));
    fake.reject(RejectReason::WrongMode).await;
    wait_snapshot(&controller, |s| s.stop_unconfirmed.is_some()).await;

    assert!(is_abort(&fake.next_command().await));
    fake.reject(RejectReason::WrongMode).await;

    assert!(is_abort(&fake.next_command().await));
    fake.accept().await;
    let snapshot = wait_snapshot(&controller, |s| s.stop_unconfirmed.is_none()).await;
    assert!(logged(&snapshot, LogKind::Rejected));
    fake.expect_no_command(Duration::from_millis(100)).await;
}

#[tokio::test]
async fn connect_while_connected_replaces_the_session() {
    let (controller, mut first, port) = connected().await;
    let second = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let telescope = second.local_addr().unwrap();
    controller.send(Intent::Connect {
        telescope,
        telemetry: local(port),
    });

    assert!(is_abort(&first.next_command().await));
    first.accept().await;
    assert!(first.try_next_command().await.is_none());

    let (_second, _) = accept_fake(&second, 1).await;
    wait_snapshot(&controller, |s| {
        s.connection == ConnectionView::Connected { telescope }
    })
    .await;
}

#[tokio::test]
async fn exit_sends_a_stop_and_completes() {
    let (controller, mut fake, _) = connected().await;
    let (done, exited) = oneshot::channel();
    let start = Instant::now();
    controller.send(Intent::Exit(done));
    assert!(is_abort(&fake.next_command().await));
    fake.accept().await;
    let wait = config().exit_stop_wait;
    timeout(wait.saturating_sub(start.elapsed()), exited)
        .await
        .expect("exit did not complete in time")
        .unwrap();
    // The controller has stopped; sending more is harmless.
    controller.send(Intent::Stop);
}
