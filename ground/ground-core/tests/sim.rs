//! End-to-end checks of the ground-core session against `telescope-sim`.

mod common;

use common::{SimOptions, SimProcess, wait_for};
use ground_core::config_fields::{Value, partial_config};
use ground_core::focus::{FocusError, FocusLimit, Focuser};
use ground_core::session::{
    LinkState, LogBind, Session, SessionConfig, SessionError, SessionState, TelemetryBind,
};
use ground_core::test_support::relay::Relay;
use ground_core::test_support::{local_live_view, local_logs};
use starfinder_proto::{
    ClearFault, Config, ConfigGet, ConfigReset, ConfigSave, ConfigSet, ConfigSetReply, Mode, Ping,
    RejectReason, Response, SetTelemetryRate, Telemetry, request, response,
};
use std::collections::BTreeMap;
use std::time::Duration;

async fn start() -> (SimProcess, Session) {
    let (sim, telemetry) = SimProcess::start();
    let session = Session::connect(SessionConfig {
        telescope: sim.command,
        telemetry: TelemetryBind::Socket(telemetry),
        logs: local_logs(),
        live_view: local_live_view(),
        ..SessionConfig::default()
    })
    .await
    .expect("connect to telescope-sim");
    (sim, session)
}

fn latest(state: &SessionState) -> Option<&Telemetry> {
    state.telemetry.as_ref().map(|t| &t.message)
}

fn in_mode(mode: Mode) -> impl Fn(&SessionState) -> bool {
    move |s| latest(s).is_some_and(|t| t.mode() == mode)
}

/// The latest telemetry once at least one message has arrived.
async fn first_telemetry(session: &Session) -> Telemetry {
    let state = wait_for(&mut session.state(), Duration::from_secs(2), |s| {
        s.telemetry.is_some()
    })
    .await;
    latest(&state).unwrap().clone()
}

fn angles(t: &Telemetry) -> (f32, f32) {
    (
        t.az.as_ref().map_or(f32::NAN, |a| a.angle_deg),
        t.el.as_ref().map_or(f32::NAN, |a| a.angle_deg),
    )
}

#[tokio::test(flavor = "multi_thread")]
async fn hello_reports_versions() {
    let (_sim, session) = start().await;
    let hello = session.state().borrow().hello.clone();
    assert_eq!(hello.protocol_version, 1);
    assert!(!hello.firmware_version.is_empty());
}

#[tokio::test(flavor = "multi_thread")]
async fn telemetry_arrives_in_hold() {
    let (_sim, session) = start().await;
    let state = wait_for(&mut session.state(), Duration::from_secs(1), |s| {
        s.telemetry_count >= 5
    })
    .await;
    assert_eq!(latest(&state).unwrap().mode(), Mode::Hold);
}

#[tokio::test(flavor = "multi_thread")]
async fn time_sync_maps_telemetry_to_utc() {
    let (_sim, session) = start().await;
    // Several exchanges, so the estimate is the best of many samples, not the first Hello
    // to a freshly started simulator.
    for _ in 0..5 {
        session
            .request(request::Command::Ping(Ping {}))
            .await
            .unwrap();
    }
    let count = session.state().borrow().telemetry_count;
    let state = wait_for(&mut session.state(), Duration::from_secs(2), |s| {
        s.telemetry_count >= count + 3
    })
    .await;
    let estimate = state.time_sync.expect("a time sync estimate");
    let telemetry = state.telemetry.unwrap();
    let utc = estimate.to_utc(telemetry.message.telescope_time_us);
    let error = match utc.duration_since(telemetry.received) {
        Ok(ahead) => ahead,
        Err(behind) => behind.duration(),
    };
    assert!(
        error < Duration::from_millis(50),
        "telemetry maps {error:?} away from its arrival"
    );
    assert!(
        estimate.rtt < Duration::from_millis(20),
        "rtt {:?}",
        estimate.rtt
    );
}

#[tokio::test(flavor = "multi_thread")]
async fn manual_rate_moves_az() {
    let (_sim, session) = start().await;
    let (az0, _) = angles(&first_telemetry(&session).await);
    session.manual_rate(10.0, 0.0).await.unwrap();
    wait_for(
        &mut session.state(),
        Duration::from_secs(1),
        in_mode(Mode::Manual),
    )
    .await;
    tokio::time::sleep(Duration::from_secs(1)).await;
    let (az, _) = angles(latest(&session.state().borrow()).unwrap());
    assert!(az - az0 > 3.0, "az moved from {az0} to {az}");
}

#[tokio::test(flavor = "multi_thread")]
async fn idle_pings_keep_manual_alive() {
    let (_sim, session) = start().await;
    session.manual_rate(5.0, 0.0).await.unwrap();
    wait_for(
        &mut session.state(),
        Duration::from_secs(1),
        in_mode(Mode::Manual),
    )
    .await;
    // Past the telescope's 3 s link silence timeout, with no calls of our own.
    tokio::time::sleep(Duration::from_secs(5)).await;
    let state = session.state().borrow().clone();
    assert_eq!(state.link, LinkState::Connected);
    assert_eq!(latest(&state).unwrap().mode(), Mode::Manual);
}

#[tokio::test(flavor = "multi_thread")]
async fn go_to_reaches_target() {
    let (_sim, session) = start().await;
    let (az0, el0) = angles(&first_telemetry(&session).await);
    let (az_target, el_target) = (az0 + 20.0, el0 + 5.0);
    session.manual_go_to(az_target, el_target).await.unwrap();
    wait_for(&mut session.state(), Duration::from_secs(10), |s| {
        latest(s).is_some_and(|t| {
            let (az, el) = angles(t);
            (az - az_target).abs() <= 3.0 && (el - el_target).abs() <= 3.0
        })
    })
    .await;
}

#[tokio::test(flavor = "multi_thread")]
async fn stop_returns_to_hold() {
    let (_sim, session) = start().await;
    session.manual_rate(10.0, 0.0).await.unwrap();
    wait_for(
        &mut session.state(),
        Duration::from_secs(1),
        in_mode(Mode::Manual),
    )
    .await;
    session.manual_stop().await.unwrap();
    wait_for(
        &mut session.state(),
        Duration::from_secs(1),
        in_mode(Mode::Hold),
    )
    .await;
}

#[tokio::test(flavor = "multi_thread")]
async fn clear_fault_in_hold_is_rejected() {
    let (_sim, session) = start().await;
    let result = session
        .request(request::Command::ClearFault(ClearFault {}))
        .await;
    assert!(
        matches!(
            result,
            Err(SessionError::Rejected {
                reason: RejectReason::NotInFault,
                ..
            })
        ),
        "{result:?}"
    );
}

#[tokio::test(flavor = "multi_thread")]
async fn sim_exit_makes_the_session_reconnect_until_closed() {
    let (mut sim, session) = start().await;
    sim.kill();
    wait_for(&mut session.state(), Duration::from_secs(2), |s| {
        matches!(s.link, LinkState::Reconnecting { .. })
    })
    .await;
    assert!(matches!(
        session.manual_stop().await,
        Err(SessionError::Reconnecting)
    ));
    let state = session.state();
    session.close().await;
    assert!(matches!(state.borrow().link, LinkState::Closed { .. }));
}

#[tokio::test(flavor = "multi_thread")]
async fn severed_link_reconnects_and_telemetry_continues() {
    let (sim, telemetry) = SimProcess::start();
    let relay = Relay::start(sim.command).await;
    let session = Session::connect(SessionConfig {
        telescope: relay.addr(),
        telemetry: TelemetryBind::Socket(telemetry),
        logs: local_logs(),
        live_view: local_live_view(),
        ..SessionConfig::default()
    })
    .await
    .expect("connect through the relay");
    wait_for(&mut session.state(), Duration::from_secs(2), |s| {
        s.telemetry_count >= 3
    })
    .await;
    relay.sever();
    wait_for(&mut session.state(), Duration::from_secs(5), |s| {
        matches!(s.link, LinkState::Reconnecting { .. })
    })
    .await;
    let state = wait_for(&mut session.state(), Duration::from_secs(5), |s| {
        s.link == LinkState::Connected
    })
    .await;
    assert_eq!(state.reconnects, 1);
    let count = state.telemetry_count;
    wait_for(&mut session.state(), Duration::from_secs(5), |s| {
        s.telemetry_count >= count + 5
    })
    .await;
    session
        .request(request::Command::Ping(Ping {}))
        .await
        .unwrap();
}

#[tokio::test(flavor = "multi_thread")]
async fn restarted_sim_is_detected_as_rebooted() {
    let (mut sim, telemetry) = SimProcess::start();
    let telemetry_port = telemetry.local_addr().unwrap().port();
    let relay = Relay::start(sim.command).await;
    let session = Session::connect(SessionConfig {
        telescope: relay.addr(),
        telemetry: TelemetryBind::Socket(telemetry),
        logs: local_logs(),
        live_view: local_live_view(),
        ..SessionConfig::default()
    })
    .await
    .expect("connect through the relay");
    wait_for(&mut session.state(), Duration::from_secs(2), |s| {
        s.telemetry_count >= 3
    })
    .await;
    // Let the first sim's clock run past the reboot tolerance.
    tokio::time::sleep(Duration::from_secs(3)).await;
    relay.refuse(true);
    sim.kill();
    relay.sever();
    wait_for(&mut session.state(), Duration::from_secs(5), |s| {
        matches!(s.link, LinkState::Reconnecting { .. })
    })
    .await;
    let resets = session.state().borrow().clock_resets;
    let restarted = SimProcess::restart_to(SimOptions {
        telemetry_port: Some(telemetry_port),
        ..SimOptions::default()
    });
    relay.set_upstream(restarted.command);
    relay.refuse(false);
    let state = wait_for(&mut session.state(), Duration::from_secs(10), |s| {
        s.link == LinkState::Connected
    })
    .await;
    assert!(state.last_reconnect.unwrap().rebooted, "{state:#?}");
    assert_eq!(state.clock_resets, resets + 1);
    wait_for(&mut session.state(), Duration::from_secs(5), |s| {
        s.telemetry.is_some()
    })
    .await;
}

#[tokio::test(flavor = "multi_thread")]
async fn every_sample_reaches_the_subscriber_at_50_hz() {
    let (_sim, session) = start().await;
    session
        .request(request::Command::SetTelemetryRate(SetTelemetryRate {
            rate_hz: 50.0,
        }))
        .await
        .unwrap();
    first_telemetry(&session).await;
    let mut samples = session.telemetry_samples();
    let before = session.state().borrow().telemetry_count;
    tokio::time::sleep(Duration::from_secs(5)).await;
    let after = session.state().borrow().telemetry_count;
    let mut received: u64 = 0;
    loop {
        match samples.try_recv() {
            Ok(_) => received += 1,
            Err(tokio::sync::broadcast::error::TryRecvError::Empty) => break,
            Err(error) => panic!("subscriber lost samples: {error:?}"),
        }
    }
    assert!(after - before >= 200, "only {} samples", after - before);
    // A sample may land between the two counts and the drain.
    assert!(
        received.abs_diff(after - before) <= 2,
        "received {received}, counted {}",
        after - before
    );
}

#[tokio::test(flavor = "multi_thread")]
async fn telescope_log_line_arrives() {
    let log = std::net::UdpSocket::bind("127.0.0.1:0").unwrap();
    let log_port = log.local_addr().unwrap().port();
    let (sim, telemetry) = SimProcess::start_with(SimOptions {
        log_port: Some(log_port),
        ..SimOptions::default()
    });
    let session = Session::connect(SessionConfig {
        telescope: sim.command,
        telemetry: TelemetryBind::Socket(telemetry),
        logs: LogBind::Socket(log),
        live_view: local_live_view(),
        ..SessionConfig::default()
    })
    .await
    .expect("connect to telescope-sim");
    let mut lines = session.log_lines();
    session.manual_rate(0.5, 0.0).await.unwrap();
    session.manual_stop().await.unwrap();
    let found = tokio::time::timeout(Duration::from_secs(1), async {
        loop {
            let line = lines.recv().await.expect("log channel closed");
            if line.text.contains("event: mode") {
                return line;
            }
        }
    })
    .await
    .expect("no mode event line within 1 s");
    assert!(!found.truncated);
    session.close().await;
}

async fn config_get(session: &Session) -> Config {
    let response = session
        .request(request::Command::ConfigGet(ConfigGet {}))
        .await
        .expect("ConfigGet");
    let Some(response::Result::ConfigGet(reply)) = response.result else {
        panic!("not a ConfigGetReply: {response:?}");
    };
    reply.config.expect("config in the reply")
}

async fn config_set(
    session: &Session,
    edits: &[(&'static str, Value)],
) -> Result<Response, SessionError> {
    let config = partial_config(&BTreeMap::from_iter(edits.iter().copied()));
    session
        .request(request::Command::ConfigSet(ConfigSet {
            config: Some(config),
        }))
        .await
}

#[tokio::test(flavor = "multi_thread")]
async fn config_set_and_save_survive_a_restart() {
    let (mut sim, telemetry) = SimProcess::start();
    let telemetry_port = telemetry.local_addr().unwrap().port();
    let relay = Relay::start(sim.command).await;
    let session = Session::connect(SessionConfig {
        telescope: relay.addr(),
        telemetry: TelemetryBind::Socket(telemetry),
        logs: local_logs(),
        live_view: local_live_view(),
        ..SessionConfig::default()
    })
    .await
    .expect("connect through the relay");

    let kp = config_get(&session)
        .await
        .az
        .unwrap()
        .pid
        .unwrap()
        .kp
        .unwrap()
        + 0.1;
    let response = config_set(
        &session,
        &[
            ("az.pid.kp", Value::F64(kp)),
            ("network.telemetry_rate_hz", Value::F32(5.0)),
        ],
    )
    .await
    .expect("ConfigSet");
    assert_eq!(
        response.result,
        Some(response::Result::ConfigSet(ConfigSetReply {
            reboot_required: true
        }))
    );
    let check = |c: &Config| {
        assert_eq!(c.az.as_ref().unwrap().pid.as_ref().unwrap().kp, Some(kp));
        assert_eq!(c.network.as_ref().unwrap().telemetry_rate_hz, Some(5.0));
    };
    check(&config_get(&session).await);
    let saved = session
        .request(request::Command::ConfigSave(ConfigSave {}))
        .await
        .expect("ConfigSave");
    assert!(
        matches!(saved.result, Some(response::Result::Accepted(_))),
        "{saved:?}"
    );

    relay.refuse(true);
    sim.kill();
    relay.sever();
    wait_for(&mut session.state(), Duration::from_secs(5), |s| {
        matches!(s.link, LinkState::Reconnecting { .. })
    })
    .await;
    let restarted = SimProcess::restart_to(SimOptions {
        settings: sim.stored_settings(),
        telemetry_port: Some(telemetry_port),
        ..SimOptions::default()
    });
    relay.set_upstream(restarted.command);
    relay.refuse(false);
    wait_for(&mut session.state(), Duration::from_secs(10), |s| {
        s.link == LinkState::Connected
    })
    .await;
    check(&config_get(&session).await);
}

#[tokio::test(flavor = "multi_thread")]
async fn config_reset_restores_the_defaults() {
    let (_sim, session) = start().await;
    let before = config_get(&session).await;
    let kp = before.az.unwrap().pid.unwrap().kp.unwrap() + 0.1;
    config_set(&session, &[("az.pid.kp", Value::F64(kp))])
        .await
        .expect("ConfigSet");
    assert_ne!(config_get(&session).await, before);
    session
        .request(request::Command::ConfigReset(ConfigReset {}))
        .await
        .expect("ConfigReset");
    assert_eq!(config_get(&session).await, before);
}

#[tokio::test(flavor = "multi_thread")]
async fn config_set_out_of_bounds_names_the_field() {
    let (_sim, session) = start().await;
    let result = config_set(&session, &[("az.output.center_us", Value::U32(5000))]).await;
    let Err(SessionError::Rejected { reason, detail }) = result else {
        panic!("expected a rejection: {result:?}");
    };
    assert_eq!(reason, RejectReason::ConfigInvalid);
    assert_eq!(detail, "az.output.center_us");
}

// Focus: the sim's hold band is 3° on every axis; true angles are held to it plus 1°.
const FOCUS_BAND_DEG: f64 = 4.0;

fn focus_of(state: &SessionState) -> Option<&starfinder_proto::AxisState> {
    latest(state).and_then(|t| t.focus.as_ref())
}

/// The latest focus state, handed to the focuser the way the controller will.
fn focus_now(session: &Session, focuser: &Focuser) -> Telemetry {
    let sample = latest(&session.state().borrow()).unwrap().clone();
    assert!(sample.focus.is_some());
    focuser.observe(Some(&sample));
    sample
}

/// Waits for a focus state that satisfies `f`.
async fn wait_focus(
    session: &Session,
    f: impl Fn(&starfinder_proto::AxisState) -> bool,
) -> starfinder_proto::AxisState {
    let state = wait_for(&mut session.state(), Duration::from_secs(20), |s| {
        focus_of(s).is_some_and(&f)
    })
    .await;
    *focus_of(&state).unwrap()
}

/// Waits until the focus move toward `target_deg` has ended at (or within the band of) it.
async fn wait_focus_settled(session: &Session, target_deg: f64) {
    wait_focus(session, |f| {
        f.setpoint_deg.is_none() && (f64::from(f.angle_deg) - target_deg).abs() <= FOCUS_BAND_DEG
    })
    .await;
}

#[tokio::test(flavor = "multi_thread")]
async fn three_fine_nudges_move_focus_six_degrees() {
    let (_sim, session) = start().await;
    let focuser = Focuser::new(session.clone());
    first_telemetry(&session).await;
    let start_deg = f64::from(focus_now(&session, &focuser).focus.unwrap().angle_deg);
    for _ in 0..3 {
        let focus = focus_now(&session, &focuser);
        focuser.nudge(2.0, Some(&focus)).await.unwrap();
    }
    // Quick nudges add up from the target: 6° on, not 2°.
    wait_focus_settled(&session, start_deg + 6.0).await;
    let end = f64::from(focus_now(&session, &focuser).focus.unwrap().angle_deg);
    assert!(
        (end - (start_deg + 6.0)).abs() <= FOCUS_BAND_DEG,
        "{start_deg} → {end}"
    );
    assert!(!focuser.holds_target());
}

#[tokio::test(flavor = "multi_thread")]
async fn coarse_nudges_stop_at_the_high_switch_and_back_off_from_the_measured_angle() {
    let (_sim, session) = start().await;
    let focuser = Focuser::new(session.clone());
    first_telemetry(&session).await;
    for _ in 0..8 {
        let focus = focus_now(&session, &focuser);
        if focus.focus.unwrap().limit_high {
            break;
        }
        let target = focuser.nudge(45.0, Some(&focus)).await.unwrap();
        wait_focus(&session, |f| {
            f.limit_high
                || (f.setpoint_deg.is_none()
                    && (f64::from(f.angle_deg) - target).abs() <= FOCUS_BAND_DEG)
        })
        .await;
    }
    let at_switch = wait_focus(&session, |f| f.limit_high && f.setpoint_deg.is_none()).await;
    let focus = focus_now(&session, &focuser);
    assert!(focus.focus.unwrap().limit_high);
    assert!(!focuser.holds_target(), "the overshot target was kept");
    assert!(matches!(
        focuser.nudge(45.0, Some(&focus)).await,
        Err(FocusError::AtLimit(FocusLimit::High))
    ));
    // Backing off starts from the measured angle, not from a target past the switch.
    let target = focuser.nudge(-2.0, Some(&focus)).await.unwrap();
    let measured = f64::from(at_switch.angle_deg);
    assert!(
        (target - (measured - 2.0)).abs() < 0.5,
        "{target} vs {measured}"
    );
    assert!(measured < 200.0);
}

/// The sim's focus slew cap (`CONTROL_CONFIG.supervisor.caps`, `telescope/host/sim/src/main.cpp`).
const FOCUS_MAX_DPS: f64 = 30.0;
/// Stop's reach: a telemetry period, the request, and a control tick, with room to spare.
const STOP_LATENCY_S: f64 = 0.5;

#[tokio::test(flavor = "multi_thread")]
async fn focus_stop_mid_move_leaves_focus_stopped() {
    let (_sim, session) = start().await;
    let focuser = Focuser::new(session.clone());
    first_telemetry(&session).await;
    let start_deg = f64::from(focus_now(&session, &focuser).focus.unwrap().angle_deg);
    let focus = focus_now(&session, &focuser);
    let target = focuser.nudge(45.0, Some(&focus)).await.unwrap();
    let seen = wait_focus(&session, |f| {
        f.setpoint_deg.is_some() && f64::from(f.angle_deg) > start_deg + 3.0
    })
    .await;
    let seen_deg = f64::from(seen.angle_deg);
    focuser.stop().await.unwrap();
    assert!(!focuser.holds_target());
    // Stop ends the move: the go-to to the measured angle is settled within the hold band
    // (well inside the 3 s allowed).
    let stopped = tokio::time::timeout(
        Duration::from_secs(3),
        wait_focus(&session, |f| f.setpoint_deg.is_none()),
    )
    .await
    .expect("focus still has a setpoint 3 s after Stop");
    // It came to rest near where it was when Stop was sent: the move coasts for the stop's
    // latency at the slew cap, and the go-to settles within the hold band.
    let stopped_deg = f64::from(stopped.angle_deg);
    let reach = seen_deg + FOCUS_MAX_DPS * STOP_LATENCY_S + FOCUS_BAND_DEG;
    assert!(
        stopped_deg <= reach,
        "stopped at {stopped_deg}, but {seen_deg} when Stop was sent"
    );
    assert!(reach < target, "the test move is too short to tell");
    tokio::time::sleep(Duration::from_millis(600)).await;
    let later = focus_now(&session, &focuser).focus.unwrap();
    assert!(later.setpoint_deg.is_none());
    assert!(
        (f64::from(later.angle_deg) - stopped_deg).abs() <= FOCUS_BAND_DEG,
        "focus kept moving: {stopped_deg} → {}",
        later.angle_deg
    );
}
