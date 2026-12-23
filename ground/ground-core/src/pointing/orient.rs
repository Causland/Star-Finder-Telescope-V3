//! Orient: spin the mount a full turn in azimuth for a hard-iron fit, stop, take a quiet IMU
//! reading, and solve how the base stands.

use std::sync::atomic::Ordering;
use std::time::{Duration, SystemTime, UNIX_EPOCH};

use starfinder_proto::{GpsFix, Mode, Telemetry};
use tokio::sync::watch;
use tokio::time::Instant;

use super::model::{self, HardIronFit, Orientation, QuietReading};
use super::{PointingError, declination_deg};
use crate::session::{LinkState, ReceivedTelemetry, Session, SessionError, SessionState};

/// How Orient runs.
#[derive(Clone, Debug, PartialEq)]
pub struct OrientConfig {
    /// Azimuth rate of the spin, in degrees per second.
    pub spin_rate_dps: f64,
    /// How far the spin turns past a full turn, in degrees.
    pub spin_extra_deg: f64,
    /// How long to wait, in Hold with the outputs off, before reading.
    pub settle: Duration,
    /// How many successive agreeing readings make the quiet reading.
    pub quiet_samples: usize,
    /// Largest spread of the accelerometer readings, per component, in g.
    pub accel_agree_g: f64,
    /// Largest spread of the magnetometer readings, per component, in µT.
    pub mag_agree_ut: f64,
    /// The whole procedure's time limit.
    pub timeout: Duration,
}

impl Default for OrientConfig {
    fn default() -> Self {
        Self {
            spin_rate_dps: 10.0,
            spin_extra_deg: 30.0,
            settle: Duration::from_secs(2),
            quiet_samples: 20,
            accel_agree_g: 0.01,
            mag_agree_ut: 1.5,
            timeout: Duration::from_secs(180),
        }
    }
}

/// Where Orient is.
#[derive(Clone, Debug, PartialEq)]
pub enum OrientPhase {
    Spinning { turned_deg: f64 },
    Settling,
    Reading,
}

/// The outcome of Orient.
#[derive(Clone, Debug, PartialEq)]
pub struct Oriented {
    pub orientation: Orientation,
    pub fit: HardIronFit,
    /// Largest per-component spread of the quiet accelerometer readings, in g.
    pub accel_spread_g: f64,
    /// Largest per-component spread of the quiet magnetometer readings, in µT.
    pub mag_spread_ut: f64,
    pub observer: ephemeris::Observer,
    pub declination_deg: f64,
    /// The azimuth and elevation axis epochs the angles belong to.
    pub epochs: (u32, u32),
    /// When the quiet reading was completed (laptop time).
    pub at: SystemTime,
}

/// After a manual command is accepted, how long telemetry still showing the mode from before
/// it is taken as sent before the command took effect.
const MODE_GRACE: Duration = Duration::from_millis(500);

/// Spins the mount `360° + spin_extra_deg` in azimuth at `spin_rate_dps`, recording the
/// magnetometer on every new telemetry sample; stops; waits for Hold with the az, el and focus
/// outputs off, then `settle`; collects `quiet_samples` successive readings that agree within
/// the limits (a disagreeing reading restarts the collection, outputs coming on restart the
/// wait); and solves the base's orientation from the spin's hard-iron fit and their average.
///
/// Refused without a GPS fix, or unless the telescope is in Hold, or in Manual with every
/// output off, with no track running on the session. Fault aborts with `Fault`; another mode,
/// or a manual move that is not ours, aborts with `Stopped`. The time limit ends the procedure
/// with `Unsettled` once the spin is done, `Timeout` before. Every exit after the spin was
/// commanded sends a manual stop; if this future is dropped, a task sends it.
pub async fn orient(
    session: &Session,
    config: OrientConfig,
    progress: impl Fn(OrientPhase) + Send,
) -> Result<Oriented, PointingError> {
    let deadline = Instant::now() + config.timeout;
    let (gps, epochs) = check_ready(session)?;
    let observer = ephemeris::Observer {
        lat_deg: gps.lat_deg,
        lon_deg: gps.lon_deg,
        alt_m: f64::from(gps.alt_m),
    };
    let utc = UNIX_EPOCH + Duration::from_millis(u64::try_from(gps.utc_unix_ms).unwrap_or(0));
    let declination_deg = declination_deg(observer.lat_deg, observer.lon_deg, observer.alt_m, utc);

    let guard = StopGuard::arm(session);
    let result = run(session, &config, &progress, deadline, epochs).await;
    let measured = match result {
        Ok(measured) => {
            guard.disarm();
            measured
        }
        Err(error) => {
            guard.stop_now().await;
            return Err(error);
        }
    };
    let fit = model::fit_hard_iron(&measured.spin_mag_ut)
        .map_err(|error| PointingError::Fit(error.to_string()))?;
    let orientation = model::solve_orientation(
        &fit,
        measured.spin_el_axis_deg,
        &measured.quiet,
        declination_deg,
    )
    .map_err(|error| PointingError::Fit(error.to_string()))?;
    Ok(Oriented {
        orientation,
        fit,
        accel_spread_g: measured.accel_spread_g,
        mag_spread_ut: measured.mag_spread_ut,
        observer,
        declination_deg,
        epochs,
        at: measured.at,
    })
}

/// What the spin and the quiet reading measured.
struct Measured {
    spin_mag_ut: Vec<[f64; 3]>,
    spin_el_axis_deg: f64,
    quiet: QuietReading,
    accel_spread_g: f64,
    mag_spread_ut: f64,
    at: SystemTime,
}

/// Sends a manual stop unless disarmed: awaited by `stop_now`, or from a spawned task when
/// dropped (the orient future dropped mid-procedure). While the link is down the stop is
/// left to the session to send first once it is back (`stop_or_queue`): the spin may have
/// the mount turning.
struct StopGuard {
    session: Option<Session>,
}

impl StopGuard {
    fn arm(session: &Session) -> Self {
        Self {
            session: Some(session.clone()),
        }
    }

    fn disarm(mut self) {
        self.session = None;
    }

    /// Sends the stop and waits for its answer, or for the session to take it for after the
    /// redial; a refusal or a closed link is ignored, as there is nothing more to do about
    /// either. Still armed while waiting, so dropping this future sends another stop.
    async fn stop_now(mut self) {
        if let Some(session) = &self.session {
            stop(session).await;
        }
        self.session = None;
    }
}

impl Drop for StopGuard {
    fn drop(&mut self) {
        if let Some(session) = self.session.take()
            && let Ok(runtime) = tokio::runtime::Handle::try_current()
        {
            runtime.spawn(async move { stop(&session).await });
        }
    }
}

/// A manual stop, sent now or queued for after the redial.
async fn stop(session: &Session) {
    let _ = session
        .stop_or_queue(
            || session.manual_stop(),
            |error| matches!(error, SessionError::Reconnecting),
        )
        .await;
}

/// The GPS fix and the axis epochs, if the telescope may be oriented now.
fn check_ready(session: &Session) -> Result<(GpsFix, (u32, u32)), PointingError> {
    if session.tracking().load(Ordering::Acquire) {
        return Err(PointingError::NotIdle("a track is running".into()));
    }
    let state = session.state();
    let state = state.borrow();
    if let LinkState::Closed { reason } = &state.link {
        return Err(SessionError::Closed {
            reason: reason.clone(),
        }
        .into());
    }
    let Some(telemetry) = &state.telemetry else {
        return Err(PointingError::NotIdle(
            "no telemetry from the telescope yet".into(),
        ));
    };
    let telemetry = &telemetry.message;
    let gps = telemetry.gps.ok_or(PointingError::NoGpsFix)?;
    match telemetry.mode() {
        Mode::Hold => {}
        Mode::Manual if outputs_off(telemetry) => {}
        Mode::Manual => return Err(PointingError::NotIdle("the mount is moving".into())),
        Mode::Trajectory => return Err(PointingError::NotIdle("a trajectory is running".into())),
        mode => return Err(PointingError::NotIdle(format!("mode {mode:?}"))),
    }
    Ok((gps, epochs(telemetry)))
}

fn epochs(telemetry: &Telemetry) -> (u32, u32) {
    (
        telemetry.az.map_or(0, |a| a.epoch),
        telemetry.el.map_or(0, |a| a.epoch),
    )
}

/// No servo pulses on az, el or focus.
fn outputs_off(telemetry: &Telemetry) -> bool {
    [telemetry.az, telemetry.el, telemetry.focus]
        .iter()
        .all(|axis| axis.is_none_or(|a| a.output_pulse_us.is_none()))
}

fn fault(telemetry: &Telemetry) -> PointingError {
    PointingError::Fault(match telemetry.fault {
        Some(fault) => format!("{:?} on axis {:?}", fault.kind(), fault.axis()),
        None => "no reason given".into(),
    })
}

/// An angle step in (-180, 180].
fn wrap_180(deg: f64) -> f64 {
    180.0 - (180.0 - deg).rem_euclid(360.0)
}

fn vec3(v: Option<starfinder_proto::Vec3>) -> Option<[f64; 3]> {
    v.map(|v| [f64::from(v.x), f64::from(v.y), f64::from(v.z)])
}

/// The newest telemetry sample once it is newer than the one counted in `seen`; `None` at
/// the deadline. Samples arriving together are skipped but the last.
async fn next_sample(
    state: &mut watch::Receiver<SessionState>,
    seen: &mut u64,
    deadline: Instant,
) -> Result<Option<ReceivedTelemetry>, PointingError> {
    loop {
        {
            let s = state.borrow_and_update();
            if let LinkState::Closed { reason } = &s.link {
                return Err(SessionError::Closed {
                    reason: reason.clone(),
                }
                .into());
            }
            if s.telemetry_count > *seen
                && let Some(telemetry) = &s.telemetry
            {
                *seen = s.telemetry_count;
                return Ok(Some(telemetry.clone()));
            }
        }
        match tokio::time::timeout_at(deadline, state.changed()).await {
            Err(_) => return Ok(None),
            Ok(Err(_)) => {
                return Err(SessionError::Closed {
                    reason: "the session ended".into(),
                }
                .into());
            }
            Ok(Ok(())) => {}
        }
    }
}

/// Fails if either axis lost its turn count since the start: the angles no longer compare.
fn check_epochs(telemetry: &Telemetry, start: (u32, u32)) -> Result<(), PointingError> {
    if epochs(telemetry) != start {
        return Err(PointingError::Fault(
            "an axis lost its turn count (epoch changed)".into(),
        ));
    }
    Ok(())
}

/// The spin, the stop and the quiet reading.
async fn run(
    session: &Session,
    config: &OrientConfig,
    progress: &(impl Fn(OrientPhase) + Send),
    deadline: Instant,
    epochs: (u32, u32),
) -> Result<Measured, PointingError> {
    let mut state = session.state();
    let mut seen = state.borrow_and_update().telemetry_count;

    // Spin.
    session
        .manual_rate(config.spin_rate_dps as f32, 0.0)
        .await?;
    let accepted = Instant::now();
    let target_deg = 360.0 + config.spin_extra_deg;
    let mut seen_manual = false;
    let mut last_az: Option<f64> = None;
    let mut turned_deg = 0.0_f64;
    let mut spin_mag_ut = Vec::new();
    let mut spin_el_sum = 0.0;
    while turned_deg.abs() < target_deg {
        let sample = next_sample(&mut state, &mut seen, deadline)
            .await?
            .ok_or(PointingError::Timeout)?;
        let t = &sample.message;
        check_epochs(t, epochs)?;
        match t.mode() {
            Mode::Fault => return Err(fault(t)),
            Mode::Manual => seen_manual = true,
            // Telemetry sent before the rate took effect.
            Mode::Hold if !seen_manual && accepted.elapsed() < MODE_GRACE => {}
            _ => return Err(PointingError::Stopped),
        }
        let Some(az) = t.az else { continue };
        let az_deg = f64::from(az.angle_deg);
        if let Some(previous) = last_az {
            turned_deg += wrap_180(az_deg - previous);
        }
        last_az = Some(az_deg);
        if seen_manual && let Some(mag) = vec3(t.imu.and_then(|imu| imu.mag_ut)) {
            spin_mag_ut.push(mag);
            spin_el_sum += f64::from(t.el.map_or(0.0, |a| a.angle_deg));
        }
        progress(OrientPhase::Spinning {
            turned_deg: turned_deg.abs(),
        });
    }
    let spin_el_axis_deg = spin_el_sum / spin_mag_ut.len().max(1) as f64;

    // Stop, then wait for quiet.
    session.manual_stop().await?;
    let stopped = Instant::now();
    let quiet_samples = config.quiet_samples.max(1);
    'quiet: loop {
        // Hold with every output off.
        loop {
            let sample = next_sample(&mut state, &mut seen, deadline)
                .await?
                .ok_or(PointingError::Unsettled)?;
            let t = &sample.message;
            check_epochs(t, epochs)?;
            match t.mode() {
                Mode::Fault => return Err(fault(t)),
                Mode::Hold if outputs_off(t) => break,
                Mode::Hold => {}
                // Telemetry sent before the stop took effect.
                Mode::Manual if stopped.elapsed() < MODE_GRACE => {}
                _ => return Err(PointingError::Stopped),
            }
        }

        // Settle: `settle` of telemetry that stays in Hold with every output off. A sample that
        // is not quiet starts the wait for quiet over, and with it the settling time. Readings
        // from the settling time are not used.
        progress(OrientPhase::Settling);
        let settled_at = Instant::now() + config.settle;
        loop {
            let Some(sample) = next_sample(&mut state, &mut seen, settled_at.min(deadline)).await?
            else {
                if settled_at < deadline {
                    break;
                }
                return Err(PointingError::Unsettled);
            };
            let t = &sample.message;
            check_epochs(t, epochs)?;
            match t.mode() {
                Mode::Fault => return Err(fault(t)),
                Mode::Hold if outputs_off(t) => {}
                Mode::Hold => continue 'quiet,
                _ => return Err(PointingError::Stopped),
            }
        }

        progress(OrientPhase::Reading);
        let mut window: Vec<(ReceivedTelemetry, [f64; 3], [f64; 3])> = Vec::new();
        loop {
            let sample = next_sample(&mut state, &mut seen, deadline)
                .await?
                .ok_or(PointingError::Unsettled)?;
            let t = &sample.message;
            check_epochs(t, epochs)?;
            match t.mode() {
                Mode::Fault => return Err(fault(t)),
                Mode::Hold => {}
                _ => return Err(PointingError::Stopped),
            }
            if !outputs_off(t) {
                continue 'quiet;
            }
            let imu = t.imu.unwrap_or_default();
            let (Some(accel), Some(mag)) = (vec3(imu.accel_g), vec3(imu.mag_ut)) else {
                window.clear();
                continue;
            };
            window.push((sample, accel, mag));
            let accel_spread = spread(window.iter().map(|w| w.1));
            let mag_spread = spread(window.iter().map(|w| w.2));
            if accel_spread > config.accel_agree_g || mag_spread > config.mag_agree_ut {
                window.drain(..window.len() - 1);
                continue;
            }
            if window.len() >= quiet_samples {
                return Ok(Measured {
                    spin_mag_ut,
                    spin_el_axis_deg,
                    quiet: average(&window),
                    accel_spread_g: accel_spread,
                    mag_spread_ut: mag_spread,
                    at: window[window.len() - 1].0.received,
                });
            }
        }
    }
}

/// The largest range (max − min) of any component.
fn spread(vectors: impl Iterator<Item = [f64; 3]>) -> f64 {
    let mut lo = [f64::INFINITY; 3];
    let mut hi = [f64::NEG_INFINITY; 3];
    for v in vectors {
        for k in 0..3 {
            lo[k] = lo[k].min(v[k]);
            hi[k] = hi[k].max(v[k]);
        }
    }
    (0..3).map(|k| hi[k] - lo[k]).fold(0.0, f64::max)
}

/// The window's mean vectors and axis angles.
fn average(window: &[(ReceivedTelemetry, [f64; 3], [f64; 3])]) -> QuietReading {
    let n = window.len() as f64;
    let mut quiet = QuietReading {
        accel_g: [0.0; 3],
        mag_ut: [0.0; 3],
        az_axis_deg: 0.0,
        el_axis_deg: 0.0,
    };
    for (sample, accel, mag) in window {
        for k in 0..3 {
            quiet.accel_g[k] += accel[k] / n;
            quiet.mag_ut[k] += mag[k] / n;
        }
        let t = &sample.message;
        quiet.az_axis_deg += f64::from(t.az.map_or(0.0, |a| a.angle_deg)) / n;
        quiet.el_axis_deg += f64::from(t.el.map_or(0.0, |a| a.angle_deg)) / n;
    }
    quiet
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::pointing::declination_deg;
    use crate::pointing::model::axis_to_sky;
    use crate::test_support::geometry::{Base, MagneticField, tube_sky};
    use crate::test_support::{FakeMount, MountState, connected, wait_state};
    use crate::tracker::path::AxisTarget;
    use ephemeris::Horizontal;
    use starfinder_proto::{AzElRate, GpsFix, ManualMove, Mode, manual_move, request};
    use std::sync::{Arc, Mutex};
    use std::time::UNIX_EPOCH;

    /// The sim's default hard-iron bias (`scenario.cpp`).
    const BIAS_UT: [f64; 3] = [2.0, -1.5, 1.0];

    fn gps() -> GpsFix {
        GpsFix {
            lat_deg: 47.6,
            lon_deg: -122.3,
            alt_m: 50.0,
            utc_unix_ms: 1_797_811_200_000, // 2026-12-21
            age_us: 0,
        }
    }

    fn gps_declination() -> f64 {
        let g = gps();
        let utc = UNIX_EPOCH + Duration::from_millis(g.utc_unix_ms as u64);
        declination_deg(g.lat_deg, g.lon_deg, f64::from(g.alt_m), utc)
    }

    /// A tilted base, its field's declination as the WMM gives at the GPS fix.
    fn base() -> Base {
        Base {
            heading_deg: 20.0,
            pitch_deg: 1.5,
            roll_deg: -1.0,
            field: MagneticField {
                declination_deg: gps_declination(),
                ..MagneticField::default()
            },
        }
    }

    fn mount_state() -> MountState {
        let mut state = MountState::new(base(), BIAS_UT, Some(gps()));
        state.el_offset_deg = 3.0;
        state
    }

    async fn mount(state: MountState) -> (Session, FakeMount) {
        let (session, fake) = connected().await;
        let mount = FakeMount::start(fake, &session, state);
        wait_state(&session, Duration::from_secs(1), |s| s.telemetry_count > 0).await;
        (session, mount)
    }

    fn fast() -> OrientConfig {
        OrientConfig {
            settle: Duration::from_millis(50),
            timeout: Duration::from_secs(10),
            ..OrientConfig::default()
        }
    }

    type Phases = Arc<Mutex<Vec<OrientPhase>>>;

    fn recorder() -> (Phases, impl Fn(OrientPhase) + Send + 'static) {
        let phases = Phases::default();
        let sink = phases.clone();
        (phases, move |phase| sink.lock().unwrap().push(phase))
    }

    fn is_rate(command: &request::Command) -> bool {
        matches!(
            command,
            request::Command::ManualMove(ManualMove {
                r#move: Some(manual_move::Move::Rate(_))
            })
        )
    }

    fn is_stop(command: &request::Command) -> bool {
        matches!(
            command,
            request::Command::ManualMove(ManualMove {
                r#move: Some(manual_move::Move::Stop(_))
            })
        )
    }

    /// A stop was sent after the (first) rate.
    fn stopped_after_rate(commands: &[request::Command]) -> bool {
        commands
            .iter()
            .position(is_rate)
            .is_some_and(|i| commands[i..].iter().any(is_stop))
    }

    /// Angle between two sky directions, in degrees.
    fn separation_deg(a: Horizontal, b: Horizontal) -> f64 {
        let v = |h: Horizontal| {
            let (az, el) = (h.az_deg.to_radians(), h.el_deg.to_radians());
            [el.cos() * az.sin(), el.cos() * az.cos(), el.sin()]
        };
        let (a, b) = (v(a), v(b));
        let dot = a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
        dot.clamp(-1.0, 1.0).acos().to_degrees()
    }

    #[tokio::test]
    async fn orient_without_gps_fix_is_refused() {
        let (session, mount) = mount(MountState::new(base(), BIAS_UT, None)).await;
        let result = orient(&session, fast(), |_| {}).await;
        assert!(matches!(result, Err(PointingError::NoGpsFix)), "{result:?}");
        tokio::time::sleep(Duration::from_millis(100)).await;
        assert_eq!(mount.commands(), vec![]);
    }

    #[tokio::test]
    async fn orient_refuses_while_not_idle() {
        let mut state = mount_state();
        state.mode = Mode::Trajectory;
        let (session, mount) = mount(state).await;
        let result = orient(&session, fast(), |_| {}).await;
        assert!(
            matches!(result, Err(PointingError::NotIdle(_))),
            "{result:?}"
        );

        // Manual with the azimuth moving is not idle either.
        {
            let mut state = mount.state.lock().unwrap();
            state.mode = Mode::Manual;
            state.rate_az_dps = 1.0;
        }
        let count = session.state().borrow().telemetry_count;
        wait_state(&session, Duration::from_secs(1), |s| {
            s.telemetry_count > count + 1
        })
        .await;
        let result = orient(&session, fast(), |_| {}).await;
        assert!(
            matches!(result, Err(PointingError::NotIdle(_))),
            "{result:?}"
        );
        assert_eq!(mount.commands(), vec![]);
    }

    #[tokio::test]
    async fn orient_spins_more_than_a_turn_then_reads_quietly() {
        // Noise-free IMU data with the sim's full hard-iron bias: what is left is the
        // unobservable along-axis bias (≈0.12° heading with this tilt, model.rs), well inside
        // 0.5°. With the sim's noise the per-run error reaches ≈0.72° (Task 4, 100 seeds), so
        // a noisy fake would make this bound flaky.
        let (session, mount) = mount(mount_state()).await;
        let (phases, progress) = recorder();
        let oriented = orient(&session, fast(), progress).await.unwrap();

        let commands = mount.commands();
        assert_eq!(
            commands,
            vec![
                request::Command::ManualMove(ManualMove {
                    r#move: Some(manual_move::Move::Rate(AzElRate {
                        az_deg_s: 10.0,
                        el_deg_s: 0.0
                    }))
                }),
                request::Command::ManualMove(ManualMove {
                    r#move: Some(manual_move::Move::Stop(manual_move::Stop {}))
                }),
            ]
        );

        let phases = phases.lock().unwrap().clone();
        let last_spin = phases
            .iter()
            .rposition(|p| matches!(p, OrientPhase::Spinning { .. }))
            .unwrap();
        let OrientPhase::Spinning { turned_deg } = phases[last_spin] else {
            unreachable!()
        };
        assert!(turned_deg >= 390.0, "turned {turned_deg}");
        assert_eq!(
            phases[last_spin + 1..],
            [OrientPhase::Settling, OrientPhase::Reading]
        );

        let base = base();
        let mut worst = 0.0_f64;
        for az in (0..360).step_by(20) {
            for el in (0..=80).step_by(10) {
                let axis = AxisTarget {
                    az_deg: az as f64,
                    el_deg: el as f64,
                };
                let truth = tube_sky(&base, axis.az_deg, axis.el_deg + 3.0);
                worst = worst.max(separation_deg(
                    axis_to_sky(&oriented.orientation, axis),
                    truth,
                ));
            }
        }
        assert!(worst < 0.5, "worst pointing error {worst:.3}°");

        let g = gps();
        assert_eq!(
            oriented.observer,
            ephemeris::Observer {
                lat_deg: g.lat_deg,
                lon_deg: g.lon_deg,
                alt_m: f64::from(g.alt_m),
            }
        );
        assert_eq!(oriented.declination_deg, gps_declination());
        assert_eq!(oriented.epochs, (1, 1));
        assert!(oriented.accel_spread_g < 1e-5 && oriented.mag_spread_ut < 1e-3);
        let age = SystemTime::now().duration_since(oriented.at).unwrap();
        assert!(age < Duration::from_secs(1), "{age:?}");
    }

    #[tokio::test]
    async fn dropped_orient_stops_the_mount() {
        let (session, mount) = mount(mount_state()).await;
        let task = {
            let session = session.clone();
            tokio::spawn(async move { orient(&session, fast(), |_| {}).await })
        };
        let deadline = tokio::time::Instant::now() + Duration::from_secs(2);
        while mount.state.lock().unwrap().az_deg < 90.0 {
            assert!(
                tokio::time::Instant::now() < deadline,
                "the spin never started"
            );
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
        assert!(!stopped_after_rate(&mount.commands()));
        task.abort();
        assert!(task.await.unwrap_err().is_cancelled());
        mount
            .wait_commands(Duration::from_secs(1), stopped_after_rate)
            .await;
        wait_state(&session, Duration::from_secs(1), |s| {
            s.telemetry
                .as_ref()
                .is_some_and(|t| t.message.mode() == Mode::Hold)
        })
        .await;
    }

    #[tokio::test]
    async fn fault_mid_spin_aborts_and_stops() {
        let mut state = mount_state();
        state.fault_after_turn_deg = Some(100.0);
        let (session, mount) = mount(state).await;
        let result = orient(&session, fast(), |_| {}).await;
        assert!(matches!(result, Err(PointingError::Fault(_))), "{result:?}");
        assert!(stopped_after_rate(&mount.commands()));
    }

    #[tokio::test]
    async fn disagreeing_readings_time_out_unsettled() {
        let mut state = mount_state();
        // ±2 µT alternating: successive readings differ by 4 µT, over the 1.5 µT limit.
        state.hold_mag_jitter_ut = 2.0;
        let (session, mount) = mount(state).await;
        let (phases, progress) = recorder();
        let config = OrientConfig {
            timeout: Duration::from_secs(3),
            ..fast()
        };
        let result = orient(&session, config, progress).await;
        assert!(
            matches!(result, Err(PointingError::Unsettled)),
            "{result:?}"
        );
        assert!(phases.lock().unwrap().contains(&OrientPhase::Reading));
        let commands = mount.commands();
        assert!(
            commands.last().is_some_and(is_stop),
            "no stop on the way out: {commands:?}"
        );
    }

    #[tokio::test]
    async fn an_output_pulse_while_settling_restarts_the_settling_time() {
        let mut state = mount_state();
        // One tick (5 ms) of azimuth output about 50 ms into a 200 ms settle.
        state.hold_pulse_after_ticks = Some(10);
        let (session, mount) = mount(state).await;
        let reading_at = Arc::new(Mutex::new(None));
        let progress = {
            let reading_at = reading_at.clone();
            move |phase| {
                if phase == OrientPhase::Reading {
                    reading_at
                        .lock()
                        .unwrap()
                        .get_or_insert_with(std::time::Instant::now);
                }
            }
        };
        let settle = Duration::from_millis(200);
        let config = OrientConfig { settle, ..fast() };
        let oriented = orient(&session, config, progress).await;
        assert!(oriented.is_ok(), "{oriented:?}");
        let pulse_at = mount
            .state
            .lock()
            .unwrap()
            .hold_pulse_at
            .expect("no pulse sent");
        let reading_at = reading_at.lock().unwrap().expect("no reading");
        let quiet = reading_at.duration_since(pulse_at);
        assert!(
            reading_at > pulse_at && quiet >= settle,
            "first reading {quiet:?} after the pulse; settle is {settle:?}"
        );
    }

    #[tokio::test]
    async fn readings_wait_for_outputs_off() {
        let mut state = mount_state();
        state.hold_az_output_us = Some(1500);
        let (session, mount) = mount(state).await;
        let (phases, progress) = recorder();
        let task = {
            let session = session.clone();
            tokio::spawn(async move { orient(&session, fast(), progress).await })
        };
        mount
            .wait_commands(Duration::from_secs(5), stopped_after_rate)
            .await;
        // Hold with the azimuth output on: well past the settle time, still no reading.
        wait_state(&session, Duration::from_secs(1), |s| {
            s.telemetry
                .as_ref()
                .is_some_and(|t| t.message.mode() == Mode::Hold)
        })
        .await;
        tokio::time::sleep(Duration::from_millis(300)).await;
        {
            let phases = phases.lock().unwrap();
            assert!(!phases.contains(&OrientPhase::Settling), "{phases:?}");
            assert!(!phases.contains(&OrientPhase::Reading), "{phases:?}");
        }
        mount.state.lock().unwrap().hold_az_output_us = None;
        let oriented = task.await.unwrap();
        assert!(oriented.is_ok(), "{oriented:?}");
        assert!(phases.lock().unwrap().contains(&OrientPhase::Reading));
    }
}
