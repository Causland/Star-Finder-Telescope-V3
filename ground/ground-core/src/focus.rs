//! The one way focus is moved: nudges from a ground-side target, stop, and a status read
//! from telemetry. [`crate::autofocus`] moves it too.

use crate::session::{Session, SessionError, refusal_text};
use starfinder_proto::{AxisState, Telemetry, focus};
use std::sync::{Arc, Mutex};

/// A focus limit switch.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FocusLimit {
    Low,
    High,
}

#[derive(Debug, thiserror::Error)]
pub enum FocusError {
    #[error("focus is at its {0:?} limit switch")]
    AtLimit(FocusLimit),
    #[error("the telescope refused the focus move: {detail}")]
    Refused { detail: String },
    #[error("no focus telemetry yet")]
    NoTelemetry,
    #[error("{0}")]
    Session(SessionError),
}

/// What the focus axis is doing, for display.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct FocusStatus {
    pub angle_deg: Option<f64>,
    /// Where the move in progress is heading.
    pub target_deg: Option<f64>,
    pub moving: bool,
    pub limit: Option<FocusLimit>,
    pub feedback_ok: bool,
}

#[derive(Default)]
struct State {
    /// The last go-to angle sent while its move is still active.
    target: Option<f64>,
    /// The focus epoch last seen; a change means the angle jumped.
    epoch: Option<u32>,
    /// The `telescope_time_us` of the reply that accepted the target's go-to. Telemetry
    /// stamped earlier was sampled before the telescope took the command.
    accepted_at_us: Option<u64>,
    /// Bumped when the target is cancelled on purpose (stop, forget, refusal, an epoch
    /// change), so a go-to still in flight does not bring it back. Telemetry showing the
    /// move ended only drops the target; it does not cancel a go-to in flight.
    generation: u64,
    /// Go-tos sent whose reply has not come: telemetry cannot show their effect yet.
    in_flight: u32,
}

impl State {
    fn drop_target(&mut self) {
        self.target = None;
        self.accepted_at_us = None;
    }

    fn cancel(&mut self) {
        self.drop_target();
        self.generation += 1;
    }

    /// Whether the sample predates the last accepted go-to, so it says nothing about it.
    fn is_stale(&self, telemetry: &Telemetry) -> bool {
        self.accepted_at_us
            .is_some_and(|accepted| telemetry.telescope_time_us < accepted)
    }
}

/// Counts a go-to as in flight until dropped, also when its future is dropped mid-await.
struct InFlight<'a>(&'a Mutex<State>);

impl<'a> InFlight<'a> {
    fn start(state: &'a Mutex<State>) -> (InFlight<'a>, u64) {
        let mut guard = state.lock().unwrap();
        guard.in_flight += 1;
        (InFlight(state), guard.generation)
    }
}

impl Drop for InFlight<'_> {
    fn drop(&mut self) {
        self.0.lock().unwrap().in_flight -= 1;
    }
}

/// Moves the focus axis. Clones share one target.
#[derive(Clone)]
pub struct Focuser {
    session: Session,
    state: Arc<Mutex<State>>,
}

pub(crate) fn active_limit(focus: &AxisState) -> Option<FocusLimit> {
    if focus.limit_low {
        Some(FocusLimit::Low)
    } else if focus.limit_high {
        Some(FocusLimit::High)
    } else {
        None
    }
}

impl Focuser {
    pub fn new(session: Session) -> Focuser {
        Focuser {
            session,
            state: Arc::default(),
        }
    }

    fn state(&self) -> std::sync::MutexGuard<'_, State> {
        self.state.lock().unwrap()
    }

    /// Call on every telemetry sample: drops the target when the move has ended, a limit
    /// switch is active or the focus epoch changed. A sample older than the last accepted
    /// go-to cannot show that move ended, so it drops nothing but an epoch change.
    pub fn observe(&self, telemetry: Option<&Telemetry>) {
        let Some(telemetry) = telemetry else { return };
        let Some(focus) = telemetry.focus.as_ref() else {
            return;
        };
        let mut state = self.state();
        let epoch_changed = state.epoch.is_some_and(|epoch| epoch != focus.epoch);
        state.epoch = Some(focus.epoch);
        if epoch_changed {
            state.cancel();
        } else if state.in_flight == 0
            && !state.is_stale(telemetry)
            && (focus.setpoint_deg.is_none() || active_limit(focus).is_some())
        {
            state.drop_target();
        }
    }

    /// Drops the target, the epoch and the reply time, after a reboot or on a new session
    /// (the telescope's clock restarts).
    pub fn forget(&self) {
        let mut state = self.state();
        state.cancel();
        state.epoch = None;
    }

    /// Moves focus `step_deg` on (negative = in): from the target while a move is active,
    /// else from the measured angle. Returns the new target. Callers must not overlap
    /// nudges (two would read the same base); coalesce them instead.
    pub async fn nudge(
        &self,
        step_deg: f64,
        telemetry: Option<&Telemetry>,
    ) -> Result<f64, FocusError> {
        let telemetry = telemetry.ok_or(FocusError::NoTelemetry)?;
        let focus = telemetry.focus.as_ref().ok_or(FocusError::NoTelemetry)?;
        let (held, stale) = {
            let state = self.state();
            (state.target, state.is_stale(telemetry))
        };
        // A stale sample's limit flags and setpoint predate the last go-to; the held
        // target is then the truth.
        let limit = if stale { None } else { active_limit(focus) };
        match limit {
            Some(FocusLimit::High) if step_deg > 0.0 => {
                return Err(FocusError::AtLimit(FocusLimit::High));
            }
            Some(FocusLimit::Low) if step_deg < 0.0 => {
                return Err(FocusError::AtLimit(FocusLimit::Low));
            }
            _ => {}
        }
        let base = match held {
            Some(target) if stale || (focus.setpoint_deg.is_some() && limit.is_none()) => target,
            _ => f64::from(focus.angle_deg),
        };
        let target = base + step_deg;
        self.move_to(target).await?;
        Ok(target)
    }

    /// Goes to `angle_deg` and holds it as the target. A failure other than a refusal
    /// keeps the old target: the go-to may have landed.
    pub async fn move_to(&self, angle_deg: f64) -> Result<(), FocusError> {
        let (in_flight, generation) = InFlight::start(&self.state);
        let result = self
            .session
            .focus(focus::Move::GoToDeg(angle_deg as f32))
            .await;
        drop(in_flight);
        match result {
            Ok(accepted_at_us) => {
                let mut state = self.state();
                // A stop or refusal while the go-to was in flight cancelled it.
                if state.generation == generation {
                    state.target = Some(angle_deg);
                    state.accepted_at_us = Some(accepted_at_us);
                }
                Ok(())
            }
            Err(error) => {
                if matches!(error, SessionError::Rejected { .. }) {
                    self.state().cancel();
                }
                Err(error.into())
            }
        }
    }

    /// Stops focus where it is (a jog of 0°) and drops the target.
    pub async fn stop(&self) -> Result<(), FocusError> {
        self.state().cancel();
        self.session
            .focus(focus::Move::JogDeg(0.0))
            .await
            .map(|_| ())
            .map_err(FocusError::from)
    }

    pub fn status(&self, telemetry: Option<&Telemetry>) -> FocusStatus {
        let Some(telemetry) = telemetry else {
            return FocusStatus::default();
        };
        let Some(focus) = telemetry.focus.as_ref() else {
            return FocusStatus::default();
        };
        let state = self.state();
        // A sample from before the go-to cannot show it yet: the held target is moving.
        let pending = state.is_stale(telemetry) && state.target.is_some();
        let moving = focus.setpoint_deg.is_some() || pending;
        FocusStatus {
            angle_deg: Some(f64::from(focus.angle_deg)),
            target_deg: if moving {
                state.target.or(focus.setpoint_deg.map(f64::from))
            } else {
                None
            },
            moving,
            limit: active_limit(focus),
            feedback_ok: focus.feedback_ok,
        }
    }

    pub fn holds_target(&self) -> bool {
        self.state().target.is_some()
    }
}

impl From<SessionError> for FocusError {
    fn from(error: SessionError) -> Self {
        match error {
            SessionError::Rejected { reason, detail } => FocusError::Refused {
                detail: refusal_text(reason, &detail),
            },
            other => FocusError::Session(other),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::test_support::{Fake, connected};
    use starfinder_proto::{RejectReason, request};
    use std::time::Duration;

    fn axis(angle_deg: f32) -> AxisState {
        AxisState {
            angle_deg,
            feedback_ok: true,
            ..Default::default()
        }
    }

    /// A sample stamped after every reply the fake sends.
    fn fresh(focus: AxisState) -> Telemetry {
        at(u64::MAX, focus)
    }

    fn at(telescope_time_us: u64, focus: AxisState) -> Telemetry {
        Telemetry {
            telescope_time_us,
            focus: Some(focus),
            ..Default::default()
        }
    }

    fn moving(angle_deg: f32, setpoint_deg: f32) -> AxisState {
        AxisState {
            setpoint_deg: Some(setpoint_deg),
            ..axis(angle_deg)
        }
    }

    async fn setup() -> (Focuser, Fake) {
        let (session, fake) = connected().await;
        (Focuser::new(session), fake)
    }

    /// Runs `call` while the fake answers the one command it sends, and returns both.
    async fn exchange<T>(
        fake: &mut Fake,
        call: impl std::future::Future<Output = T>,
    ) -> (T, request::Command) {
        let answer = async {
            let command = fake.next_command().await;
            fake.accept().await;
            command
        };
        let (result, command) = tokio::join!(call, answer);
        (result, command)
    }

    fn go_to(deg: f32) -> request::Command {
        request::Command::Focus(starfinder_proto::Focus {
            r#move: Some(focus::Move::GoToDeg(deg)),
        })
    }

    #[tokio::test]
    async fn nudge_from_idle_starts_at_the_measured_angle() {
        let (focuser, mut fake) = setup().await;
        let state = axis(12.0);
        let (result, command) = exchange(&mut fake, focuser.nudge(2.0, Some(&fresh(state)))).await;
        assert_eq!(result.unwrap(), 14.0);
        assert_eq!(command, go_to(14.0));
        assert!(focuser.holds_target());
    }

    #[tokio::test]
    async fn quick_nudges_add_up_from_the_target() {
        let (focuser, mut fake) = setup().await;
        let (first, command) =
            exchange(&mut fake, focuser.nudge(2.0, Some(&fresh(axis(12.0))))).await;
        assert_eq!((first.unwrap(), command), (14.0, go_to(14.0)));
        // The measured angle lags; the setpoint shows the move is active.
        let lagging = moving(12.5, 14.0);
        let (second, command) =
            exchange(&mut fake, focuser.nudge(2.0, Some(&fresh(lagging)))).await;
        assert_eq!((second.unwrap(), command), (16.0, go_to(16.0)));
    }

    #[tokio::test]
    async fn stop_sends_a_zero_jog_and_clears_the_target() {
        let (focuser, mut fake) = setup().await;
        exchange(&mut fake, focuser.nudge(2.0, Some(&fresh(axis(0.0)))))
            .await
            .0
            .unwrap();
        assert!(focuser.holds_target());
        let (result, command) = exchange(&mut fake, focuser.stop()).await;
        result.unwrap();
        assert_eq!(
            command,
            request::Command::Focus(starfinder_proto::Focus {
                r#move: Some(focus::Move::JogDeg(0.0)),
            })
        );
        assert!(!focuser.holds_target());
    }

    async fn held_target() -> (Focuser, Fake) {
        let (focuser, mut fake) = setup().await;
        exchange(&mut fake, focuser.nudge(2.0, Some(&fresh(axis(0.0)))))
            .await
            .0
            .unwrap();
        assert!(focuser.holds_target());
        (focuser, fake)
    }

    /// A sample from before any reply the fake sends.
    fn stale(focus: AxisState) -> Telemetry {
        at(0, focus)
    }

    #[tokio::test]
    async fn the_end_of_a_move_drops_the_target() {
        let (focuser, _fake) = held_target().await;
        focuser.observe(Some(&fresh(moving(1.0, 2.0))));
        assert!(focuser.holds_target());
        focuser.observe(Some(&fresh(axis(2.0))));
        assert!(!focuser.holds_target());
    }

    #[tokio::test]
    async fn a_sample_older_than_the_go_to_cannot_end_the_move() {
        let (focuser, mut fake) = setup().await;
        let idle = axis(12.0);
        exchange(&mut fake, focuser.nudge(2.0, Some(&fresh(idle))))
            .await
            .0
            .unwrap();
        // Sampled before the telescope took the command: no setpoint yet, and says nothing.
        focuser.observe(Some(&stale(idle)));
        assert!(focuser.holds_target());
        let (second, command) = exchange(&mut fake, focuser.nudge(2.0, Some(&stale(idle)))).await;
        assert_eq!((second.unwrap(), command), (16.0, go_to(16.0)));
        // A newer sample without a setpoint is the end of the move.
        focuser.observe(Some(&fresh(idle)));
        assert!(!focuser.holds_target());
        let (third, command) = exchange(&mut fake, focuser.nudge(2.0, Some(&fresh(idle)))).await;
        assert_eq!((third.unwrap(), command), (14.0, go_to(14.0)));
    }

    #[tokio::test]
    async fn a_stale_limit_does_not_drop_a_back_off_target() {
        let (focuser, mut fake) = setup().await;
        let at_switch = AxisState {
            limit_high: true,
            ..axis(190.0)
        };
        exchange(&mut fake, focuser.nudge(-2.0, Some(&fresh(at_switch))))
            .await
            .0
            .unwrap();
        focuser.observe(Some(&stale(at_switch)));
        assert!(focuser.holds_target());
        let (second, command) =
            exchange(&mut fake, focuser.nudge(-2.0, Some(&stale(at_switch)))).await;
        assert_eq!((second.unwrap(), command), (186.0, go_to(186.0)));
        focuser.observe(Some(&fresh(at_switch)));
        assert!(!focuser.holds_target());
    }

    #[tokio::test]
    async fn a_stop_during_a_nudge_in_flight_is_not_undone() {
        let (focuser, mut fake) = setup().await;
        let sample = fresh(axis(12.0));
        let nudge = focuser.nudge(2.0, Some(&sample));
        let stop = async {
            let stopper = focuser.clone();
            tokio::time::sleep(Duration::from_millis(20)).await;
            stopper.stop().await
        };
        let answer = async {
            assert_eq!(fake.next_command().await, go_to(14.0));
            // The stop is queued behind the go-to; answer both.
            tokio::time::sleep(Duration::from_millis(50)).await;
            fake.accept().await;
            fake.next_command().await;
            fake.accept().await;
        };
        let (nudged, stopped, ()) = tokio::join!(nudge, stop, answer);
        nudged.unwrap();
        stopped.unwrap();
        assert!(!focuser.holds_target());
        let (next, command) =
            exchange(&mut fake, focuser.nudge(2.0, Some(&fresh(axis(12.0))))).await;
        assert_eq!((next.unwrap(), command), (14.0, go_to(14.0)));
    }

    #[tokio::test]
    async fn a_sample_observed_while_a_go_to_is_in_flight_does_not_lose_it() {
        let (focuser, mut fake) = setup().await;
        let idle = fresh(axis(12.0));
        let nudge = focuser.nudge(2.0, Some(&idle));
        let answer = async {
            assert_eq!(fake.next_command().await, go_to(14.0));
            // A sample without a setpoint arrives before the reply: it predates the go-to.
            focuser.observe(Some(&idle));
            fake.accept().await;
        };
        let (first, ()) = tokio::join!(nudge, answer);
        assert_eq!(first.unwrap(), 14.0);
        assert!(focuser.holds_target());
        let stale = stale(axis(12.0));
        let (second, command) = exchange(&mut fake, focuser.nudge(2.0, Some(&stale))).await;
        assert_eq!((second.unwrap(), command), (16.0, go_to(16.0)));
    }

    #[tokio::test]
    async fn a_dropped_nudge_does_not_leave_a_go_to_counted_in_flight() {
        let (focuser, mut fake) = held_target().await;
        let sample = fresh(moving(1.0, 2.0));
        let nudge = focuser.nudge(2.0, Some(&sample));
        // The fake never answers; the caller gives up mid-await.
        let silent = async { fake.next_command().await };
        tokio::select! {
            _ = nudge => panic!("no reply was sent"),
            _ = silent => {}
        }
        focuser.observe(Some(&fresh(axis(2.0))));
        assert!(!focuser.holds_target());
    }

    #[tokio::test]
    async fn a_limit_drops_the_target() {
        let (focuser, _fake) = held_target().await;
        focuser.observe(Some(&fresh(AxisState {
            limit_high: true,
            ..moving(190.0, 200.0)
        })));
        assert!(!focuser.holds_target());
    }

    #[tokio::test]
    async fn an_epoch_change_drops_the_target() {
        let (focuser, _fake) = held_target().await;
        focuser.observe(Some(&fresh(moving(1.0, 2.0))));
        assert!(focuser.holds_target());
        // Even a stale sample shows the angle jumped.
        focuser.observe(Some(&stale(AxisState {
            epoch: 1,
            ..moving(1.0, 2.0)
        })));
        assert!(!focuser.holds_target());
    }

    #[tokio::test]
    async fn forget_drops_the_target() {
        let (focuser, _fake) = held_target().await;
        focuser.forget();
        assert!(!focuser.holds_target());
    }

    #[tokio::test]
    async fn a_nudge_toward_an_active_switch_is_not_sent() {
        let (focuser, mut fake) = setup().await;
        let state = AxisState {
            limit_high: true,
            ..axis(190.0)
        };
        assert!(matches!(
            focuser.nudge(2.0, Some(&fresh(state))).await,
            Err(FocusError::AtLimit(FocusLimit::High))
        ));
        fake.expect_no_command(Duration::from_millis(100)).await;
        let (back, command) = exchange(&mut fake, focuser.nudge(-2.0, Some(&fresh(state)))).await;
        assert_eq!((back.unwrap(), command), (188.0, go_to(188.0)));
        let low = AxisState {
            limit_low: true,
            ..axis(-190.0)
        };
        assert!(matches!(
            focuser.nudge(-2.0, Some(&fresh(low))).await,
            Err(FocusError::AtLimit(FocusLimit::Low))
        ));
    }

    #[tokio::test]
    async fn a_nudge_without_telemetry_is_an_error() {
        let (focuser, _fake) = setup().await;
        assert!(matches!(
            focuser.nudge(2.0, None).await,
            Err(FocusError::NoTelemetry)
        ));
    }

    #[tokio::test]
    async fn a_refusal_is_reported_and_drops_the_target() {
        let (focuser, mut fake) = held_target().await;
        let refuse = async {
            fake.next_command().await;
            fake.reject(RejectReason::WrongMode).await;
        };
        let sample = fresh(moving(1.0, 2.0));
        let (result, ()) = tokio::join!(focuser.nudge(2.0, Some(&sample)), refuse);
        assert!(matches!(result, Err(FocusError::Refused { .. })));
        assert!(!focuser.holds_target());
    }

    #[tokio::test]
    async fn clones_share_one_target() {
        let (focuser, _fake) = held_target().await;
        let clone = focuser.clone();
        assert!(clone.holds_target());
        clone.forget();
        assert!(!focuser.holds_target());
    }

    #[tokio::test]
    async fn status_reports_moving_and_limit() {
        let (focuser, _fake) = held_target().await;
        assert_eq!(focuser.status(None), FocusStatus::default());
        let state = AxisState {
            limit_low: true,
            ..moving(1.0, 2.0)
        };
        assert_eq!(
            focuser.status(Some(&fresh(state))),
            FocusStatus {
                angle_deg: Some(1.0),
                target_deg: Some(2.0),
                moving: true,
                limit: Some(FocusLimit::Low),
                feedback_ok: true,
            }
        );
        let idle = focuser.status(Some(&fresh(axis(5.0))));
        assert!(!idle.moving && idle.target_deg.is_none() && idle.limit.is_none());
    }
}
