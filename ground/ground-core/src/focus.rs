//! The one way focus is moved: nudges from a ground-side target, stop, and a status read
//! from telemetry. Camera autofocus will build on this.

use crate::session::{Session, SessionError};
use starfinder_proto::{AxisState, focus};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

/// How long after a go-to telemetry may still lack its setpoint: the sample in flight was
/// taken before the telescope saw the command. Covers a few periods at the default rate.
const SETPOINT_LAG: Duration = Duration::from_millis(500);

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
    /// When the target was sent.
    sent: Option<Instant>,
}

impl State {
    /// A go-to sent so recently that telemetry may not show its setpoint yet.
    fn in_flight(&self) -> bool {
        self.sent.is_some_and(|sent| sent.elapsed() < SETPOINT_LAG)
    }
}

/// Moves the focus axis. Clones share one target.
#[derive(Clone)]
pub struct Focuser {
    session: Session,
    state: Arc<Mutex<State>>,
}

fn active_limit(focus: &AxisState) -> Option<FocusLimit> {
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
    /// switch is active or the focus epoch changed.
    pub fn observe(&self, focus: Option<&AxisState>) {
        let Some(focus) = focus else { return };
        let mut state = self.state();
        let epoch_changed = state.epoch.is_some_and(|epoch| epoch != focus.epoch);
        state.epoch = Some(focus.epoch);
        let ended = focus.setpoint_deg.is_none() && !state.in_flight();
        if epoch_changed || ended || active_limit(focus).is_some() {
            state.target = None;
        }
    }

    /// Drops the target and the epoch, after a reboot or on a new session.
    pub fn forget(&self) {
        *self.state() = State::default();
    }

    /// Moves focus `step_deg` on (negative = in): from the target while a move is active,
    /// else from the measured angle. Returns the new target.
    pub async fn nudge(&self, step_deg: f64, focus: Option<&AxisState>) -> Result<f64, FocusError> {
        let focus = focus.ok_or(FocusError::NoTelemetry)?;
        let limit = active_limit(focus);
        match limit {
            Some(FocusLimit::High) if step_deg > 0.0 => {
                return Err(FocusError::AtLimit(FocusLimit::High));
            }
            Some(FocusLimit::Low) if step_deg < 0.0 => {
                return Err(FocusError::AtLimit(FocusLimit::Low));
            }
            _ => {}
        }
        let held = {
            let state = self.state();
            state
                .target
                .filter(|_| focus.setpoint_deg.is_some() || state.in_flight())
        };
        let base = match held {
            Some(target) if limit.is_none() => target,
            _ => f64::from(focus.angle_deg),
        };
        let target = base + step_deg;
        self.state().epoch = Some(focus.epoch);
        self.move_to(target).await?;
        Ok(target)
    }

    /// Goes to `angle_deg` and holds it as the target.
    pub async fn move_to(&self, angle_deg: f64) -> Result<(), FocusError> {
        match self
            .session
            .focus(focus::Move::GoToDeg(angle_deg as f32))
            .await
        {
            Ok(()) => {
                let mut state = self.state();
                state.target = Some(angle_deg);
                state.sent = Some(Instant::now());
                Ok(())
            }
            Err(error) => {
                if matches!(error, SessionError::Rejected { .. }) {
                    self.state().target = None;
                }
                Err(map_error(error))
            }
        }
    }

    /// Stops focus where it is (a jog of 0°) and drops the target.
    pub async fn stop(&self) -> Result<(), FocusError> {
        self.state().target = None;
        self.session
            .focus(focus::Move::JogDeg(0.0))
            .await
            .map_err(map_error)
    }

    pub fn status(&self, focus: Option<&AxisState>) -> FocusStatus {
        let Some(focus) = focus else {
            return FocusStatus::default();
        };
        let moving = focus.setpoint_deg.is_some();
        FocusStatus {
            angle_deg: Some(f64::from(focus.angle_deg)),
            target_deg: if moving {
                self.state().target.or(focus.setpoint_deg.map(f64::from))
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

fn map_error(error: SessionError) -> FocusError {
    match error {
        SessionError::Rejected { reason, detail } => FocusError::Refused {
            detail: format!("{reason:?}: {detail}"),
        },
        other => FocusError::Session(other),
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
        let (result, command) = exchange(&mut fake, focuser.nudge(2.0, Some(&state))).await;
        assert_eq!(result.unwrap(), 14.0);
        assert_eq!(command, go_to(14.0));
        assert!(focuser.holds_target());
    }

    #[tokio::test]
    async fn quick_nudges_add_up_from_the_target() {
        let (focuser, mut fake) = setup().await;
        let (first, command) = exchange(&mut fake, focuser.nudge(2.0, Some(&axis(12.0)))).await;
        assert_eq!((first.unwrap(), command), (14.0, go_to(14.0)));
        // The measured angle lags; the setpoint shows the move is active.
        let lagging = moving(12.5, 14.0);
        let (second, command) = exchange(&mut fake, focuser.nudge(2.0, Some(&lagging))).await;
        assert_eq!((second.unwrap(), command), (16.0, go_to(16.0)));
    }

    #[tokio::test]
    async fn stop_sends_a_zero_jog_and_clears_the_target() {
        let (focuser, mut fake) = setup().await;
        exchange(&mut fake, focuser.nudge(2.0, Some(&axis(0.0))))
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
        exchange(&mut fake, focuser.nudge(2.0, Some(&axis(0.0))))
            .await
            .0
            .unwrap();
        assert!(focuser.holds_target());
        (focuser, fake)
    }

    /// Pretends the go-to went out long ago.
    fn age_the_send(focuser: &Focuser) {
        focuser.state().sent = Instant::now().checked_sub(2 * SETPOINT_LAG);
    }

    #[tokio::test]
    async fn the_end_of_a_move_drops_the_target() {
        let (focuser, _fake) = held_target().await;
        // Telemetry taken before the telescope saw the go-to proves nothing.
        focuser.observe(Some(&axis(0.0)));
        assert!(focuser.holds_target());
        age_the_send(&focuser);
        focuser.observe(Some(&moving(1.0, 2.0)));
        assert!(focuser.holds_target());
        focuser.observe(Some(&axis(2.0)));
        assert!(!focuser.holds_target());
    }

    #[tokio::test]
    async fn a_nudge_right_after_a_nudge_adds_up_before_telemetry_shows_the_move() {
        let (focuser, mut fake) = setup().await;
        let idle = axis(12.0);
        exchange(&mut fake, focuser.nudge(2.0, Some(&idle)))
            .await
            .0
            .unwrap();
        focuser.observe(Some(&idle));
        let (second, command) = exchange(&mut fake, focuser.nudge(2.0, Some(&idle))).await;
        assert_eq!((second.unwrap(), command), (16.0, go_to(16.0)));
        // Later, an idle sample is the end of the move and the next nudge starts afresh.
        age_the_send(&focuser);
        let (third, command) = exchange(&mut fake, focuser.nudge(2.0, Some(&idle))).await;
        assert_eq!((third.unwrap(), command), (14.0, go_to(14.0)));
    }

    #[tokio::test]
    async fn a_limit_drops_the_target() {
        let (focuser, _fake) = held_target().await;
        focuser.observe(Some(&AxisState {
            limit_high: true,
            ..moving(190.0, 200.0)
        }));
        assert!(!focuser.holds_target());
    }

    #[tokio::test]
    async fn an_epoch_change_drops_the_target() {
        let (focuser, _fake) = held_target().await;
        focuser.observe(Some(&moving(1.0, 2.0)));
        assert!(focuser.holds_target());
        focuser.observe(Some(&AxisState {
            epoch: 1,
            ..moving(1.0, 2.0)
        }));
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
            focuser.nudge(2.0, Some(&state)).await,
            Err(FocusError::AtLimit(FocusLimit::High))
        ));
        fake.expect_no_command(Duration::from_millis(100)).await;
        let (back, command) = exchange(&mut fake, focuser.nudge(-2.0, Some(&state))).await;
        assert_eq!((back.unwrap(), command), (188.0, go_to(188.0)));
        let low = AxisState {
            limit_low: true,
            ..axis(-190.0)
        };
        assert!(matches!(
            focuser.nudge(-2.0, Some(&low)).await,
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
        let state = moving(1.0, 2.0);
        let (result, ()) = tokio::join!(focuser.nudge(2.0, Some(&state)), refuse);
        assert!(matches!(result, Err(FocusError::Refused { .. })));
        assert!(!focuser.holds_target());
    }

    #[tokio::test]
    async fn clones_share_one_target() {
        let (focuser, _fake) = held_target().await;
        assert!(focuser.clone().holds_target());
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
            focuser.status(Some(&state)),
            FocusStatus {
                angle_deg: Some(1.0),
                target_deg: Some(2.0),
                moving: true,
                limit: Some(FocusLimit::Low),
                feedback_ok: true,
            }
        );
        let idle = focuser.status(Some(&axis(5.0)));
        assert!(!idle.moving && idle.target_deg.is_none() && idle.limit.is_none());
    }
}
