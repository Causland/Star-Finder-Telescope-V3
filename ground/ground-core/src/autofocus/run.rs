//! Runs the search on the telescope.

use super::search::{RUN_UP_DEG, Search, SearchError, Step};
use super::sharpness::sharpness;
use crate::camera::live_view::LiveViewFrame;
use crate::focus::{FocusError, Focuser, active_limit};
use crate::session::{Session, SessionState};
use starfinder_proto::{AxisState, Telemetry};
use std::time::Duration;
use tokio::sync::watch;
use tokio::time::timeout;

/// The longest a focus move may take: the whole travel, and the 5 s the telescope allows a move
/// to settle.
const MOVE_TIMEOUT: Duration = Duration::from_secs(20);
/// How long to wait for a live-view frame.
const FRAME_TIMEOUT: Duration = Duration::from_secs(5);
/// Frames left out after a move: one may have been on its way and one being exposed.
const SKIPPED_FRAMES: usize = 2;
/// Frames measured at each angle; the middle value counts.
const MEASURED_FRAMES: usize = 3;
/// The final focus must be at least this part as sharp as the sharpest reading.
const FINAL_PART: f64 = 0.6;
/// Times to go to the final focus before giving up.
const FINAL_TRIES: u32 = 2;

/// How far the run is, for display.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Progress {
    /// Focus angles measured.
    pub measured: u32,
    /// The sharpest focus angle so far.
    pub best_deg: Option<f64>,
}

/// The focus the run ended at.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Focused {
    pub angle_deg: f64,
}

#[derive(Debug, thiserror::Error)]
pub enum AutofocusError {
    #[error("{0}")]
    Search(#[from] SearchError),
    #[error("{0}")]
    Focus(#[from] FocusError),
    #[error("the focus servo reports no angle")]
    NoFeedback,
    #[error("the focus move did not end")]
    MoveTimeout,
    #[error("no live-view frames arrive")]
    NoFrames,
    #[error("the telescope restarted")]
    Rebooted,
    #[error("the picture changed: it is less sharp at the focus found")]
    NotReached,
    #[error("the link closed")]
    Closed,
}

/// Finds the sharpest focus around the current one and leaves the focuser there. Live view must
/// be on. When nothing is found, focus goes back to where it started.
///
/// Dropping the future sends nothing more; the caller stops focus. It must not overlap other
/// focus moves.
pub async fn autofocus(
    session: &Session,
    focuser: &Focuser,
    progress: impl Fn(Progress),
) -> Result<Focused, AutofocusError> {
    let mut run = Run {
        focuser,
        state: session.state(),
        frames: session.live_view_frames(),
        epoch: None,
    };
    let start = run.at_rest().await?;
    let start_deg = f64::from(start.angle_deg);
    run.epoch = Some(start.epoch);
    let result = run.search(start_deg, progress).await;
    if let Err(AutofocusError::Search(_) | AutofocusError::NoFrames | AutofocusError::NotReached) =
        result
    {
        // The reason for the failure matters more than one of this move.
        let _ = run.approach(start_deg).await;
    }
    if let Err(AutofocusError::MoveTimeout) = result {
        let _ = focuser.stop().await;
    }
    result
}

struct Run<'a> {
    focuser: &'a Focuser,
    state: watch::Receiver<SessionState>,
    frames: watch::Receiver<Option<LiveViewFrame>>,
    /// The focus epoch at the start; another one counts its angles from elsewhere.
    epoch: Option<u32>,
}

impl Run<'_> {
    async fn search(
        &mut self,
        start_deg: f64,
        progress: impl Fn(Progress),
    ) -> Result<Focused, AutofocusError> {
        let mut search = Search::new(start_deg);
        let mut measured = 0;
        progress(Progress::default());
        let (deg, highest) = loop {
            match search.next_step()? {
                Step::Done { deg, sharpness } => break (deg, sharpness),
                Step::Measure { deg, run_up } => {
                    if run_up {
                        self.go_to(deg - RUN_UP_DEG, &mut search).await?;
                    }
                    let angle_deg = self.go_to(deg, &mut search).await?;
                    let sharpness = self.measure().await?;
                    search.record(angle_deg, sharpness);
                    measured += 1;
                    progress(Progress {
                        measured,
                        best_deg: search.best_deg(),
                    });
                }
            }
        };
        for _ in 0..FINAL_TRIES {
            let angle_deg = self.approach(deg).await?;
            if self
                .measure()
                .await?
                .is_some_and(|sharpness| sharpness >= FINAL_PART * highest)
            {
                return Ok(Focused { angle_deg });
            }
        }
        Err(AutofocusError::NotReached)
    }

    /// Goes to `deg` turning up, as the measurements did.
    async fn approach(&mut self, deg: f64) -> Result<f64, AutofocusError> {
        self.focuser.move_to(deg - RUN_UP_DEG).await?;
        self.at_rest().await?;
        self.focuser.move_to(deg).await?;
        Ok(f64::from(self.at_rest().await?.angle_deg))
    }

    /// Goes to `deg`, tells `search` when a limit switch ended the move, and returns the angle
    /// reached.
    async fn go_to(&mut self, deg: f64, search: &mut Search) -> Result<f64, AutofocusError> {
        self.focuser.move_to(deg).await?;
        let axis = self.at_rest().await?;
        let angle_deg = f64::from(axis.angle_deg);
        if let Some(end) = active_limit(&axis) {
            search.limit(end, angle_deg);
        }
        Ok(angle_deg)
    }

    /// Waits until the focus move has ended.
    async fn at_rest(&mut self) -> Result<AxisState, AutofocusError> {
        let focuser = self.focuser;
        let ended = |state: &SessionState| -> Option<AxisState> {
            let telemetry: &Telemetry = &state.telemetry.as_ref()?.message;
            let status = focuser.status(Some(telemetry));
            telemetry.focus.filter(|_| !status.moving)
        };
        let axis = timeout(MOVE_TIMEOUT, async {
            loop {
                if let Some(axis) = ended(&self.state.borrow_and_update()) {
                    return Ok(axis);
                }
                if self.state.changed().await.is_err() {
                    return Err(AutofocusError::Closed);
                }
            }
        })
        .await
        .map_err(|_| AutofocusError::MoveTimeout)??;
        if !axis.feedback_ok {
            return Err(AutofocusError::NoFeedback);
        }
        if self.epoch.is_some_and(|epoch| epoch != axis.epoch) {
            return Err(AutofocusError::Rebooted);
        }
        Ok(axis)
    }

    /// The sharpness here, from frames exposed after now.
    async fn measure(&mut self) -> Result<Option<f64>, AutofocusError> {
        self.frames.mark_unchanged();
        for _ in 0..SKIPPED_FRAMES {
            self.next_frame().await?;
        }
        let mut values = Vec::with_capacity(MEASURED_FRAMES);
        while values.len() < MEASURED_FRAMES {
            let frame = self.next_frame().await?;
            // A frame that does not decode is skipped, as on the page.
            if let Ok(Ok(value)) = tokio::task::spawn_blocking(move || sharpness(&frame.jpeg)).await
            {
                values.push(value);
            }
        }
        // A frame without the target orders lowest.
        values.sort_by(|a, b| a.unwrap_or(0.0).total_cmp(&b.unwrap_or(0.0)));
        Ok(values[MEASURED_FRAMES / 2])
    }

    async fn next_frame(&mut self) -> Result<LiveViewFrame, AutofocusError> {
        timeout(FRAME_TIMEOUT, async {
            loop {
                if self.frames.changed().await.is_err() {
                    return Err(AutofocusError::Closed);
                }
                if let Some(frame) = self.frames.borrow_and_update().clone() {
                    return Ok(frame);
                }
            }
        })
        .await
        .map_err(|_| AutofocusError::NoFrames)?
    }
}
