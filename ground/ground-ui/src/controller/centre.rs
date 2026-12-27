//! Centring from the Pointing page: finds the target followed in the live view, brings it to the
//! middle and syncs on it. It runs as a motion task, so Stop and a closed session end it as any
//! move; Cancel ends it and leaves the track running.

use super::track::{Followed, LandingRequest, TrackEvent, TrackerSlot, rejected, replace_followed};
use super::{
    Controller, FinishGuard, Interlocks, LogKind, Motion, MotionEvent, MotionEvents, PhotoStatus,
    Refusal, Snapshot,
};
use ground_core::centre::{CentreError, Centred, Progress, Reach, Steer, SteerError, centre};
use ground_core::pointing::{
    AxisOffset, ELEVATION_MARGIN_DEG, FIRMWARE_DEFAULT_LIMITS, MAX_ELEVATION_DEG, PointingLimits,
};
use ground_core::session::Session;
use ground_core::tracker::path::AxisTarget;
use std::sync::{Arc, Mutex};
use std::time::SystemTime;
use tokio::sync::{oneshot, watch};

/// The run in progress, or how the last one ended.
#[derive(Clone, Debug, Default, PartialEq)]
pub enum CentreView {
    #[default]
    Idle,
    Running(Progress),
    /// Centred, and synced on it.
    Done {
        /// How much of the sky the picture's width covers, as measured.
        picture_width_deg: f64,
    },
    /// Ended by the user.
    Stopped,
    Failed(String),
}

#[derive(Debug)]
pub(super) enum CentreEvent {
    Progress(Progress),
    Finished(Result<Centred, CentreError>),
    /// Ended by a stop, or the session closing, before it finished.
    Cancelled,
}

#[derive(Default)]
pub(super) struct CentreState {
    pub(super) view: CentreView,
    /// Ends the run when dropped.
    run: Option<oneshot::Sender<()>>,
    /// Numbers the runs; news of an earlier one is dropped.
    id: u64,
}

/// Why centring cannot start, if it cannot.
fn refusal(
    interlocks: Interlocks,
    autofocus: bool,
    photo: &PhotoStatus,
    following: bool,
    landing: bool,
) -> Option<&'static str> {
    interlocks
        .refusal(Motion::Move)
        .map(Refusal::text)
        .or(autofocus.then_some("autofocus is running"))
        .or((*photo == PhotoStatus::Taking).then_some("taking a photo…"))
        .or((!following).then_some("not following a target"))
        .or(landing.then_some("still settling on the target"))
}

impl Snapshot {
    /// Why Centre cannot be pressed, if it cannot.
    pub fn centre_refusal(&self) -> Option<&'static str> {
        refusal(
            self.interlocks(),
            self.autofocus_running(),
            &self.camera.photo,
            self.pointing.tracking.is_some(),
            self.pointing.landing,
        )
    }

    pub fn centring(&self) -> bool {
        matches!(self.pointing.centre, CentreView::Running(_))
    }
}

/// Moves the running track off the path it was on when centring started, nudges included.
struct TrackSteer {
    session: Session,
    slot: TrackerSlot,
    followed: Arc<Mutex<Followed>>,
    track: u64,
    from: AxisTarget,
    play: AxisOffset,
    limits: PointingLimits,
    events: MotionEvents,
    generation: u64,
    /// True while a move is being sent: ended then, what the track follows would not be known.
    sending: watch::Sender<bool>,
}

impl Steer for TrackSteer {
    async fn go(&self, offset: AxisOffset) -> Result<SystemTime, SteerError> {
        let offset = AxisTarget {
            az_deg: self.from.az_deg + offset.az_deg,
            el_deg: self.from.el_deg + offset.el_deg,
        };
        let landing = LandingRequest {
            axes: [true, true],
            play: self.play,
            limits: self.limits,
        };
        let slot = self.slot.clone();
        let change = |followed: &Followed| Followed {
            offset,
            ..followed.clone()
        };
        self.sending.send_replace(true);
        let result = replace_followed(&self.session, slot, &self.followed, Some(landing), change);
        let result = result.await;
        self.sending.send_replace(false);
        let replaced = result.ok_or(SteerError::Ended)?.map_err(|error| {
            if rejected(&error) {
                SteerError::Refused(error.to_string())
            } else {
                SteerError::Ended
            }
        })?;
        let event = TrackEvent::NudgeAccepted {
            id: self.track,
            offset,
            replaced,
        };
        let _ = self.events.send((self.generation, event.into()));
        Ok(self.followed.lock().unwrap().landed)
    }
}

impl Controller {
    pub(super) fn centring(&self) -> bool {
        self.centre.run.is_some()
    }

    /// Starts a run, turning live view on for it.
    pub(super) fn centre_start(&mut self) {
        if self.centring() {
            return self.log(LogKind::Warning, "centre: already running");
        }
        let refusal = refusal(
            self.interlocks(),
            self.autofocus_running(),
            self.camera_photo(),
            self.tracking_target().is_some(),
            self.landing(),
        );
        if let Some(refusal) = refusal {
            return self.centre_failed(refusal.into());
        }
        let Some((track, followed, target)) = self.running_sky_track("centre") else {
            return self.centre_failed("the track is not running yet".into());
        };
        let (sky, from) = {
            let followed = followed.lock().unwrap();
            (followed.sky.clone(), followed.offset)
        };
        let (Some(session), Some(sky)) = (self.link.session.clone(), sky) else {
            return;
        };
        if !self.camera_live_view_on() {
            self.camera_live_view(true);
        }
        let limits = self.pointing_limits().unwrap_or(FIRMWARE_DEFAULT_LIMITS);
        let reach = Reach {
            target_el_deg: sky.sky(SystemTime::now()).el_deg,
            allowed_deg: limits.horizon_limit_deg + ELEVATION_MARGIN_DEG..=MAX_ELEVATION_DEG,
        };
        self.log(
            LogKind::Command,
            format!("centre {} in the picture", target.name()),
        );
        self.centre.id += 1;
        self.centre.view = CentreView::Running(Progress::Searching {
            looked: 0,
            places: 0,
        });
        let id = self.centre.id;
        let (run, cancelled) = oneshot::channel();
        self.centre.run = Some(run);
        let slot = self.tracker.clone();
        let events = self.events.clone();
        let play = self.landing_request([true, true]).play;
        self.spawn_motion(false, move |generation| {
            let news = move |event| MotionEvent::Centre { id, event };
            let guard = FinishGuard::new(generation, events.clone(), news(CentreEvent::Cancelled));
            let (sending, mut sent) = watch::channel(false);
            let steer = TrackSteer {
                session: session.clone(),
                slot,
                followed,
                track,
                from,
                play,
                limits,
                events: events.clone(),
                generation,
                sending,
            };
            async move {
                let progress = move |progress| {
                    let event = news(CentreEvent::Progress(progress));
                    let _ = events.send((generation, event));
                };
                let run = centre(&session, &steer, &reach, progress);
                tokio::pin!(run);
                tokio::select! {
                    biased;
                    _ = cancelled => tokio::select! {
                        biased;
                        _ = sent.wait_for(|sending| !sending) => {}
                        _ = &mut run => {}
                    },
                    result = &mut run => guard.finish(news(CentreEvent::Finished(result))),
                }
            }
        });
    }

    /// Ends the run at the user's wish; the track goes on where it is.
    pub(super) fn centre_cancel(&mut self) {
        if self.centring() {
            self.log(LogKind::Command, "centre: cancel");
            self.centre.run = None;
            self.centre.view = CentreView::Stopped;
        }
    }

    /// The track ended under the run, if there is one.
    pub(super) fn centre_track_ended(&mut self) {
        if self.centring() {
            self.centre_failed(CentreError::from(SteerError::Ended).to_string());
        }
    }

    fn centre_failed(&mut self, error: String) {
        self.log(LogKind::Warning, format!("centre: {error}"));
        self.centre.run = None;
        self.centre.view = CentreView::Failed(error);
    }

    pub(super) fn centre_event(&mut self, id: u64, event: CentreEvent) {
        if id != self.centre.id || !self.centring() {
            return;
        }
        match event {
            CentreEvent::Progress(progress) => self.centre.view = CentreView::Running(progress),
            CentreEvent::Cancelled => {
                self.centre.run = None;
                self.centre.view = CentreView::Stopped;
            }
            CentreEvent::Finished(Err(error)) => self.centre_failed(error.to_string()),
            CentreEvent::Finished(Ok(centred)) => {
                self.centre.run = None;
                let picture_width_deg = centred.picture_width_deg;
                self.log(
                    LogKind::Info,
                    format!("centred: the picture is {picture_width_deg:.2}° wide"),
                );
                if self.sync_on_path() {
                    self.centre.view = CentreView::Done { picture_width_deg };
                } else {
                    self.centre_failed("centred, but not synced".into());
                }
            }
        }
    }

    /// Syncs on the path followed now, nudges included: the camera has shown that it goes through
    /// the target. The axes themselves may rest anywhere within their hold band of it.
    fn sync_on_path(&mut self) -> bool {
        if !self.allowed(Motion::Move, "sync") {
            return false;
        }
        let Some((id, followed, target)) = self.running_sky_track("sync") else {
            return false;
        };
        let now = SystemTime::now();
        let (sky, at) = {
            let followed = followed.lock().unwrap();
            let at = followed.base.at(now);
            let at = AxisTarget {
                az_deg: at.az_deg + followed.offset.az_deg,
                el_deg: at.el_deg + followed.offset.el_deg,
            };
            (followed.sky.clone(), at)
        };
        sky.is_some_and(|sky| self.sync_at(id, followed, target, &sky, now, at))
    }
}
