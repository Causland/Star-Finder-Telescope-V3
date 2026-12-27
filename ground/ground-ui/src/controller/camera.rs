//! The camera from the Camera page: live view, exposure and gain, and photos saved to a
//! folder.
//!
//! The controller keeps what the user wants (the settings, live view on or off) and brings
//! the telescope to it: on connect, after a reconnect or an update, and when the telescope
//! refused because it was busy. One camera request runs at a time, in the background;
//! changes made meanwhile wait, only the latest of each kind. JPEGs are decoded off this
//! task and off the UI's.

use super::{Controller, LogKind};
use ground_core::camera::live_view::{LiveViewFrame, LiveViewStats};
use ground_core::camera::{self, CameraError, CameraSettings, PhotoMeta};
use ground_core::session::{Session, SessionError};
use starfinder_proto::{CameraConfigReply, Mode, RejectReason, camera_state};
use std::fmt;
use std::path::PathBuf;
use std::sync::Arc;
use std::time::SystemTime;
use tokio::sync::watch;
use zune_jpeg::JpegDecoder;
use zune_jpeg::zune_core::bytestream::ZCursor;
use zune_jpeg::zune_core::colorspace::ColorSpace;
use zune_jpeg::zune_core::options::DecoderOptions;

/// Live-view frames asked for, per second.
pub const LIVE_VIEW_RATE_HZ: f32 = 5.0;

/// A decoded picture, ready to upload as a texture.
#[derive(PartialEq, Eq)]
pub struct DecodedImage {
    /// Width and height, in pixels.
    pub size: [usize; 2],
    /// Three bytes per pixel, row by row.
    pub rgb: Vec<u8>,
}

/// Without the pixels: snapshots are printed when a test fails.
impl fmt::Debug for DecodedImage {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "DecodedImage({}x{})", self.size[0], self.size[1])
    }
}

/// The range of the manual settings, as the telescope's sensor reports it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CameraLimits {
    pub exposure_min_us: u32,
    pub exposure_max_us: u32,
    pub gain_max: f32,
}

#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub enum PhotoStatus {
    #[default]
    Idle,
    Taking,
    Saved(PathBuf),
    Failed(String),
}

/// The camera as published.
#[derive(Clone, Debug, Default)]
pub struct CameraView {
    /// The user wants live view; frames come once the telescope sends them.
    pub live_view_on: bool,
    /// The latest live-view frame; none while live view is off.
    pub latest_frame: Option<Arc<DecodedImage>>,
    pub stats: LiveViewStats,
    /// Known once the telescope has answered with them.
    pub limits: Option<CameraLimits>,
    /// Where photos are saved.
    pub dir: Option<PathBuf>,
    pub photo: PhotoStatus,
    /// The last photo taken since the app started.
    pub last_photo: Option<Arc<DecodedImage>>,
    /// Why the telescope did not take the last settings or live-view request.
    pub error: Option<String>,
}

/// The outcome of a camera request or a decode. All but `Photo` carry the session they
/// belong to; a photo is saved, and reported, even if the link closed meanwhile.
#[derive(Debug)]
pub(super) enum CameraEvent {
    Configured(u64, Result<CameraConfigReply, CameraError>),
    LiveView(u64, Result<(), CameraError>),
    Frame(u64, Option<Arc<DecodedImage>>),
    Photo(PhotoOutcome),
}

#[derive(Debug)]
pub(super) struct PhotoOutcome {
    saved: Result<PathBuf, String>,
    image: Option<Arc<DecodedImage>>,
}

/// The controller's camera state.
#[derive(Default)]
pub(super) struct CameraState {
    /// Bumped when a session starts or ends, so an outcome of an earlier one is dropped.
    session_id: u64,
    /// None until the UI has said what it wants; the telescope's are then left alone.
    settings: Option<CameraSettings>,
    live_view_on: bool,
    /// `settings` still has to be sent.
    settings_dirty: bool,
    /// `live_view_on` still has to be sent.
    live_view_dirty: bool,
    /// A settings or live-view request was sent and not answered yet.
    in_flight: bool,
    /// The settings the telescope applied last, for a photo's details.
    applied: Option<CameraConfigReply>,
    error: Option<String>,
    /// The telescope was Updating when last seen: live view stopped, requests refused.
    was_updating: bool,
    /// No telemetry was looked at since the last connect or reconnect: live view may still
    /// be on from before it.
    unseen: bool,

    /// The session's live-view frames.
    pub(super) frames: Option<watch::Receiver<Option<LiveViewFrame>>>,
    /// A frame is being decoded; the next waits, and only the latest is kept.
    decoding: bool,
    latest_frame: Option<Arc<DecodedImage>>,

    dir: Option<PathBuf>,
    photo: PhotoStatus,
    /// A photo was asked for and waits for the settings before it.
    photo_wanted: bool,
    last_photo: Option<Arc<DecodedImage>>,
}

impl CameraState {
    /// Whether to wait for the next live-view frame.
    pub(super) fn wants_frame(&self) -> bool {
        self.frames.is_some() && !self.decoding
    }

    fn all_dirty(&mut self) {
        self.settings_dirty = self.settings.is_some();
        self.live_view_dirty = self.live_view_on;
    }
}

/// Waits for the next live-view frame; `None` once the session is gone. Only polled when
/// `wants_frame`.
pub(super) async fn next_frame(
    frames: &mut Option<watch::Receiver<Option<LiveViewFrame>>>,
) -> Option<LiveViewFrame> {
    let frames = frames.as_mut()?;
    loop {
        frames.changed().await.ok()?;
        let frame = frames.borrow_and_update().clone();
        if frame.is_some() {
            return frame;
        }
    }
}

fn decode(jpeg: &[u8]) -> Result<Arc<DecodedImage>, String> {
    let options = DecoderOptions::default().jpeg_set_out_colorspace(ColorSpace::RGB);
    let mut decoder = JpegDecoder::new_with_options(ZCursor::new(jpeg), options);
    let rgb = decoder.decode().map_err(|error| error.to_string())?;
    let (width, height) = decoder.dimensions().ok_or("no dimensions")?;
    if rgb.len() != width * height * 3 {
        return Err("unexpected pixel format".into());
    }
    Ok(Arc::new(DecodedImage {
        size: [width, height],
        rgb,
    }))
}

/// The telescope refused for now: it is taking a photo or updating.
fn refused_for_now(error: &CameraError) -> bool {
    matches!(
        error,
        CameraError::Refused {
            reason: RejectReason::CameraBusy | RejectReason::WrongMode,
            ..
        }
    )
}

/// The apparent right ascension and declination now, in degrees, from the Earth's centre.
fn ra_dec_deg(target: ephemeris::Target, utc: SystemTime) -> (f64, f64) {
    use ephemeris::{Target, planets, stars, time};
    let jde = time::jde_from_jd_ut(time::julian_day(utc));
    match target {
        Target::Body(body) => {
            let (ra, dec, _) = planets::apparent_ra_dec_dist(body, jde);
            (ra, dec)
        }
        Target::Star(id) => stars::apparent_ra_dec(id.star(), jde),
    }
}

/// Fetches a photo, checks that it is a picture, and saves it.
async fn take(
    session: Session,
    telescope: std::net::SocketAddr,
    dir: PathBuf,
    meta: PhotoMeta,
) -> PhotoOutcome {
    let failed = |error: String| PhotoOutcome {
        saved: Err(error),
        image: None,
    };
    let photo = match camera::capture(&session, telescope).await {
        Ok(photo) => photo,
        Err(error) => return failed(error.to_string()),
    };
    // Not held while saving: the photo no longer needs the link.
    drop(session);
    let work = tokio::task::spawn_blocking(move || {
        let image = decode(&photo.jpeg).map_err(|error| format!("a corrupt photo: {error}"))?;
        let meta = PhotoMeta {
            capture_id: photo.capture_id,
            ..meta
        };
        let saved = camera::save(&dir, &photo, &meta).map_err(|error| error.to_string());
        Ok(PhotoOutcome {
            saved,
            image: Some(image),
        })
    });
    match work.await {
        Ok(Ok(outcome)) => outcome,
        Ok(Err(error)) => failed(error),
        Err(error) => failed(format!("the save task stopped: {error}")),
    }
}

impl Controller {
    pub(super) fn camera_view(&self) -> CameraView {
        let state = &self.camera;
        CameraView {
            live_view_on: state.live_view_on,
            latest_frame: state.latest_frame.clone(),
            stats: self
                .link
                .state
                .as_ref()
                .map(|session| session.borrow().live_view)
                .unwrap_or_default(),
            limits: state.applied.map(|reply| CameraLimits {
                exposure_min_us: reply.exposure_min_us,
                exposure_max_us: reply.exposure_max_us,
                gain_max: reply.gain_max,
            }),
            dir: state.dir.clone(),
            photo: state.photo.clone(),
            last_photo: state.last_photo.clone(),
            error: state.error.clone(),
        }
    }

    pub(super) fn camera_live_view_on(&self) -> bool {
        self.camera.live_view_on
    }

    pub(super) fn camera_photo(&self) -> &PhotoStatus {
        &self.camera.photo
    }

    pub(super) fn camera_live_view(&mut self, on: bool) {
        if !on {
            // It cannot see.
            self.autofocus_cancel();
            self.centre_cancel();
        }
        self.camera.live_view_on = on;
        self.camera.live_view_dirty = true;
        if !on {
            self.camera.latest_frame = None;
        }
        self.camera_send();
    }

    pub(super) fn camera_settings(&mut self, settings: CameraSettings) {
        self.camera.settings = Some(settings);
        self.camera.settings_dirty = true;
        self.camera_send();
    }

    pub(super) fn camera_dir(&mut self, dir: PathBuf) {
        self.camera.dir = Some(dir).filter(|dir| !dir.as_os_str().is_empty());
    }

    pub(super) fn camera_new_session(&mut self, session: &Session) {
        self.camera.session_id += 1;
        self.camera.in_flight = false;
        self.camera.decoding = false;
        self.camera.was_updating = false;
        self.camera.unseen = true;
        self.camera.applied = None;
        self.camera.error = None;
        self.camera.latest_frame = None;
        self.camera.frames = Some(session.live_view_frames());
        self.camera.all_dirty();
    }

    /// The link is back, perhaps to a telescope that rebooted onto its defaults.
    pub(super) fn camera_reconnected(&mut self) {
        self.camera.all_dirty();
        // Or to one that kept running and never heard that live view was turned off.
        self.camera.unseen = true;
        self.camera_send();
    }

    pub(super) fn camera_session_closed(&mut self) {
        self.camera.session_id += 1;
        self.camera.in_flight = false;
        self.camera.frames = None;
        self.camera.latest_frame = None;
        if std::mem::take(&mut self.camera.photo_wanted) {
            self.camera_photo_failed("the link closed");
        }
    }

    /// Sends again what the telescope could not take before, once it can.
    pub(super) fn camera_telemetry(&mut self) {
        let Some(telemetry) = &self.telemetry else {
            return;
        };
        if telemetry.mode() == Mode::Updating {
            self.camera.was_updating = true;
            return;
        }
        if std::mem::take(&mut self.camera.was_updating) {
            // An update that failed: live view stopped when it began.
            self.camera.all_dirty();
        }
        if let Some(camera) = &telemetry.camera
            && std::mem::take(&mut self.camera.unseen)
            && camera.state() == camera_state::State::LiveView
            && !self.camera.live_view_on
        {
            self.camera.live_view_dirty = true;
        }
        self.camera_send();
    }

    /// Starts the next camera request, if one is due and none is in flight: settings, then
    /// live view, then a photo, so a photo has the settings chosen before it.
    pub(super) fn camera_send(&mut self) {
        let Some(session) = self.link.session.clone() else {
            return;
        };
        if self.camera.in_flight {
            return;
        }
        let id = self.camera.session_id;
        let events = self.camera_events.clone();
        // While a photo is being taken the telescope refuses settings; they wait.
        let taking = self.camera.photo == PhotoStatus::Taking && !self.camera.photo_wanted;
        if self.camera.settings_dirty
            && !taking
            && let Some(settings) = self.camera.settings
        {
            self.camera.settings_dirty = false;
            self.camera.in_flight = true;
            tokio::spawn(async move {
                let result = camera::configure(&session, settings).await;
                let _ = events.send(CameraEvent::Configured(id, result));
            });
        } else if self.camera.live_view_dirty {
            self.camera.live_view_dirty = false;
            self.camera.in_flight = true;
            let on = self.camera.live_view_on;
            tokio::spawn(async move {
                let result = camera::live_view(&session, on, LIVE_VIEW_RATE_HZ).await;
                let _ = events.send(CameraEvent::LiveView(id, result));
            });
        } else if std::mem::take(&mut self.camera.photo_wanted) {
            self.camera_start_photo(session);
        }
    }

    pub(super) fn camera_event(&mut self, event: CameraEvent) {
        let current = self.camera.session_id;
        match event {
            CameraEvent::Configured(id, result) if id == current => {
                self.camera.in_flight = false;
                match result {
                    Ok(reply) => {
                        self.camera.applied = Some(reply);
                        self.camera.error = None;
                        self.camera_send();
                    }
                    Err(error) => {
                        self.camera.settings_dirty |= refused_for_now(&error);
                        self.camera_refused("exposure and gain", &error);
                    }
                }
            }
            CameraEvent::LiveView(id, result) if id == current => {
                self.camera.in_flight = false;
                match result {
                    Ok(()) => {
                        self.camera.error = None;
                        self.camera_send();
                    }
                    Err(error) => {
                        self.camera.live_view_dirty |= refused_for_now(&error);
                        self.camera_refused("live view", &error);
                    }
                }
            }
            CameraEvent::Frame(id, image) if id == current => {
                self.camera.decoding = false;
                if self.camera.live_view_on && image.is_some() {
                    self.camera.latest_frame = image;
                }
            }
            CameraEvent::Photo(outcome) => {
                if outcome.image.is_some() {
                    self.camera.last_photo = outcome.image;
                }
                match outcome.saved {
                    Ok(path) => {
                        self.log(LogKind::Info, format!("photo saved: {}", path.display()));
                        self.camera.photo = PhotoStatus::Saved(path);
                    }
                    Err(error) => self.camera_photo_failed(&error),
                }
                self.camera_send();
            }
            CameraEvent::Configured(..) | CameraEvent::LiveView(..) | CameraEvent::Frame(..) => {}
        }
    }

    /// A settings or live-view request failed. A refusal for now is sent again when
    /// telemetry shows that the telescope can take it, a lost link on the reconnect.
    fn camera_refused(&mut self, what: &str, error: &CameraError) {
        let text = format!("{what}: {error}");
        if std::mem::take(&mut self.camera.photo_wanted) {
            // Without its settings the photo would not match the preview.
            self.camera_photo_failed(&text);
        }
        if matches!(error, CameraError::Session(SessionError::Reconnecting)) {
            return;
        }
        if self.camera.error.as_ref() != Some(&text) {
            self.log(LogKind::Rejected, format!("camera: {text}"));
            self.camera.error = Some(text);
        }
        if !refused_for_now(error) {
            self.camera_send();
        }
    }

    /// A live-view frame arrived (`None`: the session is gone).
    pub(super) fn camera_frame(&mut self, frame: Option<LiveViewFrame>) {
        let Some(frame) = frame else {
            self.camera.frames = None;
            return;
        };
        if !self.camera.live_view_on {
            return;
        }
        self.camera.decoding = true;
        let id = self.camera.session_id;
        let events = self.camera_events.clone();
        tokio::task::spawn_blocking(move || {
            // A frame that does not decode is skipped; the next one replaces it.
            let image = decode(&frame.jpeg).ok();
            let _ = events.send(CameraEvent::Frame(id, image));
        });
    }

    pub(super) fn camera_take_photo(&mut self) {
        if self.camera.photo == PhotoStatus::Taking {
            return self.log(LogKind::Warning, "photo: one is already being taken");
        }
        if self.link.session.is_none() {
            return self.camera_photo_failed("not connected");
        }
        if self.camera.dir.is_none() {
            return self.camera_photo_failed("no folder to save in");
        }
        if self.autofocus_running() {
            return self.camera_photo_failed("autofocus is running");
        }
        if self.centring() {
            return self.camera_photo_failed("centring is running");
        }
        self.log(LogKind::Command, "photo");
        self.camera.photo = PhotoStatus::Taking;
        self.camera.photo_wanted = true;
        self.camera_send();
    }

    fn camera_start_photo(&mut self, session: Session) {
        let (Some(telescope), Some(dir)) = (self.link.telescope, self.camera.dir.clone()) else {
            return self.camera_photo_failed("no folder to save in");
        };
        let utc = SystemTime::now();
        let target = self.tracking_target();
        let telemetry = self.telemetry.as_ref();
        let angle = |axis: Option<&starfinder_proto::AxisState>| axis.map(|a| a.angle_deg.into());
        let az = telemetry.and_then(|t| angle(t.az.as_ref()));
        let el = telemetry.and_then(|t| angle(t.el.as_ref()));
        let applied = self.camera.applied.unwrap_or(CameraConfigReply {
            auto_exposure: true,
            ..Default::default()
        });
        let meta = PhotoMeta {
            utc,
            target: target.map(|target| target.name().into()),
            az_el_deg: az.zip(el),
            ra_dec_deg: target.map(|target| ra_dec_deg(target, utc)),
            focus: telemetry.and_then(|t| angle(t.focus.as_ref())),
            auto_exposure: applied.auto_exposure,
            exposure_us: applied.exposure_us,
            gain: applied.gain,
            capture_id: 0, // known once the telescope has answered
            firmware_version: session.state().borrow().hello.firmware_version.clone(),
        };
        let events = self.camera_events.clone();
        tokio::spawn(async move {
            let outcome = take(session, telescope, dir, meta).await;
            let _ = events.send(CameraEvent::Photo(outcome));
        });
    }

    fn camera_photo_failed(&mut self, why: &str) {
        self.log(LogKind::Warning, format!("photo: {why}"));
        self.camera.photo = PhotoStatus::Failed(why.into());
    }
}
