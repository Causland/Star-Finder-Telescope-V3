//! Firmware updates from the Firmware page: the image file is loaded and checked here, and
//! `ground_core::ota::update` runs in a task of its own, its progress carried into the
//! snapshot through a watch channel. One update runs at a time.

use super::{Controller, LogKind};
use ground_core::ota::{self, FirmwareImage, OtaError, OtaProgress};
use ground_core::session::SessionError;
use std::fmt::Write;
use std::path::Path;
use tokio::sync::watch;
use tokio::task::JoinHandle;

/// What the Firmware page shows of a loaded image.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ImageSummary {
    pub version: String,
    pub project: String,
    /// Bytes.
    pub size: usize,
    pub sha256_hex: String,
}

/// Firmware as published.
#[derive(Clone, Debug, Default)]
pub struct FirmwareView {
    /// The path of the last load, as given; empty before any.
    pub path: String,
    pub image: Option<ImageSummary>,
    /// Why the last load failed.
    pub load_error: Option<String>,
    /// The latest update's progress, kept after it ended until the next one starts.
    pub progress: Option<OtaProgress>,
}

impl FirmwareView {
    /// Whether an update is running.
    pub fn updating(&self) -> bool {
        matches!(
            self.progress,
            Some(OtaProgress::Sending { .. } | OtaProgress::Rebooting)
        )
    }
}

/// The controller's firmware state.
#[derive(Default)]
pub(super) struct FirmwareState {
    path: String,
    image: Option<FirmwareImage>,
    load_error: Option<String>,
    /// The running update's progress.
    pub(super) updates: Option<watch::Receiver<OtaProgress>>,
    /// The running update; aborted when the session closes.
    pub(super) task: Option<JoinHandle<()>>,
    pub(super) progress: Option<OtaProgress>,
}

/// Waits for the update's progress to change; `None` once the update is over and its last
/// state was taken. Only polled while there is an update.
pub(super) async fn next_progress(
    updates: &mut Option<watch::Receiver<OtaProgress>>,
) -> Option<OtaProgress> {
    let receiver = updates.as_mut()?;
    match receiver.changed().await {
        Ok(()) => Some(receiver.borrow_and_update().clone()),
        Err(_) => None,
    }
}

fn hex(bytes: &[u8]) -> String {
    bytes.iter().fold(String::new(), |mut text, byte| {
        let _ = write!(text, "{byte:02x}");
        text
    })
}

impl Controller {
    pub(super) fn firmware_view(&self) -> FirmwareView {
        let state = &self.firmware;
        FirmwareView {
            path: state.path.clone(),
            image: state.image.as_ref().map(|image| ImageSummary {
                version: image.version.clone(),
                project: image.project.clone(),
                size: image.bytes.len(),
                sha256_hex: hex(&image.sha256),
            }),
            load_error: state.load_error.clone(),
            progress: state.progress.clone(),
        }
    }

    /// Reads and checks the image at `path`; a failed load drops the image held before.
    pub(super) fn firmware_load(&mut self, path: &Path) {
        self.firmware.path = path.display().to_string();
        match FirmwareImage::load(path) {
            Ok(image) => {
                self.log(
                    LogKind::Info,
                    format!("firmware image {} loaded", image.version),
                );
                self.firmware.image = Some(image);
                self.firmware.load_error = None;
            }
            Err(error) => {
                self.log(LogKind::Warning, format!("firmware image: {error}"));
                self.firmware.image = None;
                self.firmware.load_error = Some(error.to_string());
            }
        }
    }

    pub(super) fn firmware_update(&mut self) {
        let (Some(session), Some(telescope)) = (self.link.session.clone(), self.link.telescope)
        else {
            return self.firmware_refused("not connected");
        };
        if self.firmware.progress.is_some() && self.firmware_running() {
            return self.firmware_refused("an update is already running");
        }
        let Some(path) = self.firmware.image.as_ref().map(|image| image.path.clone()) else {
            return self.firmware_refused("no image loaded");
        };
        // Send the file as it is now, not as it was loaded: a rebuild may have replaced it.
        self.firmware_load(&path);
        let Some(image) = self.firmware.image.clone() else {
            return self.firmware_refused("the image no longer loads");
        };
        self.log(
            LogKind::Command,
            format!("firmware: updating to {}", image.version),
        );
        let (progress, updates) = watch::channel(OtaProgress::Sending {
            sent: 0,
            total: image.bytes.len(),
        });
        self.firmware.progress = Some(progress.borrow().clone());
        self.firmware.updates = Some(updates);
        self.firmware.task = Some(tokio::spawn(async move {
            let _ = ota::update(&session, telescope, &image, progress).await;
        }));
    }

    fn firmware_refused(&mut self, why: &str) {
        self.log(LogKind::Warning, format!("firmware: {why}"));
    }

    /// Whether the last progress taken is still sending or rebooting.
    fn firmware_updating(&self) -> bool {
        matches!(
            self.firmware.progress,
            Some(OtaProgress::Sending { .. } | OtaProgress::Rebooting)
        )
    }

    fn firmware_running(&self) -> bool {
        self.firmware
            .task
            .as_ref()
            .is_some_and(|t| !t.is_finished())
    }

    /// The update's progress changed (`None`: it is over and its last state was taken).
    pub(super) fn firmware_progress(&mut self, progress: Option<OtaProgress>) {
        let Some(progress) = progress else {
            self.firmware.updates = None;
            return;
        };
        match &progress {
            OtaProgress::Done { version } => {
                self.log(LogKind::Info, format!("firmware: running {version}"));
            }
            OtaProgress::Failed(error) => {
                self.log(LogKind::Warning, format!("firmware update failed: {error}"));
            }
            OtaProgress::Sending { .. } | OtaProgress::Rebooting => {}
        }
        self.firmware.progress = Some(progress);
    }

    /// The session is gone: the update holds a clone of it, so it ends here. An outcome the
    /// update published but the controller has not taken yet is kept; an update left
    /// sending or rebooting fails.
    pub(super) fn firmware_session_closed(&mut self) {
        if let Some(task) = self.firmware.task.take() {
            task.abort();
        }
        // The update's last value may not have been taken yet; an outcome already taken is
        // not taken twice.
        if let Some(updates) = self.firmware.updates.take()
            && self.firmware_updating()
        {
            let last = updates.borrow().clone();
            self.firmware_progress(Some(last));
        }
        if self.firmware_updating() {
            let error = OtaError::Session(SessionError::Closed {
                reason: "the session closed".into(),
            });
            self.log(LogKind::Warning, format!("firmware update failed: {error}"));
            self.firmware.progress = Some(OtaProgress::Failed(error));
        }
    }
}
