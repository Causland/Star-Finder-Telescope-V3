//! Rolling trajectory tracker: follows a path by keeping the telescope's trajectory
//! buffer filled a little ahead of the clock.

pub mod path;
pub mod plan;

use starfinder_proto::Mode;

use crate::session::SessionError;

#[derive(Debug, thiserror::Error)]
pub enum TrackError {
    #[error("{0}")]
    Session(#[from] SessionError),
    #[error("invalid tracker config: {0}")]
    Config(String),
    #[error("invalid path: {0}")]
    InvalidPath(String),
    #[error("the path has already ended")]
    PathEnded,
    #[error("a track is already running")]
    AlreadyTracking,
    #[error("the telescope is already running a trajectory")]
    TelescopeInTrajectory,
    #[error("no track is running")]
    NotTracking,
}

/// Why a track finished.
#[derive(Clone, Debug, PartialEq)]
pub enum TrackEnd {
    /// The path ended and the telescope played out its trajectory.
    Completed,
    /// The caller stopped the track.
    Stopped,
    /// The telescope left trajectory mode on its own.
    TelescopeEnded { mode: Mode },
    /// The session to the telescope closed.
    LinkClosed { reason: String },
    /// The tracker gave up.
    Failed(String),
}
