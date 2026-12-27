//! Runs centring on the telescope.

use super::Shift;
use super::map::{CameraMap, Look};
use super::search::places;
use super::spot::{Spot, spot};
use crate::camera::live_view::LiveViewFrame;
use crate::pointing::AxisOffset;
use crate::session::{Session, SessionState};
use starfinder_proto::AxisState;
use std::future::Future;
use std::ops::RangeInclusive;
use std::time::{Duration, SystemTime};
use tokio::sync::watch;
use tokio::time::timeout;

/// How long to wait for a live-view frame.
const FRAME_TIMEOUT: Duration = Duration::from_secs(5);
/// The axes rest for this long before a look: landings end by calculation, not by measurement.
const REST: Duration = Duration::from_secs(1);
/// Frames left out before a look: one may have been on its way and one being exposed.
const SKIPPED_FRAMES: usize = 2;
/// Frames of one look; the target must be in most of them.
const LOOK_FRAMES: usize = 3;
/// A look counts when the axes moved less than this against their setpoints from its first half to
/// its second, in degrees.
const STEADY_DEG: f64 = 0.05;
/// Looks to take for a steady one.
const LOOK_TRIES: u32 = 4;
/// The small moves that show how the camera sits, in degrees on the sky.
const PROBE_DEG: f64 = 0.2;
/// What a target cut by the picture's edge counts in the fit.
const CUT_WEIGHT: f64 = 0.1;
/// Picture widths that a telescope's camera can have, in degrees on the sky. A bright pixel or a
/// reflection that stays in place looks like an endless picture.
const PICTURE_WIDTHS_DEG: RangeInclusive<f64> = 0.15..=8.0;
/// The probes must agree with one camera to this part of what the target moved.
const PROBE_MISFIT: f64 = 0.35;
/// Centred when a look asks for a smaller move than this, in degrees on the sky.
pub const CENTRED_DEG: f64 = 0.05;
/// Moves toward the middle before giving up.
const APPROACHES: u32 = 6;

/// How far the run is, for display.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Progress {
    /// Looking for the target: `looked` of `places` places so far.
    Searching { looked: usize, places: usize },
    /// Making small moves to see how the camera sits.
    Learning,
    /// The target is this far from the middle, in degrees.
    Approaching { off_deg: f64 },
}

/// The target is in the middle of the picture.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Centred {
    /// What was added to the path the run started on.
    pub offset: AxisOffset,
    /// How much of the sky the picture's width covers, in degrees, as measured.
    pub picture_width_deg: f64,
}

/// The target's elevation in the sky, and the elevations the telescope may point at. The
/// elevation axis's own angle is no measure of either: it counts from where the axis was at power-on.
#[derive(Clone, Debug, PartialEq)]
pub struct Reach {
    pub target_el_deg: f64,
    pub allowed_deg: RangeInclusive<f64>,
}

#[derive(Debug, thiserror::Error)]
pub enum SteerError {
    #[error("the move was refused: {0}")]
    Refused(String),
    #[error("the track ended")]
    Ended,
}

/// Moves a running track off its path.
pub trait Steer {
    /// Follows the path the run started on plus `offset`, and returns when the axes should rest
    /// on it.
    fn go(&self, offset: AxisOffset)
    -> impl Future<Output = Result<SystemTime, SteerError>> + Send;
}

#[derive(Debug, thiserror::Error)]
pub enum CentreError {
    #[error("nothing bright in the picture at any of {looked} places")]
    NotFound { looked: usize },
    #[error("the target left the picture")]
    Lost,
    #[error("what the camera sees does not move with the telescope")]
    NotTheSky,
    #[error("the target did not come to rest in the middle")]
    NotReached,
    #[error("no live-view frames arrive")]
    NoFrames,
    #[error("no axis angles arrive")]
    NoAngles,
    #[error("{0}")]
    Steer(#[from] SteerError),
    #[error("the link closed")]
    Closed,
}

/// Brings the target of the running track to the middle of the picture. Live view must be on and
/// the track must follow its target. When it fails, the track goes back to where it was.
///
/// Dropping the future sends nothing more and leaves the track where it is.
pub async fn centre(
    session: &Session,
    steer: &impl Steer,
    reach: &Reach,
    progress: impl Fn(Progress) + Send,
) -> Result<Centred, CentreError> {
    let mut run = Run {
        steer,
        reach,
        state: session.state(),
        frames: session.live_view_frames(),
        at: Shift::default(),
    };
    let result = run.centre(progress).await;
    let moved = run.at != Shift::default();
    let going = !matches!(
        result,
        Ok(_) | Err(CentreError::Closed | CentreError::Steer(SteerError::Ended))
    );
    if moved && going {
        // The reason for the failure matters more than one of this move.
        let _ = steer.go(AxisOffset::default()).await;
    }
    result
}

struct Run<'a, S> {
    steer: &'a S,
    reach: &'a Reach,
    state: watch::Receiver<SessionState>,
    frames: watch::Receiver<Option<LiveViewFrame>>,
    /// The shift the track follows now.
    at: Shift,
}

impl<S: Steer> Run<'_, S> {
    async fn centre(&mut self, progress: impl Fn(Progress) + Send) -> Result<Centred, CentreError> {
        let first = self.search(&progress).await?;
        progress(Progress::Learning);
        let mut looks = vec![first];
        let across = self.probe(first, |d| (d, 0.0)).await?;
        looks.push(across);
        looks.push(self.probe(across, |d| (0.0, d)).await?);

        let mut last = looks[2];
        for _ in 0..APPROACHES {
            let map = CameraMap::fit(&looks).ok_or(CentreError::NotTheSky)?;
            let width_deg = 1.0 / map.scale();
            if !PICTURE_WIDTHS_DEG.contains(&width_deg)
                || map.residual * width_deg > PROBE_MISFIT * PROBE_DEG
            {
                return Err(CentreError::NotTheSky);
            }
            let goal = map.centring(&last);
            let off_deg = (goal.across - self.at.across).hypot(goal.up - self.at.up);
            progress(Progress::Approaching { off_deg });
            // The probes are not near the middle, where an error of the map does not count.
            if looks.len() > 3 && off_deg <= CENTRED_DEG {
                return Ok(Centred {
                    offset: self.axis_offset(self.at),
                    picture_width_deg: width_deg,
                });
            }
            self.go(goal).await?;
            last = self.look().await?.ok_or(CentreError::Lost)?;
            looks.push(last);
        }
        Err(CentreError::NotReached)
    }

    /// Goes from place to place until the target is in the picture.
    async fn search(&mut self, progress: &impl Fn(Progress)) -> Result<Look, CentreError> {
        let places = places(self.reach.target_el_deg);
        let mut looked = 0;
        for (i, &place) in places.iter().enumerate() {
            progress(Progress::Searching {
                looked: i,
                places: places.len(),
            });
            if i > 0 {
                match self.go(place).await {
                    Ok(()) => {}
                    Err(CentreError::Steer(SteerError::Refused(_))) => continue,
                    Err(error) => return Err(error),
                }
            }
            looked += 1;
            if let Some(look) = self.look().await? {
                return Ok(look);
            }
        }
        Err(CentreError::NotFound { looked })
    }

    /// A look a small move away from `from`: the other way if the target left the picture.
    async fn probe(
        &mut self,
        from: Look,
        step: impl Fn(f64) -> (f64, f64),
    ) -> Result<Look, CentreError> {
        let base = self.at;
        let mut lost = CentreError::Lost;
        for deg in [PROBE_DEG, -PROBE_DEG] {
            let (across, up) = step(deg);
            let place = Shift {
                across: base.across + across,
                up: base.up + up,
            };
            match self.go(place).await {
                Ok(()) => {}
                Err(CentreError::Steer(SteerError::Refused(reason))) => {
                    lost = SteerError::Refused(reason).into();
                    continue;
                }
                Err(error) => return Err(error),
            }
            // Cut by the edge after being whole: the other way shows it better.
            match self.look().await? {
                Some(look) if look.weight >= from.weight || deg < 0.0 => return Ok(look),
                _ => {}
            }
        }
        Err(lost)
    }

    /// Degrees across the sky for each degree of the azimuth axis. The target climbs or sinks by a
    /// degree at most while a run lasts, which changes this by a few parts in a hundred.
    fn across_per_az(&self) -> f64 {
        self.reach.target_el_deg.to_radians().cos()
    }

    fn axis_offset(&self, shift: Shift) -> AxisOffset {
        AxisOffset {
            az_deg: shift.across / self.across_per_az(),
            el_deg: shift.up,
        }
    }

    /// Goes to `shift` and waits until the axes rest there.
    async fn go(&mut self, shift: Shift) -> Result<(), CentreError> {
        let el_deg = self.reach.target_el_deg + shift.up;
        if !self.reach.allowed_deg.contains(&el_deg) {
            let text = format!("elevation {el_deg:.1}° is out of the telescope's reach");
            return Err(SteerError::Refused(text).into());
        }
        let landed = self.steer.go(self.axis_offset(shift)).await?;
        self.at = shift;
        let wait = landed.duration_since(SystemTime::now()).unwrap_or_default();
        tokio::time::sleep(wait + REST).await;
        Ok(())
    }

    /// How far az and el are from their setpoints, in axis degrees.
    fn axes(&self) -> Result<AxisOffset, CentreError> {
        let state = self.state.borrow();
        let telemetry = state.telemetry.as_ref().map(|t| &t.message);
        let read = |axis: Option<AxisState>| {
            let axis = axis?;
            Some(f64::from(axis.angle_deg) - f64::from(axis.setpoint_deg?))
        };
        let axes = telemetry.and_then(|t| read(t.az).zip(read(t.el)));
        let (az_deg, el_deg) = axes.ok_or(CentreError::NoAngles)?;
        Ok(AxisOffset { az_deg, el_deg })
    }

    /// Where the target is, from frames exposed after now; `None` if it is not in the picture.
    ///
    /// The shift of the look is where the axes were, not where they were sent: they may rest
    /// anywhere within their hold band.
    async fn look(&mut self) -> Result<Option<Look>, CentreError> {
        let mut latest = None;
        for _ in 0..LOOK_TRIES {
            // Read from before the frames left out: a step of an axis just before the first frame
            // that counts would else pair a picture from before it with the angle after it.
            let mut axes = vec![self.axes()?];
            self.frames.mark_unchanged();
            for _ in 0..SKIPPED_FRAMES {
                self.next_frame(&mut axes).await?;
            }
            let mut spots: Vec<Spot> = Vec::with_capacity(LOOK_FRAMES);
            for _ in 0..LOOK_FRAMES {
                let frame = self.next_frame(&mut axes).await?;
                // A frame that does not decode counts as one without the target.
                if let Ok(Ok(Some(spot))) =
                    tokio::task::spawn_blocking(move || spot(&frame.jpeg)).await
                {
                    spots.push(spot);
                }
            }
            if spots.len() <= LOOK_FRAMES / 2 {
                return Ok(None);
            }
            let middle = |of: fn(&Spot) -> f64| {
                let mut values: Vec<f64> = spots.iter().map(of).collect();
                values.sort_by(f64::total_cmp);
                (values[(values.len() - 1) / 2] + values[values.len() / 2]) / 2.0
            };
            let whole = spots.iter().all(|spot| spot.whole);
            let short = mean(&axes);
            latest = Some(Look {
                at: Shift {
                    across: self.at.across + short.az_deg * self.across_per_az(),
                    up: self.at.up + short.el_deg,
                },
                x: middle(|spot| spot.x),
                y: middle(|spot| spot.y),
                weight: if whole { 1.0 } else { CUT_WEIGHT },
            });
            let (before, after) = axes.split_at(axes.len() / 2);
            let (before, after) = (mean(before), mean(after));
            let moved = (after.az_deg - before.az_deg)
                .abs()
                .max((after.el_deg - before.el_deg).abs());
            if moved <= STEADY_DEG {
                break;
            }
        }
        Ok(latest)
    }

    /// The next frame; the axes read until it came are added to `axes`.
    async fn next_frame(
        &mut self,
        axes: &mut Vec<AxisOffset>,
    ) -> Result<LiveViewFrame, CentreError> {
        timeout(FRAME_TIMEOUT, async {
            loop {
                tokio::select! {
                    changed = self.frames.changed() => {
                        changed.map_err(|_| CentreError::Closed)?;
                        if let Some(frame) = self.frames.borrow_and_update().clone() {
                            return Ok(frame);
                        }
                    }
                    changed = self.state.changed() => {
                        changed.map_err(|_| CentreError::Closed)?;
                        self.state.mark_unchanged();
                        axes.push(self.axes()?);
                    }
                }
            }
        })
        .await
        .map_err(|_| CentreError::NoFrames)?
    }
}

/// The mean of `values`, which is not empty: a single angle is off by some hundredths of a degree.
fn mean(values: &[AxisOffset]) -> AxisOffset {
    let n = values.len().max(1) as f64;
    AxisOffset {
        az_deg: values.iter().map(|v| v.az_deg).sum::<f64>() / n,
        el_deg: values.iter().map(|v| v.el_deg).sum::<f64>() / n,
    }
}
