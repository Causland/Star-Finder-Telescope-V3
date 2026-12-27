//! End-to-end checks of centring against `telescope-sim`, whose camera sees a target placed in its
//! sky. The telescope is given a wrong heading, so its go-to misses; the simulator's truth channel
//! gives where the tube really points.

mod common;

use common::{SimOptions, SimProcess, wait_for};
use ephemeris::{Body, Ephemeris, Horizontal, Observer, Target, separation_deg};
use ground_core::camera::live_view;
use ground_core::centre::{CentreError, Centred, Reach, Steer, SteerError, centre};
use ground_core::pointing::model::Orientation;
use ground_core::pointing::{
    AxisOffset, FIRMWARE_DEFAULT_LIMITS, Landing, PointingLimits, SkyPath,
};
use ground_core::session::{Session, SessionConfig, UdpBind};
use ground_core::test_support::local_logs;
use ground_core::tracker::Tracker;
use ground_core::tracker::path::AxisTarget;
use ground_core::tracker::plan::TrackerConfig;
use std::sync::{Arc, Mutex};
use std::time::{Duration, SystemTime};
use tokio::time::sleep;

/// A target that moves as the sky does, from a place reached with short moves.
struct Sky {
    start: SystemTime,
}

impl Ephemeris for Sky {
    fn topocentric(&self, _: Target, utc: SystemTime, _: &Observer) -> Horizontal {
        let s = match utc.duration_since(self.start) {
            Ok(after) => after.as_secs_f64(),
            Err(before) => -before.duration().as_secs_f64(),
        };
        Horizontal {
            az_deg: 50.0 + 0.004 * s,
            el_deg: 40.0 + 0.002 * s,
        }
    }

    fn apparent(&self, target: Target, utc: SystemTime, observer: &Observer) -> Horizontal {
        self.topocentric(target, utc, observer)
    }
}

/// Moves the track as the ground station does.
struct Track {
    session: Session,
    tracker: Tracker,
    sky: SkyPath,
    limits: PointingLimits,
    play: AxisOffset,
    offset: Mutex<AxisOffset>,
}

fn measured(session: &Session) -> AxisTarget {
    let state = session.state();
    let state = state.borrow();
    let telemetry = &state.telemetry.as_ref().unwrap().message;
    AxisTarget {
        az_deg: telemetry.az.unwrap().angle_deg.into(),
        el_deg: telemetry.el.unwrap().angle_deg.into(),
    }
}

impl Steer for Track {
    async fn go(&self, offset: AxisOffset) -> Result<SystemTime, SteerError> {
        let now = SystemTime::now();
        let landing = Landing::plan(
            Arc::new(self.sky.with_nudge(offset)),
            &self.sky,
            [true, true],
            now,
            measured(&self.session),
            self.play,
            &self.limits,
        );
        let landed = landing.landed();
        *self.offset.lock().unwrap() = offset;
        self.tracker
            .replace_path(Arc::new(landing))
            .await
            .map_err(|error| SteerError::Refused(error.to_string()))?;
        Ok(landed)
    }
}

struct Rig {
    sim: Arc<Mutex<SimProcess>>,
    session: Session,
    track: Track,
    eph: Arc<Sky>,
    feed: tokio::task::JoinHandle<()>,
}

const OBSERVER: Observer = Observer {
    lat_deg: 40.0,
    lon_deg: -100.0,
    alt_m: 800.0,
};

impl Rig {
    /// A track of the target with the heading off by `heading_error_deg`, on a simulator with
    /// this `scenario`. The sky holds a round target with this diameter and level.
    async fn start(
        scenario: &str,
        (diameter_deg, level): (f64, f64),
        heading_error_deg: f64,
        play: AxisOffset,
    ) -> Rig {
        let frames = std::net::UdpSocket::bind("127.0.0.1:0").unwrap();
        let (sim, telemetry) = SimProcess::start_with(SimOptions {
            live_view_port: Some(frames.local_addr().unwrap().port()),
            // In focus from the start.
            scenario: Some(format!("[focus]\nstart_deg = 40\n{scenario}")),
            ..SimOptions::default()
        });
        let telescope = sim.command;
        let sim = Arc::new(Mutex::new(sim));
        let eph = Arc::new(Sky {
            start: SystemTime::now(),
        });
        let feed = tokio::spawn({
            let (sim, eph) = (sim.clone(), eph.clone());
            async move {
                loop {
                    let at = eph.topocentric(Body::Moon.into(), SystemTime::now(), &OBSERVER);
                    let line = format!("sky {} {} {diameter_deg} {level}", at.az_deg, at.el_deg);
                    sim.lock().unwrap().command_line(&line);
                    sleep(Duration::from_millis(500)).await;
                }
            }
        });
        let session = Session::connect(SessionConfig {
            telescope,
            telemetry: UdpBind::Socket(telemetry),
            logs: local_logs(),
            live_view: UdpBind::Socket(frames),
            ..SessionConfig::default()
        })
        .await
        .expect("connect to telescope-sim");
        wait_for(&mut session.state(), Duration::from_secs(5), |s| {
            s.telemetry.is_some() && s.time_sync.is_some()
        })
        .await;
        live_view(&session, true, 5.0).await.unwrap();

        let limits = FIRMWARE_DEFAULT_LIMITS;
        let now = SystemTime::now();
        let from = measured(&session);
        // The axes count from where they were at power-on; the base stands level.
        let truth = sim.lock().unwrap().truth().expect("truth");
        let sky = SkyPath::new(
            eph.clone(),
            Body::Moon.into(),
            OBSERVER,
            Orientation {
                base_heading_deg: truth.tube_az_deg - from.az_deg + heading_error_deg,
                base_pitch_deg: 0.0,
                base_roll_deg: 0.0,
                el_offset_deg: truth.tube_el_deg - from.el_deg,
            },
            AxisOffset::default(),
            now,
            from.az_deg,
            None,
        );
        let landing = Landing::plan(
            Arc::new(sky.clone()),
            &sky,
            [true, true],
            now,
            from,
            play,
            &limits,
        );
        let landed = landing.landed();
        let tracker = session
            .track(Arc::new(landing), TrackerConfig::default())
            .await
            .expect("track");
        sleep(landed.duration_since(SystemTime::now()).unwrap_or_default()).await;
        let track = Track {
            session: session.clone(),
            tracker,
            sky,
            limits,
            play,
            offset: Mutex::default(),
        };
        Rig {
            sim,
            session,
            track,
            eph,
            feed,
        }
    }

    async fn centre(&self) -> Result<Centred, CentreError> {
        let started = SystemTime::now();
        let result = centre(&self.session, &self.track, &REACH, |progress| {
            println!(
                "{:.1} s: {progress:?}",
                started.elapsed().unwrap().as_secs_f64()
            );
        })
        .await;
        println!(
            "{:.1} s: {result:?}",
            started.elapsed().unwrap().as_secs_f64()
        );
        result
    }

    /// How far off the target the tube points with the axes on their setpoints: they rest anywhere
    /// within their hold band.
    fn off_deg(&self) -> f64 {
        let truth = self.sim.lock().unwrap().truth().expect("truth");
        let at = self
            .eph
            .topocentric(Body::Moon.into(), SystemTime::now(), &OBSERVER);
        let state = self.session.state();
        let state = state.borrow();
        let telemetry = &state.telemetry.as_ref().unwrap().message;
        let short = |axis: Option<starfinder_proto::AxisState>| {
            let axis = axis.unwrap();
            f64::from(axis.setpoint_deg.unwrap() - axis.angle_deg)
        };
        let planned = Horizontal {
            az_deg: truth.tube_az_deg + short(telemetry.az),
            el_deg: truth.tube_el_deg + short(telemetry.el),
        };
        separation_deg(planned, at)
    }

    async fn expect_centred(self, width_deg: f64) {
        let before = self.off_deg();
        let centred = self.centre().await.expect("centred");
        // The truth and the telemetry are not of the same instant: the middle of several counts.
        let mut offs = Vec::new();
        for _ in 0..9 {
            sleep(Duration::from_millis(200)).await;
            offs.push(self.off_deg());
        }
        offs.sort_by(f64::total_cmp);
        let after = offs[offs.len() / 2];
        println!("off by {before:.3}° before, {after:.3}° after");
        assert!(after <= 0.1, "{after}");
        assert!(
            (centred.picture_width_deg / width_deg - 1.0).abs() < 0.25,
            "{centred:?}"
        );
        assert_eq!(*self.track.offset.lock().unwrap(), centred.offset);
        self.close().await;
    }

    async fn close(self) {
        self.feed.abort();
        let _ = self.track.tracker.stop().await;
        self.session.close().await;
    }
}

const REACH: Reach = Reach {
    target_el_deg: 40.0,
    allowed_deg: 10.0..=80.0,
};
const MOON: (f64, f64) = (0.52, 200.0);
const NO_PLAY: AxisOffset = AxisOffset {
    az_deg: 0.0,
    el_deg: 0.0,
};

#[tokio::test(flavor = "multi_thread")]
async fn centres_the_moon_in_a_mirrored_picture() {
    let rig = Rig::start("", MOON, 0.8, NO_PLAY).await;
    rig.expect_centred(2.4).await;
}

/// The heading is off by more than the picture holds, so this also searches.
#[tokio::test(flavor = "multi_thread")]
async fn searches_for_a_planet_with_a_turned_camera_and_noise() {
    let rig = Rig::start(
        "[camera]\npicture_rotation_deg = 125\nmirrored = false\nnoise_levels = 4\n",
        (0.01, 3000.0),
        -3.0,
        NO_PLAY,
    )
    .await;
    rig.expect_centred(2.4).await;
}

#[tokio::test(flavor = "multi_thread")]
async fn centres_through_a_stronger_eyepiece_with_play_in_the_gears() {
    let rig = Rig::start(
        "[camera]\npicture_width_deg = 0.8\npicture_rotation_deg = -20\n\
         [az]\nbacklash_deg = 0.3\n[el]\nbacklash_deg = 0.3\n",
        MOON,
        0.4,
        AxisOffset {
            az_deg: 0.3,
            el_deg: 0.3,
        },
    )
    .await;
    rig.expect_centred(0.8).await;
}

/// The target fades during the run: a cloud. The track goes back to its path.
#[tokio::test(flavor = "multi_thread")]
async fn a_target_that_vanishes_is_not_a_success() {
    let rig = Rig::start("", MOON, 0.8, NO_PLAY).await;
    let result = centre(&rig.session, &rig.track, &REACH, |progress| {
        if matches!(progress, ground_core::centre::Progress::Learning) {
            rig.feed.abort();
            rig.sim.lock().unwrap().command_line("sky");
        }
    })
    .await;
    assert!(matches!(result, Err(CentreError::Lost)), "{result:?}");
    assert_eq!(*rig.track.offset.lock().unwrap(), NO_PLAY);
    rig.close().await;
}

/// A reflection: it goes wherever the tube points.
#[tokio::test(flavor = "multi_thread")]
async fn something_that_does_not_move_is_not_the_sky() {
    let mut rig = Rig::start("", MOON, 0.8, NO_PLAY).await;
    rig.feed.abort();
    rig.feed = tokio::spawn({
        let sim = rig.sim.clone();
        async move {
            loop {
                let truth = sim.lock().unwrap().truth().expect("truth");
                let line = format!("sky {} {} 0.3 200", truth.tube_az_deg, truth.tube_el_deg);
                sim.lock().unwrap().command_line(&line);
                sleep(Duration::from_millis(50)).await;
            }
        }
    });
    let result = rig.centre().await;
    assert!(matches!(result, Err(CentreError::NotTheSky)), "{result:?}");
    assert_eq!(*rig.track.offset.lock().unwrap(), NO_PLAY);
    rig.close().await;
}
