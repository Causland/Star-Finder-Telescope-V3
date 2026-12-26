//! Acceptance checks of Orient, go-to, sync and tracking against a geared `telescope-sim`:
//! gear ratio 6 on az and el (sim mount and firmware config), a 0.4° hold band, a tilted base
//! and the scenario's declination set to our WMM value at the sim's location and date.
//!
//! "Planned pointing" is where the tube would point with the axes on their setpoints: the
//! truth's tube az/el, corrected per axis by (setpoint − measured). The setpoint is taken from
//! the telemetry sample nearest the truth's time; the measured angle is the truth's servo shaft
//! angle at that instant over the gear ratio, less the fixed offset between that and the
//! firmware's axis angle (calibrated with the mount still), so a catch-up burst between telemetry
//! samples does not show as a pointing error. The firmware cannot see gear play, and neither does
//! the shaft: planned pointing includes the error that the play causes.

mod common;

use common::{SimOptions, SimProcess, SimTruth, wait_for};
use ephemeris::{Body, Ephemeris, Horizontal, Meeus, Observer, Target, separation_deg};
use ground_core::pointing::{
    AxisOffset, ELEVATION_MARGIN_DEG, FIRMWARE_DEFAULT_LIMITS, Landing, OrientConfig, Oriented,
    PLAN_WINDOW, Sides, SkyPath, check_plan, declination_deg, fetch_limits, orient, plan_end,
    settled_axes, sync_offset,
};
use ground_core::session::{Session, SessionConfig, UdpBind};
use ground_core::test_support::{local_live_view, local_logs};
use ground_core::tracker::path::{AxisTarget, Path};
use ground_core::tracker::plan::TrackerConfig;
use ground_core::tracker::{TrackEnd, Tracker};
use prost::Message;
use starfinder_proto::{AxisConfig, Config, ConfigGet, Mode, request, response};
use std::collections::VecDeque;
use std::sync::{Arc, Mutex};
use std::time::{Duration, SystemTime};
use tokio::time::{Instant, sleep, timeout};

/// Serializes Orient across the tests in this binary (see `Rig::orient`).
static ORIENT: tokio::sync::Mutex<()> = tokio::sync::Mutex::const_new(());

/// Servo shaft turns per axis turn, on az and el, in the sim's mount and the firmware config.
const GEAR_RATIO: f64 = 6.0;
/// The firmware's hold band and settle tolerance on az and el, in axis degrees.
const HOLD_BAND_DEG: f64 = 0.4;

/// How the sim's base stands.
const BASE_HEADING_DEG: f64 = 37.0;
const BASE_PITCH_DEG: f64 = 1.5;
const BASE_ROLL_DEG: f64 = -1.0;

/// The sim's GPS locations, tried in turn until one has enough targets up: the sim's default
/// first, then three others spread in longitude (latitude, longitude in degrees, east positive).
const LOCATIONS: [(f64, f64); 4] = [(40.0, -100.0), (35.0, 20.0), (-30.0, 140.0), (20.0, -160.0)];
const ALT_M: f64 = 800.0;

/// Highest target elevation used: the elevation axis's high limit switch sits at a true axis
/// angle of 82°, the base's tilt adds up to about 2°, and the following band 0.5°.
const MAX_TARGET_EL_DEG: f64 = 78.0;
/// A target must stay reachable (and below `MAX_TARGET_EL_DEG`) this long from the test's start.
const STAY_UP: Duration = Duration::from_secs(15 * 60);

/// Criterion 1: planned pointing after Orient.
const ORIENT_TOLERANCE_DEG: f64 = 2.0;
/// Criterion 2: planned pointing on another target after a sync.
const SYNC_TOLERANCE_DEG: f64 = 0.5;
/// Criterion 3's following band, per axis: the hold band plus a small margin for the tick an
/// axis overshoots by when it catches up (seen: up to 0.38°).
const FOLLOW_AXIS_MAX_DEG: f64 = HOLD_BAND_DEG + 0.05;
/// Criterion 3's following band, both axes combined (seen: up to 0.45°). Truth must stay within
/// `SYNC_TOLERANCE_DEG` plus this.
const FOLLOW_MAX_DEG: f64 = 0.6;
/// Centring on the sync target ends when the 5 s average truth error is below this.
const CENTRED_DEG: f64 = 0.1;
/// The window averaged while centring, and synced from.
const CENTRE_WINDOW: Duration = Duration::from_secs(5);
/// Most centring rounds. Where an axis holds within its band after a nudge is random, so a
/// round may miss `CENTRED_DEG` however good the nudge; at half gain the nudge settles over a
/// few rounds rather than chasing each landing.
const CENTRE_ROUNDS: u32 = 30;
/// Share of each round's measured error added to the nudge. Below 1 so one landing's random
/// offset inside the hold band moves the nudge by only part of it.
const CENTRE_GAIN: f64 = 0.5;
/// Band passed to `settled_axes` when syncing: every measured angle in the window within this of
/// its setpoint. The hold band, plus the overshoot of a catch-up burst.
const SETTLED_BAND_DEG: f64 = 0.6;

/// How far past a nudge the axes step out and back, per axis: twice the hold band.
const DETOUR_DEG: f64 = 2.0 * HOLD_BAND_DEG;
/// The wait after the step out: the axes move 0.8° in well under a second.
const DETOUR_WAIT: Duration = Duration::from_secs(2);
/// The wait after the step back, before the next window. Short, as the axis holds from where it
/// landed and falls behind a target moving across the sky until it is a band behind.
const LAND_WAIT: Duration = Duration::from_millis(1500);

/// The sides of a target that [`Rig::approach_errors`] comes from.
const APPROACH_SIDES: [f64; 2] = [1.0, -1.0];

/// The axes count as on the path once both stay within this of it for `ON_PATH_FOR`.
const ON_PATH_DEG: f64 = 1.0;
const ON_PATH_FOR: Duration = Duration::from_secs(3);
/// The slew to a target, from Hold to on the path, must take less than this.
const SLEW_TIMEOUT: Duration = Duration::from_secs(90);

/// The telescope's settle timeout after the last trajectory point.
const SETTLE: Duration = Duration::from_secs(5);

/// The gear play in the sim's mount.
#[derive(Clone, Copy, Debug)]
struct GearPlay {
    /// Total free play of the az and el gears, in axis degrees.
    deg: f64,
    /// The sim's `gear_load` on elevation. Gravity does not load azimuth.
    el_load: &'static str,
}

impl GearPlay {
    const NONE: GearPlay = GearPlay {
        deg: 0.0,
        el_load: "none",
    };
}

/// A GPS location with the targets reachable there now, best first.
struct Site {
    observer: Observer,
    bodies: Vec<Target>,
}

/// `deg` in (-180, 180].
fn wrap_180(deg: f64) -> f64 {
    180.0 - (180.0 - deg).rem_euclid(360.0)
}

/// `deg` in [0, 360).
fn wrap_360(deg: f64) -> f64 {
    deg.rem_euclid(360.0)
}

/// The bodies above the firmware's default reach and below `MAX_TARGET_EL_DEG` from `at` for
/// `STAY_UP`: the Moon first if it is one, then the others highest first.
fn reachable(eph: &dyn Ephemeris, observer: &Observer, at: SystemTime) -> Vec<Target> {
    let limits = FIRMWARE_DEFAULT_LIMITS;
    let mut bodies: Vec<(Target, f64)> = Body::ALL
        .into_iter()
        .map(Target::Body)
        .filter(|&target| {
            plan_end(eph, target, observer, at, &limits).is_none_or(|end| end > at + STAY_UP)
        })
        .filter(|&target| {
            (0..=STAY_UP.as_secs() / 60).all(|minute| {
                let t = at + Duration::from_secs(minute * 60);
                eph.apparent(target, t, observer).el_deg <= MAX_TARGET_EL_DEG
            })
        })
        .map(|target| (target, eph.apparent(target, at, observer).el_deg))
        .collect();
    bodies.sort_by(|a, b| {
        (b.0 == Target::Body(Body::Moon))
            .cmp(&(a.0 == Target::Body(Body::Moon)))
            .then(b.1.total_cmp(&a.1))
    });
    bodies.into_iter().map(|(target, _)| target).collect()
}

/// The first of `LOCATIONS` with at least `need` reachable targets now. Never skips: panics if
/// there is none.
fn choose_site(eph: &dyn Ephemeris, need: usize) -> Site {
    let now = SystemTime::now();
    for (lat_deg, lon_deg) in LOCATIONS {
        let observer = Observer {
            lat_deg,
            lon_deg,
            alt_m: ALT_M,
        };
        let bodies = reachable(eph, &observer, now);
        let names: Vec<_> = bodies.iter().map(Target::name).collect();
        println!("site {lat_deg}°, {lon_deg}°: reachable {names:?}");
        if bodies.len() >= need {
            return Site { observer, bodies };
        }
    }
    panic!("no location in {LOCATIONS:?} has {need} reachable targets now");
}

/// The geared scenario at `observer`, with `play` in the gears and the declination our model gives there today.
fn scenario(observer: &Observer, play: GearPlay) -> String {
    let declination = declination_deg(
        observer.lat_deg,
        observer.lon_deg,
        observer.alt_m,
        SystemTime::now(),
    );
    format!(
        "[az]\ngear_ratio = {GEAR_RATIO}\nbacklash_deg = {}\n\
         [el]\ngear_ratio = {GEAR_RATIO}\nbacklash_deg = {}\ngear_load = {}\n\
         [imu]\nbase_heading_deg = {BASE_HEADING_DEG}\nbase_pitch_deg = {BASE_PITCH_DEG}\n\
         base_roll_deg = {BASE_ROLL_DEG}\ndeclination_deg = {declination}\n\
         [gps]\nlat_deg = {}\nlon_deg = {}\nalt_m = {}\n",
        play.deg, play.deg, play.el_load, observer.lat_deg, observer.lon_deg, observer.alt_m
    )
}

fn geared_axis() -> AxisConfig {
    AxisConfig {
        gear_ratio: Some(GEAR_RATIO),
        hold_band_deg: Some(HOLD_BAND_DEG),
        settle_tolerance_deg: Some(HOLD_BAND_DEG),
        ..AxisConfig::default()
    }
}

/// The firmware config stored in the sim's settings file: what `ConfigSave` writes.
fn settings() -> Vec<u8> {
    Config {
        az: Some(geared_axis()),
        el: Some(geared_axis()),
        ..Config::default()
    }
    .encode_to_vec()
}

/// One telemetry sample as recorded.
#[derive(Clone, Copy, Debug)]
struct Tel {
    t_us: u64,
    utc: SystemTime,
    mode: Mode,
    measured: AxisTarget,
    setpoint: Option<AxisTarget>,
}

/// One truth sample with what it is compared with.
#[derive(Clone, Copy, Debug)]
struct Pointing {
    utc: SystemTime,
    /// The target's apparent place.
    target: Horizontal,
    /// Where the tube points.
    truth: Horizontal,
    /// Where the tube would point with the axes on their setpoints.
    planned: Horizontal,
    /// Setpoint − measured, per axis.
    follow: AxisOffset,
}

/// Figures over a run of samples.
#[allow(dead_code)] // Read through `Debug`, in the test log.
#[derive(Debug)]
struct Stats {
    samples: usize,
    planned_max_deg: f64,
    planned_mean_deg: f64,
    truth_max_deg: f64,
    /// Largest |setpoint − measured| on az, on el, and combined.
    follow_az_max_deg: f64,
    follow_el_max_deg: f64,
    follow_max_deg: f64,
}

impl Stats {
    fn of(samples: &[Pointing]) -> Stats {
        let planned: Vec<f64> = samples
            .iter()
            .map(|p| separation_deg(p.planned, p.target))
            .collect();
        let max = |it: &mut dyn Iterator<Item = f64>| it.fold(0.0, f64::max);
        Stats {
            samples: samples.len(),
            planned_max_deg: max(&mut planned.iter().copied()),
            planned_mean_deg: planned.iter().sum::<f64>() / planned.len() as f64,
            truth_max_deg: max(&mut samples.iter().map(|p| separation_deg(p.truth, p.target))),
            follow_az_max_deg: max(&mut samples.iter().map(|p| p.follow.az_deg.abs())),
            follow_el_max_deg: max(&mut samples.iter().map(|p| p.follow.el_deg.abs())),
            follow_max_deg: max(&mut samples
                .iter()
                .map(|p| p.follow.az_deg.hypot(p.follow.el_deg))),
        }
    }
}

/// A geared sim, a session to it, and the recordings the checks need.
struct Rig {
    sim: SimProcess,
    session: Session,
    site: Site,
    eph: Arc<dyn Ephemeris>,
    telemetry: Arc<Mutex<VecDeque<Tel>>>,
    recorder: tokio::task::JoinHandle<()>,
    play: GearPlay,
    /// The gear play as the user entered it, for moves that land from the side the target moves
    /// to, as the ground station makes them; `None` for moves straight to the path.
    same_side: Option<AxisOffset>,
    /// The sides at the sync.
    synced: Option<Sides>,
    /// Truth shaft angle over the gear ratio − firmware axis angle, per axis.
    axis_offset: AxisOffset,
    started: Instant,
}

impl Drop for Rig {
    fn drop(&mut self) {
        self.recorder.abort();
    }
}

impl Rig {
    /// [`Rig::start_with`] with no gear play, and moves as the ground station makes them.
    async fn start(need: usize) -> Rig {
        let mut rig = Rig::start_with(need, GearPlay::NONE).await;
        rig.same_side = Some(AxisOffset::default());
        rig
    }

    /// Starts the geared sim at a location with at least `need` targets reachable, connects,
    /// waits for the GPS fix, and checks the stored config took effect.
    async fn start_with(need: usize, play: GearPlay) -> Rig {
        let started = Instant::now();
        let eph: Arc<dyn Ephemeris> = Arc::new(Meeus);
        let site = choose_site(eph.as_ref(), need);
        let (sim, telemetry) = SimProcess::start_with(SimOptions {
            scenario: Some(scenario(&site.observer, play)),
            telemetry_port: None,
            log_port: None,
            live_view_port: None,
            settings: Some(settings()),
        });
        let session = Session::connect(SessionConfig {
            telescope: sim.command,
            telemetry: UdpBind::Socket(telemetry),
            logs: local_logs(),
            live_view: local_live_view(),
            ..SessionConfig::default()
        })
        .await
        .expect("connect to telescope-sim");

        let reply = session
            .request(request::Command::ConfigGet(ConfigGet {}))
            .await
            .unwrap();
        let Some(response::Result::ConfigGet(reply)) = reply.result else {
            panic!("ConfigGet: {reply:?}");
        };
        let config = reply.config.expect("a config");
        for (name, axis) in [("az", &config.az), ("el", &config.el)] {
            let axis = axis.as_ref().expect("an axis config");
            assert_eq!(axis.gear_ratio, Some(GEAR_RATIO), "{name}");
            assert_eq!(axis.hold_band_deg, Some(HOLD_BAND_DEG), "{name}");
            assert_eq!(axis.settle_tolerance_deg, Some(HOLD_BAND_DEG), "{name}");
        }

        let telemetry = Arc::new(Mutex::new(VecDeque::new()));
        let recorder = tokio::spawn(record(session.clone(), telemetry.clone()));
        wait_for(&mut session.state(), Duration::from_secs(20), |s| {
            s.telemetry
                .as_ref()
                .is_some_and(|t| t.message.gps.is_some())
        })
        .await;
        Rig {
            sim,
            session,
            site,
            eph,
            telemetry,
            recorder,
            play,
            same_side: None,
            synced: None,
            axis_offset: AxisOffset::default(),
            started,
        }
    }

    fn elapsed(&self) -> String {
        format!("{:.1} s", self.started.elapsed().as_secs_f64())
    }

    /// Runs Orient and calibrates the truth-to-firmware axis offset with the mount still.
    ///
    /// Orient runs one test at a time. The spin is the only phase that checks the axes'
    /// epochs, and the firmware bumps an epoch when two pulse samples are more than 200 ms
    /// apart, so a sim descheduled while four tests spin at once fails the run. Tracking
    /// phases still overlap.
    async fn orient(&mut self) -> Oriented {
        let oriented = {
            let _one_at_a_time = ORIENT.lock().await;
            orient(&self.session, OrientConfig::default(), |_| {})
                .await
                .expect("orient")
        };
        let o = oriented.orientation;
        println!(
            "[{}] oriented: heading {:.3}° (sim {BASE_HEADING_DEG}°), pitch {:.3}° \
             (sim {BASE_PITCH_DEG}°), roll {:.3}° (sim {BASE_ROLL_DEG}°), el offset {:.3}°, \
             declination {:.3}°, fit residual {:.3} µT",
            self.elapsed(),
            o.base_heading_deg,
            o.base_pitch_deg,
            o.base_roll_deg,
            o.el_offset_deg,
            oriented.declination_deg,
            oriented.fit.residual_ut
        );
        self.axis_offset = self.calibrate().await;
        oriented
    }

    /// Truth shaft angle over the gear ratio − firmware axis angle, averaged over 1 s in Hold.
    async fn calibrate(&self) -> AxisOffset {
        wait_for(&mut self.session.state(), Duration::from_secs(5), |s| {
            s.telemetry
                .as_ref()
                .is_some_and(|t| t.message.mode() == Mode::Hold)
        })
        .await;
        let mut offsets = Vec::new();
        for _ in 0..10 {
            sleep(Duration::from_millis(100)).await;
            let truth = self.sim.truth().expect("truth datagrams");
            let waiting = Instant::now();
            let tel = loop {
                if let Some(tel) = self.nearest(truth.t_us) {
                    break tel;
                }
                assert!(
                    waiting.elapsed() < Duration::from_secs(1),
                    "no telemetry near the truth {truth:?}; latest {:?}",
                    self.latest()
                );
                sleep(Duration::from_millis(10)).await;
            };
            offsets.push(AxisOffset {
                az_deg: truth.az_shaft_deg / GEAR_RATIO - tel.measured.az_deg,
                el_deg: truth.el_shaft_deg / GEAR_RATIO - tel.measured.el_deg,
            });
        }
        let n = offsets.len() as f64;
        let mean = AxisOffset {
            az_deg: offsets.iter().map(|o| o.az_deg).sum::<f64>() / n,
            el_deg: offsets.iter().map(|o| o.el_deg).sum::<f64>() / n,
        };
        for o in &offsets {
            assert!(
                (o.az_deg - mean.az_deg).abs() < 0.2 && (o.el_deg - mean.el_deg).abs() < 0.2,
                "truth − measured axis angles vary with the mount still: {offsets:?}"
            );
        }
        mean
    }

    /// The targets reachable with the telescope's own limits whose 10 min plan passes, best first.
    async fn targets(&self, oriented: &Oriented, need: usize) -> Vec<Target> {
        let limits = fetch_limits(&self.session).await.expect("limits");
        let now = SystemTime::now();
        let current = self.latest().measured.az_deg;
        let bodies: Vec<Target> = self
            .site
            .bodies
            .iter()
            .copied()
            .filter(|&target| {
                let path = self.path(target, oriented, AxisOffset::default(), now, current, None);
                let el = path.sky(now).el_deg;
                el >= limits.horizon_limit_deg + ELEVATION_MARGIN_DEG
                    && check_plan(&path, now, PLAN_WINDOW, &limits).is_ok()
            })
            .collect();
        let report: Vec<_> = bodies
            .iter()
            .map(|&b| {
                let sky = self.eph.apparent(b, now, &self.site.observer);
                format!("{} az {:.1}° el {:.1}°", b.name(), sky.az_deg, sky.el_deg)
            })
            .collect();
        println!("[{}] targets: {report:?}", self.elapsed());
        assert!(
            bodies.len() >= need,
            "fewer than {need} targets: {report:?}"
        );
        bodies
    }

    /// The catalog star to go to after the body leg: reachable with the telescope's own limits
    /// for `STAY_UP`, at or below `MAX_TARGET_EL_DEG` over `STAY_UP`, and whose 10 min plan passes
    /// `check_plan` now; the highest first. Never skips: panics with the candidates if none.
    async fn star_target(&self, oriented: &Oriented) -> Target {
        self.star_targets(oriented).await[0]
    }

    /// The highest star of [`Rig::star_target`]'s kind for each pair of sides there is one for,
    /// with its sides.
    async fn star_per_sides(&self, oriented: &Oriented) -> Vec<(Target, Sides)> {
        let now = SystemTime::now();
        let current = self.latest().measured.az_deg;
        let mut found: Vec<(Target, Sides)> = Vec::new();
        for star in self.star_targets(oriented).await {
            let path = self.path(star, oriented, AxisOffset::default(), now, current, None);
            let sides = path.sides(now);
            if found.iter().all(|(_, known)| *known != sides) {
                found.push((star, sides));
            }
        }
        found
    }

    /// The candidates of [`Rig::star_target`], the highest first.
    async fn star_targets(&self, oriented: &Oriented) -> Vec<Target> {
        let limits = fetch_limits(&self.session).await.expect("limits");
        let now = SystemTime::now();
        let current = self.latest().measured.az_deg;
        let observer = &self.site.observer;
        let mut stars: Vec<(Target, f64)> = Target::stars()
            .filter(|&star| {
                plan_end(self.eph.as_ref(), star, observer, now, &limits)
                    .is_none_or(|end| end > now + STAY_UP)
            })
            .filter(|&star| {
                (0..=STAY_UP.as_secs() / 60).all(|minute| {
                    let t = now + Duration::from_secs(minute * 60);
                    self.eph.apparent(star, t, observer).el_deg <= MAX_TARGET_EL_DEG
                })
            })
            .filter(|&star| {
                let path = self.path(star, oriented, AxisOffset::default(), now, current, None);
                path.sky(now).el_deg >= limits.horizon_limit_deg + ELEVATION_MARGIN_DEG
                    && check_plan(&path, now, PLAN_WINDOW, &limits).is_ok()
            })
            .map(|star| (star, self.eph.apparent(star, now, observer).el_deg))
            .collect();
        stars.sort_by(|a, b| b.1.total_cmp(&a.1));
        let report: Vec<_> = stars
            .iter()
            .map(|(star, el)| format!("{} el {el:.1}°", star.name()))
            .collect();
        println!("[{}] star candidates: {report:?}", self.elapsed());
        assert!(!stars.is_empty(), "no reachable star with a passing plan");
        stars.into_iter().map(|(star, _)| star).collect()
    }

    /// Syncs on one target, then goes to a star for each pair of sides: per star, its figures
    /// over 20 s and whether an axis turns the other way than at the sync.
    async fn figures_per_sides(&mut self) -> Vec<(Stats, bool)> {
        let (oriented, sync, _) = self.orient_and_sync().await;
        let synced = self.synced.expect("synced");
        let mut figures = Vec::new();
        for (star, sides) in self.star_per_sides(&oriented).await {
            let (_path, tracker) = self.go_to(star, &oriented, sync).await;
            let stats = Stats::of(&self.sample(star, Duration::from_secs(20)).await);
            println!(
                "SIDES play={:.2} same_side={} synced={synced:?} star={} sides={sides:?} \
                 planned_max={:.3} truth_max={:.3}",
                self.play.deg,
                self.same_side.is_some(),
                star.name(),
                stats.planned_max_deg,
                stats.truth_max_deg
            );
            figures.push((stats, sides != synced));
            tracker.stop().await.unwrap();
            wait_for(&mut self.session.state(), Duration::from_secs(2), |s| {
                s.telemetry
                    .as_ref()
                    .is_some_and(|t| t.message.mode() == Mode::Hold)
            })
            .await;
        }
        figures
    }

    fn path(
        &self,
        target: Target,
        oriented: &Oriented,
        sync: AxisOffset,
        start: SystemTime,
        current_az_axis_deg: f64,
        end: Option<SystemTime>,
    ) -> SkyPath {
        SkyPath::new(
            self.eph.clone(),
            target,
            self.site.observer,
            oriented.orientation,
            sync,
            start,
            current_az_axis_deg,
            end,
        )
    }

    /// Starts tracking `target` with `sync`, after checking the plan, and waits until the axes are
    /// on the path.
    async fn go_to(
        &self,
        target: Target,
        oriented: &Oriented,
        sync: AxisOffset,
    ) -> (SkyPath, Tracker) {
        let limits = fetch_limits(&self.session).await.expect("limits");
        let now = SystemTime::now();
        let measured = self.latest().measured;
        let mut path = self.path(target, oriented, sync, now, measured.az_deg, None);
        if let (Some(play), Some(synced)) = (self.same_side, self.synced) {
            path = path.with_gear_play(play, synced);
        }
        check_plan(&path, now, PLAN_WINDOW, &limits).expect("plan");
        let (entered, landed): (Arc<dyn Path>, _) = match self.same_side {
            Some(play) => {
                let base = Arc::new(path.clone());
                let landing =
                    Landing::plan(base, &path, [true, true], now, measured, play, &limits);
                let landed = landing.landed();
                (Arc::new(landing), landed)
            }
            None => (Arc::new(path.clone()), now),
        };
        let tracker = self
            .session
            .track(entered, TrackerConfig::default())
            .await
            .expect("track");
        let slew = self.on_path(&path).await;
        sleep(landed.duration_since(SystemTime::now()).unwrap_or_default()).await;
        println!(
            "[{}] on {} after {:.1} s",
            self.elapsed(),
            target.name(),
            slew.as_secs_f64()
        );
        (path, tracker)
    }

    /// Waits until both axes stay within `ON_PATH_DEG` of `path` for `ON_PATH_FOR` in
    /// Trajectory; returns how long that took (from the call to the start of the run).
    async fn on_path(&self, path: &dyn Path) -> Duration {
        let called = Instant::now();
        let mut since: Option<Instant> = None;
        loop {
            assert!(
                called.elapsed() < SLEW_TIMEOUT,
                "not on the path within {SLEW_TIMEOUT:?}; last: {:?}",
                self.latest()
            );
            sleep(Duration::from_millis(100)).await;
            let tel = self.latest();
            let target = path.at(tel.utc);
            let on = tel.mode == Mode::Trajectory
                && (tel.measured.az_deg - target.az_deg).abs() <= ON_PATH_DEG
                && (tel.measured.el_deg - target.el_deg).abs() <= ON_PATH_DEG;
            match (on, since) {
                (false, _) => since = None,
                (true, None) => since = Some(Instant::now()),
                (true, Some(at)) if at.elapsed() >= ON_PATH_FOR => {
                    return at.duration_since(called);
                }
                (true, Some(_)) => {}
            }
        }
    }

    fn latest(&self) -> Tel {
        *self
            .telemetry
            .lock()
            .unwrap()
            .back()
            .expect("telemetry recorded")
    }

    /// The recorded telemetry sample nearest telescope time `t_us`, once a sample at or after
    /// it has been recorded, if within 100 ms.
    fn nearest(&self, t_us: u64) -> Option<Tel> {
        let telemetry = self.telemetry.lock().unwrap();
        if telemetry.back().is_none_or(|tel| tel.t_us < t_us) {
            return None;
        }
        telemetry
            .iter()
            .min_by_key(|tel| tel.t_us.abs_diff(t_us))
            .filter(|tel| tel.t_us.abs_diff(t_us) <= 100_000)
            .copied()
    }

    /// The recorded telemetry samples from `from` to `to` (UTC), inclusive.
    fn telemetry_between(&self, from: SystemTime, to: SystemTime) -> Vec<Tel> {
        let telemetry = self.telemetry.lock().unwrap();
        telemetry
            .iter()
            .filter(|tel| tel.utc >= from && tel.utc <= to)
            .copied()
            .collect()
    }

    /// Every new truth datagram over `duration`, compared with `target`'s apparent place. Panics
    /// if far fewer arrive than the 50 Hz stream should give.
    async fn sample(&self, target: Target, duration: Duration) -> Vec<Pointing> {
        let deadline = Instant::now() + duration;
        let mut last_t_us = None;
        // Truth samples waiting for the telemetry sample after them.
        let mut pending: VecDeque<SimTruth> = VecDeque::new();
        let mut samples = Vec::new();
        let drain_until = deadline + Duration::from_millis(500);
        while Instant::now() < drain_until && (Instant::now() < deadline || !pending.is_empty()) {
            sleep(Duration::from_millis(10)).await;
            if Instant::now() < deadline
                && let Some(truth) = self.sim.truth()
                && last_t_us != Some(truth.t_us)
            {
                last_t_us = Some(truth.t_us);
                pending.push_back(truth);
            }
            let latest_t_us = self.latest().t_us;
            while let Some(truth) = pending.front().copied() {
                if truth.t_us > latest_t_us {
                    break;
                }
                pending.pop_front();
                if let Some(pointing) = self.pointing(target, &truth) {
                    samples.push(pointing);
                }
            }
        }
        let expected = (duration.as_secs_f64() * 50.0 * 0.5) as usize;
        assert!(
            samples.len() >= expected,
            "only {} truth samples in {duration:?}",
            samples.len()
        );
        samples
    }

    fn pointing(&self, target: Target, truth: &SimTruth) -> Option<Pointing> {
        let tel = self.nearest(truth.t_us)?;
        let setpoint = tel.setpoint?;
        let estimate = self.session.state().borrow().time_sync?;
        let utc = estimate.to_utc(truth.t_us);
        let follow = AxisOffset {
            az_deg: setpoint.az_deg - (truth.az_shaft_deg / GEAR_RATIO - self.axis_offset.az_deg),
            el_deg: setpoint.el_deg - (truth.el_shaft_deg / GEAR_RATIO - self.axis_offset.el_deg),
        };
        let tube = Horizontal {
            az_deg: truth.tube_az_deg,
            el_deg: truth.tube_el_deg,
        };
        Some(Pointing {
            utc,
            target: self.eph.apparent(target, utc, &self.site.observer),
            truth: tube,
            planned: Horizontal {
                az_deg: wrap_360(tube.az_deg + follow.az_deg),
                el_deg: tube.el_deg + follow.el_deg,
            },
            follow,
        })
    }

    /// Orients, tracks the best target, centres it by nudging with `CENTRE_GAIN` of the truth error (at least
    /// once, then until the 5 s mean is below `CENTRED_DEG`) and syncs on it. Returns the
    /// orientation, the sync offset, and a second target.
    async fn orient_and_sync(&mut self) -> (Oriented, AxisOffset, Target) {
        let oriented = self.orient().await;
        let targets = self.targets(&oriented, 2).await;
        let (a, b) = (targets[0], targets[1]);
        let (mut path, tracker) = self.go_to(a, &oriented, AxisOffset::default()).await;
        let mut nudge = AxisOffset::default();
        for round in 1..=CENTRE_ROUNDS {
            let window = self.sample(a, CENTRE_WINDOW).await;
            let n = window.len() as f64;
            let d_az = window
                .iter()
                .map(|p| wrap_180(p.target.az_deg - p.truth.az_deg))
                .sum::<f64>()
                / n;
            let d_el = window
                .iter()
                .map(|p| p.target.el_deg - p.truth.el_deg)
                .sum::<f64>()
                / n;
            let el = window[window.len() / 2].target.el_deg;
            let error = (d_az * el.to_radians().cos()).hypot(d_el);
            let stats = Stats::of(&window);
            println!(
                "[{}] centring {} round {round}: 5 s mean truth error {error:.3}° \
                 (az {d_az:+.3}°, el {d_el:+.3}°), nudge az {:+.3}° el {:+.3}°, {stats:?}",
                self.elapsed(),
                a.name(),
                nudge.az_deg,
                nudge.el_deg
            );
            // At least one nudge: a target high in the sky can be within the figure on the sky
            // with its azimuth axis well off, and the sync would then keep that error.
            if round > 1 && error < CENTRED_DEG {
                let (from, to) = (window[0].utc, window[window.len() - 1].utc);
                let tels = self.telemetry_between(from, to);
                let pairs: Vec<(AxisTarget, AxisTarget)> = tels
                    .iter()
                    .filter(|t| t.mode == Mode::Trajectory)
                    .filter_map(|t| Some((t.measured, t.setpoint?)))
                    .collect();
                let measured = settled_axes(&pairs, SETTLED_BAND_DEG).unwrap_or_else(|| {
                    panic!("not settled within {SETTLED_BAND_DEG}° over the window: {pairs:?}")
                });
                let mid = from + to.duration_since(from).unwrap() / 2;
                let sync = sync_offset(&path, mid, measured);
                self.synced = Some(path.sides(mid));
                println!(
                    "[{}] synced on {}: az {:+.3}° el {:+.3}° (nudge was az {:+.3}° el {:+.3}°)",
                    self.elapsed(),
                    a.name(),
                    sync.az_deg,
                    sync.el_deg,
                    nudge.az_deg,
                    nudge.el_deg
                );
                tracker.stop().await.unwrap();
                // Telemetry still showing Trajectory would refuse the next track.
                wait_for(&mut self.session.state(), Duration::from_secs(2), |s| {
                    s.telemetry
                        .as_ref()
                        .is_some_and(|t| t.message.mode() == Mode::Hold)
                })
                .await;
                return (oriented, sync, b);
            }
            nudge.az_deg += CENTRE_GAIN * d_az;
            nudge.el_deg += CENTRE_GAIN * d_el;
            if let Some(play) = self.same_side {
                path = path.with_nudge(nudge);
                let (now, measured) = (SystemTime::now(), self.latest().measured);
                let limits = FIRMWARE_DEFAULT_LIMITS;
                let base = Arc::new(path.clone());
                let landing =
                    Landing::plan(base, &path, [true, true], now, measured, play, &limits);
                let landed = landing.landed();
                tracker.replace_path(Arc::new(landing)).await.unwrap();
                sleep(landed.duration_since(SystemTime::now()).unwrap_or_default()).await;
                continue;
            }
            // An axis holding inside its band stays put when its setpoint steps by less than
            // the band at a slow rate (`Axis::updateHold`), so a small nudge alone may not move
            // it. Step out past the band first, then back: each move then ends with the axis
            // on its setpoint, where its hold starts. The next window starts soon after, before
            // the axis falls far behind the target.
            // The gear play is on top, so that every landing presses the gears to the same side.
            let detour = path.with_nudge(AxisOffset {
                az_deg: nudge.az_deg + DETOUR_DEG + self.play.deg,
                el_deg: nudge.el_deg + DETOUR_DEG + self.play.deg,
            });
            tracker.replace_path(Arc::new(detour)).await.unwrap();
            sleep(DETOUR_WAIT).await;
            path = path.with_nudge(nudge);
            tracker.replace_path(Arc::new(path.clone())).await.unwrap();
            sleep(LAND_WAIT).await;
        }
        panic!("{} not centred within {CENTRE_ROUNDS} rounds", a.name());
    }

    /// The figures over 10 s on `target` after coming to it from above on both axes, then after
    /// coming from below. `path` is the one `tracker` follows, with no nudge.
    ///
    /// The sync holds the gear play on the side the axes were on, so the error depends on the
    /// side that a target is approached from.
    async fn approach_errors(
        &self,
        target: Target,
        path: &SkyPath,
        tracker: &Tracker,
    ) -> [Stats; 2] {
        let mut figures = Vec::new();
        for side in APPROACH_SIDES {
            let out = side * (DETOUR_DEG + self.play.deg);
            let detour = path.with_nudge(AxisOffset {
                az_deg: out,
                el_deg: out,
            });
            tracker.replace_path(Arc::new(detour)).await.unwrap();
            sleep(DETOUR_WAIT).await;
            tracker.replace_path(Arc::new(path.clone())).await.unwrap();
            sleep(LAND_WAIT).await;
            figures.push(Stats::of(
                &self.sample(target, Duration::from_secs(10)).await,
            ));
        }
        figures.try_into().expect("one per side")
    }

    /// Orients, syncs on one target, goes to a second, and comes to it from both sides. Prints a
    /// `STUDY` line per side.
    async fn study(&mut self) -> [Stats; 2] {
        let (oriented, sync, target) = self.orient_and_sync().await;
        let (path, tracker) = self.go_to(target, &oriented, sync).await;
        let figures = self.approach_errors(target, &path, &tracker).await;
        let el_deg = self
            .eph
            .apparent(target, SystemTime::now(), &self.site.observer)
            .el_deg;
        for (side, stats) in APPROACH_SIDES.iter().zip(&figures) {
            println!(
                "STUDY play={:.2} load={} side={} target={} el={el_deg:.1} planned_max={:.3} \
                 truth_max={:.3}",
                self.play.deg,
                self.play.el_load,
                if *side > 0.0 { '+' } else { '-' },
                target.name(),
                stats.planned_max_deg,
                stats.truth_max_deg
            );
        }
        tracker.stop().await.unwrap();
        figures
    }
}

/// Records every new telemetry sample, with its telescope time mapped to UTC.
async fn record(session: Session, telemetry: Arc<Mutex<VecDeque<Tel>>>) {
    let mut rx = session.state();
    let mut last_count = 0;
    while rx.changed().await.is_ok() {
        let state = rx.borrow_and_update().clone();
        if state.telemetry_count == last_count {
            continue;
        }
        last_count = state.telemetry_count;
        let (Some(received), Some(estimate)) = (state.telemetry, state.time_sync) else {
            continue;
        };
        let t = received.message;
        let angles = |axis: &Option<starfinder_proto::AxisState>| {
            axis.as_ref()
                .map(|a| (f64::from(a.angle_deg), a.setpoint_deg.map(f64::from)))
        };
        let (Some((az, az_sp)), Some((el, el_sp))) = (angles(&t.az), angles(&t.el)) else {
            continue;
        };
        let tel = Tel {
            t_us: t.telescope_time_us,
            utc: estimate.to_utc(t.telescope_time_us),
            mode: t.mode(),
            measured: AxisTarget {
                az_deg: az,
                el_deg: el,
            },
            setpoint: az_sp
                .zip(el_sp)
                .map(|(az_deg, el_deg)| AxisTarget { az_deg, el_deg }),
        };
        let mut telemetry = telemetry.lock().unwrap();
        telemetry.push_back(tel);
        if telemetry.len() > 6000 {
            telemetry.pop_front();
        }
    }
}

#[tokio::test(flavor = "multi_thread")]
async fn orient_then_go_to_moon_is_within_two_degrees() {
    let mut rig = Rig::start(1).await;
    let oriented = rig.orient().await;
    let target = rig.targets(&oriented, 1).await[0];
    println!("[{}] target: {}", rig.elapsed(), target.name());
    let (_path, tracker) = rig.go_to(target, &oriented, AxisOffset::default()).await;
    let samples = rig.sample(target, Duration::from_secs(30)).await;
    let stats = Stats::of(&samples);
    println!(
        "[{}] after Orient, {}: {stats:?}",
        rig.elapsed(),
        target.name()
    );
    assert!(
        stats.planned_max_deg < ORIENT_TOLERANCE_DEG,
        "planned pointing {:.3}° from {}",
        stats.planned_max_deg,
        target.name()
    );
    tracker.stop().await.unwrap();
}

#[tokio::test(flavor = "multi_thread")]
async fn sync_then_another_target_is_within_half_a_degree() {
    let mut rig = Rig::start(2).await;
    let (oriented, sync, target) = rig.orient_and_sync().await;
    let (_path, tracker) = rig.go_to(target, &oriented, sync).await;
    let samples = rig.sample(target, Duration::from_secs(30)).await;
    let stats = Stats::of(&samples);
    println!(
        "[{}] after sync, {}: {stats:?}",
        rig.elapsed(),
        target.name()
    );
    assert!(
        stats.planned_max_deg < SYNC_TOLERANCE_DEG,
        "planned pointing {:.3}° from {}",
        stats.planned_max_deg,
        target.name()
    );
    tracker.stop().await.unwrap();
    // Telemetry still showing Trajectory would refuse the next track.
    wait_for(&mut rig.session.state(), Duration::from_secs(2), |s| {
        s.telemetry
            .as_ref()
            .is_some_and(|t| t.message.mode() == Mode::Hold)
    })
    .await;

    let star = rig.star_target(&oriented).await;
    let (_path, tracker) = rig.go_to(star, &oriented, sync).await;
    let samples = rig.sample(star, Duration::from_secs(30)).await;
    let stats = Stats::of(&samples);
    println!(
        "[{}] after sync, star {}: {stats:?}",
        rig.elapsed(),
        star.name()
    );
    assert!(
        stats.planned_max_deg < SYNC_TOLERANCE_DEG,
        "planned pointing {:.3}° from star {}",
        stats.planned_max_deg,
        star.name()
    );
    for p in &samples {
        let truth = separation_deg(p.truth, p.target);
        assert!(
            truth < SYNC_TOLERANCE_DEG + FOLLOW_MAX_DEG,
            "truth {truth:.3}° from star {} exceeds {SYNC_TOLERANCE_DEG}° + following band \
             {FOLLOW_MAX_DEG}°",
            star.name()
        );
    }
    tracker.stop().await.unwrap();
}

#[tokio::test(flavor = "multi_thread")]
async fn tracking_two_minutes_stays_on_target() {
    let mut rig = Rig::start(2).await;
    let (oriented, sync, target) = rig.orient_and_sync().await;
    let (_path, tracker) = rig.go_to(target, &oriented, sync).await;
    let samples = rig.sample(target, Duration::from_secs(120)).await;
    let stats = Stats::of(&samples);
    println!(
        "[{}] tracking {} for 120 s: {stats:?}",
        rig.elapsed(),
        target.name()
    );
    // The following band is measured and printed above, and held to a fixed figure: the hold
    // band applies while tracking (the setpoint is slow), so each axis may rest up to about the
    // band from its setpoint.
    assert!(
        stats.follow_az_max_deg <= FOLLOW_AXIS_MAX_DEG
            && stats.follow_el_max_deg <= FOLLOW_AXIS_MAX_DEG,
        "following band az {:.3}° el {:.3}° exceeds {FOLLOW_AXIS_MAX_DEG}° per axis",
        stats.follow_az_max_deg,
        stats.follow_el_max_deg
    );
    assert!(
        stats.follow_max_deg <= FOLLOW_MAX_DEG,
        "combined following band {:.3}° exceeds {FOLLOW_MAX_DEG}°",
        stats.follow_max_deg
    );
    for p in &samples {
        let truth = separation_deg(p.truth, p.target);
        assert!(
            truth < SYNC_TOLERANCE_DEG + FOLLOW_MAX_DEG,
            "truth {truth:.3}° from {} exceeds {SYNC_TOLERANCE_DEG}° + following band \
             {FOLLOW_MAX_DEG}°",
            target.name()
        );
        let planned = separation_deg(p.planned, p.target);
        assert!(
            planned < SYNC_TOLERANCE_DEG,
            "planned pointing {planned:.3}° from {}",
            target.name()
        );
    }
    tracker.stop().await.unwrap();
}

#[tokio::test(flavor = "multi_thread")]
async fn track_ends_when_the_target_sets() {
    let mut rig = Rig::start(1).await;
    let oriented = rig.orient().await;
    let target = rig.targets(&oriented, 1).await[0];
    // Stands in for plan_end: the target "sets" 20 s from now.
    let end = SystemTime::now() + Duration::from_secs(20);
    let path = rig.path(
        target,
        &oriented,
        AxisOffset::default(),
        SystemTime::now(),
        rig.latest().measured.az_deg,
        Some(end),
    );
    let limits = fetch_limits(&rig.session).await.expect("limits");
    check_plan(&path, SystemTime::now(), PLAN_WINDOW, &limits).expect("plan");
    let tracker = rig
        .session
        .track(Arc::new(path), TrackerConfig::default())
        .await
        .expect("track");
    let within = Duration::from_secs(20) + SETTLE + Duration::from_secs(5);
    let ended = timeout(within, tracker.finished())
        .await
        .unwrap_or_else(|_| panic!("track did not end within {within:?}"));
    println!(
        "[{}] {} track ended: {ended:?}",
        rig.elapsed(),
        target.name()
    );
    assert_eq!(ended, TrackEnd::Completed);
    // The telemetry showing it may arrive just after the tracker saw the end.
    wait_for(&mut rig.session.state(), Duration::from_secs(1), |s| {
        s.telemetry
            .as_ref()
            .is_some_and(|t| t.message.mode() == Mode::Hold)
    })
    .await;
}

#[tokio::test(flavor = "multi_thread")]
async fn gear_play_of_a_fifth_of_a_degree_keeps_a_synced_target_within_half_a_degree() {
    let play = GearPlay {
        deg: 0.2,
        el_load: "none",
    };
    let mut rig = Rig::start_with(2, play).await;
    for stats in rig.study().await {
        assert!(
            stats.planned_max_deg < SYNC_TOLERANCE_DEG,
            "planned pointing off by {:.3}°",
            stats.planned_max_deg
        );
    }
}

#[tokio::test(flavor = "multi_thread")]
async fn same_side_approach_cancels_gear_play_of_four_tenths() {
    let play = GearPlay {
        deg: 0.4,
        el_load: "none",
    };
    let mut rig = Rig::start_with(2, play).await;
    rig.same_side = Some(AxisOffset {
        az_deg: 0.4,
        el_deg: 0.4,
    });
    let figures = rig.figures_per_sides().await;
    assert!(
        figures.iter().any(|(_, other)| *other),
        "no star turned the other way than the sync target"
    );
    for (stats, _) in figures {
        assert!(
            stats.planned_max_deg < SYNC_TOLERANCE_DEG,
            "planned pointing off by {:.3}°",
            stats.planned_max_deg
        );
    }
}

/// What `same_side_approach_cancels_gear_play_of_four_tenths` is measured against: the same play
/// with moves straight to the path (`SAME_SIDE` unset), or landed with `SAME_SIDE` as the play
/// entered. The figures are the `SIDES` lines.
#[tokio::test(flavor = "multi_thread")]
#[ignore = "a measurement, run by hand"]
async fn same_side_study() {
    let deg = std::env::var("GEAR_PLAY_DEG").map_or(0.4, |v| v.parse().expect("GEAR_PLAY_DEG"));
    let el_load = "none";
    let mut rig = Rig::start_with(2, GearPlay { deg, el_load }).await;
    rig.same_side = std::env::var("SAME_SIDE").ok().map(|v| {
        let entered: f64 = v.parse().expect("SAME_SIDE");
        AxisOffset {
            az_deg: entered,
            el_deg: entered,
        }
    });
    rig.figures_per_sides().await;
}

/// `GEAR_PLAY_DEG` (0 by default) and `GEAR_LOAD` (`none` by default, `low`, `high`) set the
/// play; the figures are the `STUDY` lines. Run with `-- --ignored --nocapture`.
#[tokio::test(flavor = "multi_thread")]
#[ignore = "a measurement, run by hand"]
async fn gear_play_study() {
    let deg = std::env::var("GEAR_PLAY_DEG").map_or(0.0, |v| v.parse().expect("GEAR_PLAY_DEG"));
    let el_load = match std::env::var("GEAR_LOAD").as_deref() {
        Err(_) | Ok("none") => "none",
        Ok("low") => "low",
        Ok("high") => "high",
        Ok(other) => panic!("GEAR_LOAD: {other}"),
    };
    let mut rig = Rig::start_with(2, GearPlay { deg, el_load }).await;
    rig.study().await;
}
