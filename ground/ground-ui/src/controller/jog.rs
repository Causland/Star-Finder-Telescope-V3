//! Jogging decisions, kept pure: the command a set of held arrows asks for, where the next
//! step goes, when the step target is outdated, and what must happen before a move. The
//! controller applies them and sends the commands.

use super::{Dir, JogMode};
use starfinder_proto::{AxisState, Mode, Telemetry};

/// The jog controls' state, as published.
#[derive(Clone, Debug, PartialEq)]
pub struct JogView {
    pub mode: JogMode,
    pub rate_dps: f64,
    pub step_deg: f64,
    /// Arrows held in Rate mode, oldest first.
    pub held: Vec<Dir>,
    /// The last commanded step or go-to target (az, el °); the next step starts here.
    pub step_target: Option<(f64, f64)>,
}

impl Default for JogView {
    fn default() -> Self {
        JogView {
            mode: JogMode::Rate,
            rate_dps: 2.0,
            step_deg: 1.0,
            held: Vec::new(),
            step_target: None,
        }
    }
}

/// What a jog change asks the controller to send.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum JogCommand {
    /// `ManualMove` rate, az and el °/s.
    Rate(f64, f64),
    /// Every arrow is released: stop the rate jog.
    Stop,
}

/// What must happen before a move is sent.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Prelude {
    Nothing,
    /// This app's track is running: stop it first.
    StopOwnTrack,
    /// Telemetry shows a trajectory this app did not start: abort it first.
    AbortForeign,
}

/// The jog state the controller owns.
#[derive(Debug, Default)]
pub(crate) struct Jog {
    pub view: JogView,
    /// Telescope time at which the telescope accepted the step target; `None` while the
    /// target is still in flight (or there is none).
    step_accepted_us: Option<u64>,
}

/// The rate (az, el °/s) for the arrows held; opposite arrows on one axis cancel.
pub(crate) fn rate_command(held: &[Dir], rate_dps: f64) -> (f64, f64) {
    held.iter().fold((0.0, 0.0), |(az, el), dir| {
        let (daz, del) = unit(*dir);
        (az + daz * rate_dps, el + del * rate_dps)
    })
}

/// The direction of an arrow: right is azimuth increasing, up is elevation increasing.
fn unit(dir: Dir) -> (f64, f64) {
    match dir {
        Dir::AzPlus => (1.0, 0.0),
        Dir::AzMinus => (-1.0, 0.0),
        Dir::ElPlus => (0.0, 1.0),
        Dir::ElMinus => (0.0, -1.0),
    }
}

/// What to do before a move, given the telemetry mode and whether this app is tracking.
/// This app's own track wins even while telemetry has not caught up with it.
pub(crate) fn move_prelude(mode: Option<Mode>, own_track: bool) -> Prelude {
    if own_track {
        Prelude::StopOwnTrack
    } else if mode == Some(Mode::Trajectory) {
        Prelude::AbortForeign
    } else {
        Prelude::Nothing
    }
}

/// Where a step starts when there is no step target: each axis's setpoint, or its measured
/// angle when it has no setpoint (outputs off). `None` without both axes.
pub(crate) fn step_origin(telemetry: &Telemetry) -> Option<(f64, f64)> {
    let axis = |state: &AxisState| f64::from(state.setpoint_deg.unwrap_or(state.angle_deg));
    Some((axis(telemetry.az.as_ref()?), axis(telemetry.el.as_ref()?)))
}

/// Setpoints closer than this to the step target count as at the target.
const SAME_DEG: f64 = 1e-3;

/// Whether `telemetry` shows that something else moved the mount since the step target was
/// accepted at `accepted_us`: it was sampled later, the mode is not Manual (this app's own
/// moves keep Manual), and the setpoint is not the target (or there is none). Telemetry
/// sampled before the acceptance lags behind the step and says nothing; so does any
/// telemetry while the target is still in flight.
pub(crate) fn step_target_outdated(
    target: (f64, f64),
    accepted_us: Option<u64>,
    telemetry: &Telemetry,
) -> bool {
    let Some(accepted_us) = accepted_us else {
        return false;
    };
    if telemetry.telescope_time_us <= accepted_us || telemetry.mode() == Mode::Manual {
        return false;
    }
    let setpoint = |state: Option<&AxisState>| state.and_then(|s| s.setpoint_deg).map(f64::from);
    match (
        setpoint(telemetry.az.as_ref()),
        setpoint(telemetry.el.as_ref()),
    ) {
        (Some(az), Some(el)) => {
            (az - target.0).abs() > SAME_DEG || (el - target.1).abs() > SAME_DEG
        }
        _ => true,
    }
}

/// A value usable as a rate or step size.
pub(crate) fn positive(value: f64) -> bool {
    value.is_finite() && value > 0.0
}

impl Jog {
    /// An arrow pressed: a new rate in Rate mode unless it was already held. A rate jog
    /// moves the setpoint, so the step target is forgotten.
    pub fn press(&mut self, dir: Dir) -> Option<JogCommand> {
        if self.view.mode != JogMode::Rate || self.view.held.contains(&dir) {
            return None;
        }
        self.view.held.push(dir);
        self.forget_target();
        Some(self.held_rate())
    }

    /// An arrow released: the remaining arrows' rate, or a stop once none is held.
    pub fn release(&mut self, dir: Dir) -> Option<JogCommand> {
        let index = self.view.held.iter().position(|held| *held == dir)?;
        self.view.held.remove(index);
        if self.view.held.is_empty() {
            Some(JogCommand::Stop)
        } else {
            Some(self.held_rate())
        }
    }

    /// Releases every arrow: a stop if any was held.
    pub fn release_all(&mut self) -> Option<JogCommand> {
        if self.view.held.is_empty() {
            return None;
        }
        self.view.held.clear();
        Some(JogCommand::Stop)
    }

    /// A new rate (`positive` already checked): sent at once while arrows are held.
    pub fn set_rate(&mut self, rate_dps: f64) -> Option<JogCommand> {
        self.view.rate_dps = rate_dps;
        (!self.view.held.is_empty()).then(|| self.held_rate())
    }

    /// Switching mode releases any held arrows.
    pub fn set_mode(&mut self, mode: JogMode) -> Option<JogCommand> {
        self.view.mode = mode;
        self.release_all()
    }

    /// One step from the step target, or from `step_origin` without one; the new target,
    /// `None` without telemetry to start from.
    pub fn step(&mut self, dir: Dir, telemetry: Option<&Telemetry>) -> Option<(f64, f64)> {
        let (az, el) = match self.view.step_target {
            Some(target) => target,
            None => step_origin(telemetry?)?,
        };
        let (daz, del) = unit(dir);
        let step = self.view.step_deg;
        self.go_to(az + daz * step, el + del * step);
        self.view.step_target
    }

    /// A go-to becomes the step target, in flight until accepted.
    pub fn go_to(&mut self, az_deg: f64, el_deg: f64) {
        self.view.step_target = Some((az_deg, el_deg));
        self.step_accepted_us = None;
    }

    /// The telescope accepted the latest step or go-to at telescope time `at_us`.
    pub fn target_accepted(&mut self, at_us: u64) {
        if self.view.step_target.is_some() {
            self.step_accepted_us = Some(at_us);
        }
    }

    /// Forgets the step target: the next step starts from telemetry. Also for the end of
    /// this app's track.
    pub fn forget_target(&mut self) {
        self.view.step_target = None;
        self.step_accepted_us = None;
    }

    /// New telemetry: forgets an outdated step target.
    pub fn telemetry(&mut self, telemetry: &Telemetry) {
        if let Some(target) = self.view.step_target
            && step_target_outdated(target, self.step_accepted_us, telemetry)
        {
            self.forget_target();
        }
    }

    fn held_rate(&self) -> JogCommand {
        let (az, el) = rate_command(&self.view.held, self.view.rate_dps);
        JogCommand::Rate(az, el)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn telemetry(mode: Mode, time_us: u64, setpoint: Option<(f32, f32)>) -> Telemetry {
        let axis = |setpoint: Option<f32>, angle: f32| AxisState {
            angle_deg: angle,
            setpoint_deg: setpoint,
            ..Default::default()
        };
        Telemetry {
            telescope_time_us: time_us,
            mode: mode as i32,
            az: Some(axis(setpoint.map(|s| s.0), 100.25)),
            el: Some(axis(setpoint.map(|s| s.1), 40.5)),
            ..Default::default()
        }
    }

    #[test]
    fn rate_command_one_arrow() {
        assert_eq!(rate_command(&[Dir::AzPlus], 2.5), (2.5, 0.0));
    }

    #[test]
    fn rate_command_opposite_arrows_cancel() {
        assert_eq!(rate_command(&[Dir::AzPlus, Dir::AzMinus], 2.5), (0.0, 0.0));
    }

    #[test]
    fn rate_command_two_axes_combine() {
        assert_eq!(rate_command(&[Dir::AzPlus, Dir::ElMinus], 2.5), (2.5, -2.5));
    }

    #[test]
    fn press_and_release_follow_the_held_set() {
        let mut jog = Jog::default();
        assert_eq!(jog.press(Dir::ElPlus), Some(JogCommand::Rate(0.0, 2.0)));
        // Key repeat: already held, nothing new to send.
        assert_eq!(jog.press(Dir::ElPlus), None);
        assert_eq!(jog.press(Dir::AzMinus), Some(JogCommand::Rate(-2.0, 2.0)));
        assert_eq!(jog.view.held, [Dir::ElPlus, Dir::AzMinus]);
        assert_eq!(jog.release(Dir::AzPlus), None);
        assert_eq!(jog.release(Dir::ElPlus), Some(JogCommand::Rate(-2.0, 0.0)));
        assert_eq!(jog.release(Dir::AzMinus), Some(JogCommand::Stop));
        assert!(jog.view.held.is_empty());
        assert_eq!(jog.release_all(), None);
    }

    #[test]
    fn rate_change_while_held_is_sent() {
        let mut jog = Jog::default();
        assert_eq!(jog.set_rate(5.0), None);
        jog.press(Dir::AzPlus);
        assert_eq!(jog.set_rate(0.5), Some(JogCommand::Rate(0.5, 0.0)));
    }

    #[test]
    fn step_mode_ignores_arrows_and_switching_releases_them() {
        let mut jog = Jog::default();
        jog.press(Dir::AzPlus);
        assert_eq!(jog.set_mode(JogMode::Step), Some(JogCommand::Stop));
        assert!(jog.view.held.is_empty());
        assert_eq!(jog.press(Dir::AzPlus), None);
        assert_eq!(jog.set_mode(JogMode::Rate), None);
    }

    #[test]
    fn steps_add_up_from_the_target() {
        let mut jog = Jog::default();
        assert_eq!(jog.step(Dir::AzPlus, None), None);
        let t = telemetry(Mode::Hold, 1, Some((10.0, 20.0)));
        assert_eq!(jog.step(Dir::AzPlus, Some(&t)), Some((11.0, 20.0)));
        assert_eq!(jog.step(Dir::AzPlus, Some(&t)), Some((12.0, 20.0)));
        jog.view.step_deg = 0.5;
        assert_eq!(jog.step(Dir::ElMinus, Some(&t)), Some((12.0, 19.5)));
        assert_eq!(jog.view.step_target, Some((12.0, 19.5)));
    }

    #[test]
    fn a_rate_jog_forgets_the_target() {
        let mut jog = Jog::default();
        jog.go_to(1.0, 2.0);
        jog.press(Dir::AzPlus);
        assert_eq!(jog.view.step_target, None);
        jog.release(Dir::AzPlus);
        let t = telemetry(Mode::Manual, 1, Some((10.0, 20.0)));
        assert_eq!(jog.step(Dir::ElPlus, Some(&t)), Some((10.0, 21.0)));
    }

    #[test]
    fn step_origin_is_the_setpoint_else_the_measured_angle() {
        let t = telemetry(Mode::Manual, 1, Some((10.0, 20.0)));
        assert_eq!(step_origin(&t), Some((10.0, 20.0)));
        let t = telemetry(Mode::Hold, 1, None);
        assert_eq!(step_origin(&t), Some((100.25, 40.5)));
        assert_eq!(step_origin(&Telemetry::default()), None);
    }

    #[test]
    fn target_is_outdated_only_by_newer_non_manual_telemetry_elsewhere() {
        let target = (11.0, 20.0);
        let elsewhere = Some((50.0, 30.0));
        // Telemetry sampled before the step was accepted lags; it says nothing.
        let older = telemetry(Mode::Hold, 99, elsewhere);
        assert!(!step_target_outdated(target, Some(100), &older));
        // Still in flight: nothing to compare against yet.
        let newer = telemetry(Mode::Hold, 101, elsewhere);
        assert!(!step_target_outdated(target, None, &newer));
        // Manual: this app's own move, on its way to the target.
        let manual = telemetry(Mode::Manual, 101, elsewhere);
        assert!(!step_target_outdated(target, Some(100), &manual));
        // At the target: nothing else moved it.
        let there = telemetry(Mode::Hold, 101, Some((11.0, 20.0)));
        assert!(!step_target_outdated(target, Some(100), &there));
        assert!(step_target_outdated(target, Some(100), &newer));
        let track = telemetry(Mode::Trajectory, 101, elsewhere);
        assert!(step_target_outdated(target, Some(100), &track));
        // Hold after a stop: outputs off, no setpoint.
        let stopped = telemetry(Mode::Hold, 101, None);
        assert!(step_target_outdated(target, Some(100), &stopped));
    }

    #[test]
    fn telemetry_forgets_an_outdated_target_once_accepted() {
        let mut jog = Jog::default();
        let start = telemetry(Mode::Hold, 1, Some((10.0, 20.0)));
        jog.step(Dir::AzPlus, Some(&start));
        let moved = telemetry(Mode::Trajectory, 200, Some((50.0, 30.0)));
        jog.telemetry(&moved);
        assert_eq!(jog.view.step_target, Some((11.0, 20.0)));
        jog.target_accepted(100);
        jog.telemetry(&moved);
        assert_eq!(jog.view.step_target, None);
        assert_eq!(jog.step(Dir::AzPlus, Some(&moved)), Some((51.0, 30.0)));
    }

    #[test]
    fn prelude_stops_this_apps_track_or_aborts_a_foreign_one() {
        assert_eq!(
            move_prelude(Some(Mode::Trajectory), true),
            Prelude::StopOwnTrack
        );
        assert_eq!(move_prelude(Some(Mode::Hold), true), Prelude::StopOwnTrack);
        assert_eq!(
            move_prelude(Some(Mode::Trajectory), false),
            Prelude::AbortForeign
        );
        assert_eq!(move_prelude(Some(Mode::Manual), false), Prelude::Nothing);
        assert_eq!(move_prelude(Some(Mode::Fault), false), Prelude::Nothing);
        assert_eq!(move_prelude(None, false), Prelude::Nothing);
    }
}
