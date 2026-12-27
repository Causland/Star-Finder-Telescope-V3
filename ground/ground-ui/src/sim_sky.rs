//! The sky for the simulated camera: the simulator knows where its tube points, and is told here
//! what is there.

use ephemeris::{Body, Ephemeris, Meeus, Observer, Target};
use std::io::Write;
use std::process::ChildStdin;
use std::time::{Duration, SystemTime};

/// Where the simulator's GPS says it is (`defaultScenario` in
/// `telescope/host/sim/src/scenario.cpp`).
const OBSERVER: Observer = Observer {
    lat_deg: 40.0,
    lon_deg: -100.0,
    alt_m: 800.0,
};

/// The sky turns by 0.004° in this time, about a pixel of the live view.
const PERIOD: Duration = Duration::from_secs(1);

/// The Moon's level in auto exposure, of 255.
const MOON_LEVEL: f64 = 200.0;
/// The level of a planet, and of a star of magnitude 0, in auto exposure: a guess. It is far above
/// 255, as the exposure is set by a picture that is mostly black.
const BRIGHT_LEVEL: f64 = 3000.0;

/// Diameter in degrees and level of `target`.
fn looks(target: Target) -> (f64, f64) {
    match target {
        Target::Body(Body::Moon) => (0.52, MOON_LEVEL),
        Target::Body(Body::Jupiter) => (0.011, BRIGHT_LEVEL),
        Target::Body(Body::Saturn | Body::Venus) => (0.005, BRIGHT_LEVEL),
        Target::Body(Body::Mercury | Body::Mars) => (0.002, BRIGHT_LEVEL),
        Target::Star(_) => {
            let magnitude = target.magnitude().unwrap_or_default();
            (0.0, BRIGHT_LEVEL * 10_f64.powf(-0.4 * magnitude))
        }
    }
}

/// The simulator's `sky` command for `now`: every target the app knows that is above the horizon.
fn sky_line(now: SystemTime) -> String {
    let mut line = String::from("sky");
    let targets = Body::ALL.map(Target::Body).into_iter();
    for target in targets.chain(Target::stars()) {
        let place = Meeus.apparent(target, now, &OBSERVER);
        if place.el_deg > 0.0 {
            let (diameter, level) = looks(target);
            line += &format!(
                " {:.4} {:.4} {diameter:.4} {level:.1}",
                place.az_deg, place.el_deg
            );
        }
    }
    line
}

/// Keeps the simulator's sky as it is now, in a thread of its own, until the simulator is gone.
pub fn feed(mut simulator: ChildStdin) {
    std::thread::spawn(move || {
        while writeln!(simulator, "{}", sky_line(SystemTime::now())).is_ok() {
            std::thread::sleep(PERIOD);
        }
    });
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_sky_holds_what_is_up() {
        let line = sky_line(SystemTime::now());
        let numbers: Vec<f64> = line
            .strip_prefix("sky ")
            .expect("something is up")
            .split(' ')
            .map(|number| number.parse().unwrap())
            .collect();
        assert_eq!(numbers.len() % 4, 0);
        // About half of the 100 stars.
        assert!(numbers.len() / 4 > 20, "{}", numbers.len());
        assert!(
            numbers
                .chunks(4)
                .all(|target| target[1] > 0.0 && target[3] > 0.0)
        );
    }
}
