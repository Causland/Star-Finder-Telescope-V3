//! Where to look for a target that is not in the picture.

use super::Shift;

/// How far apart the places are, on the sky, in degrees: the picture through the 20 mm eyepiece is
/// about 1.8° high, less the border that is not used, with some overlap.
pub const STEP_DEG: f64 = 1.3;
/// How far to look either way in azimuth, in degrees of the azimuth axis: the compass is what is
/// least sure, and an error of the heading is an error of this axis.
pub const AZ_REACH_DEG: f64 = 8.0;

/// The places to look at, for a target expected at `el_deg`: the expected place first, then those
/// beside it, near ones first and the two sides in turn, and last those above and below. Gravity
/// gives the elevation well, so the middle row nearly always has the target.
pub fn places(el_deg: f64) -> Vec<Shift> {
    let reach = AZ_REACH_DEG * el_deg.to_radians().cos();
    // At least one either way.
    let columns = ((reach / STEP_DEG).ceil() as i32).max(1);
    let columns: Vec<i32> = [0]
        .into_iter()
        .chain((1..=columns).flat_map(|column| [column, -column]))
        .collect();
    let place = |column: i32, row: f64| Shift {
        across: f64::from(column) * STEP_DEG,
        up: row * STEP_DEG,
    };
    let middle = columns.iter().map(|&column| place(column, 0.0));
    // Up and down in turn, which keeps the moves short.
    let outer = columns.iter().enumerate().flat_map(|(i, &column)| {
        let first = if i % 2 == 0 { 1.0 } else { -1.0 };
        [place(column, first), place(column, -first)]
    });
    middle.chain(outer).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn looks_beside_the_expected_place_first() {
        let places = places(40.0);
        assert_eq!(places[0], Shift::default());
        let far = |place: &Shift| place.across.abs();
        let (middle, outer) = places.split_at(places.len() / 3);
        assert!(middle.iter().all(|place| place.up == 0.0));
        assert!(outer.iter().all(|place| place.up != 0.0));
        for part in [middle, outer] {
            assert!(part.is_sorted_by(|a, b| far(a) <= far(b)));
            let widest = part.iter().map(far).fold(0.0, f64::max);
            assert!(widest >= AZ_REACH_DEG * 40.0_f64.to_radians().cos());
        }
        // Every place is there once.
        for (i, a) in places.iter().enumerate() {
            assert!(!places[..i].contains(a), "{a:?}");
        }
    }

    #[test]
    fn a_high_target_needs_fewer_places() {
        assert!(places(75.0).len() < places(20.0).len());
        assert_eq!(places(90.0).len(), 9);
    }
}
