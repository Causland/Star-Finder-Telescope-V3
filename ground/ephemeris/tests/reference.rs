//! Checks against independent references: Meeus' worked examples and a
//! Skyfield/DE440s table (`tests/data/skyfield_reference.csv`, made by
//! `tools/make_reference.py`).

use ephemeris::{
    Body, Ephemeris, Horizontal, Meeus, Observer, Target, events, planets, separation_deg,
};
use std::collections::HashMap;
use std::time::{Duration, SystemTime, UNIX_EPOCH};

/// `YYYY-MM-DDTHH:MM:SSZ` → instant.
fn parse_utc(s: &str) -> SystemTime {
    let n = |r: std::ops::Range<usize>| s[r].parse::<i64>().unwrap();
    let (y, m, d) = (n(0..4), n(5..7), n(8..10));
    let secs = n(11..13) * 3600 + n(14..16) * 60 + n(17..19);
    // Days from civil (H. Hinnant).
    let y = if m <= 2 { y - 1 } else { y };
    let era = y.div_euclid(400);
    let yoe = y - era * 400;
    let doy = (153 * ((m + 9) % 12) + 2) / 5 + d - 1;
    let doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    let days = era * 146_097 + doe - 719_468;
    UNIX_EPOCH + Duration::from_secs((days * 86_400 + secs) as u64)
}

fn target(name: &str) -> Target {
    Target::find(name).unwrap()
}

#[test]
fn parse_utc_known_instants() {
    assert_eq!(parse_utc("1970-01-01T00:00:00Z"), UNIX_EPOCH);
    assert_eq!(
        parse_utc("2000-01-01T12:00:00Z"),
        UNIX_EPOCH + Duration::from_secs(946_728_000)
    );
    assert_eq!(
        parse_utc("2024-03-01T00:00:01Z"),
        UNIX_EPOCH + Duration::from_secs(1_709_251_201)
    );
}

#[test]
fn venus_meeus_example_33a() {
    // 1992-12-20 0h TD: RA 21h04m41.454s, Dec −18°53'16.84"
    let (ra, dec) = planets::apparent_ra_dec(Body::Venus, 2448976.5);
    assert!(
        (ra - 316.172725).abs() < 5.0 / 3600.0 && (dec + 18.888011).abs() < 5.0 / 3600.0,
        "ra {ra} dec {dec}"
    );
}

#[test]
fn matches_skyfield_reference() {
    let csv = include_str!("data/skyfield_reference.csv");
    let mut worst: HashMap<&str, f64> = HashMap::new();
    let mut rows = 0;
    for line in csv.lines().skip(1) {
        let f: Vec<&str> = line.split(',').collect();
        let obs = Observer {
            lat_deg: f[1].parse().unwrap(),
            lon_deg: f[2].parse().unwrap(),
            alt_m: f[3].parse().unwrap(),
        };
        let want = Horizontal {
            az_deg: f[5].parse().unwrap(),
            el_deg: f[6].parse().unwrap(),
        };
        let got = Meeus.topocentric(target(f[4]), parse_utc(f[0]), &obs);
        let sep = separation_deg(got, want) * 3600.0;
        let w = worst.entry(f[4]).or_default();
        *w = w.max(sep);
        rows += 1;
    }
    assert_eq!(rows, 2520);
    let mut names: Vec<_> = worst.keys().copied().collect();
    names.sort_unstable();
    for n in &names {
        println!("{n}: worst {:.1}″", worst[n]);
    }
    for b in Body::ALL {
        assert!(worst.contains_key(b.name()), "{} not checked", b.name());
    }
    assert!(worst.contains_key("Polaris"));
    let stars = names
        .iter()
        .filter(|n| matches!(target(n), Target::Star(_)))
        .count();
    assert!(stars >= 10, "only {stars} stars checked");
    for n in &names {
        assert!(worst[n] < 60.0, "{n} off by {}″", worst[n]);
    }
}

const DENVER: Observer = Observer {
    lat_deg: 39.7,
    lon_deg: -105.0,
    alt_m: 1600.0,
};

/// First whole second ≥ `from` (stepping 1 s) whose apparent el is below `el`.
/// Stops at the first hit, so callers start within a few hours of the event
/// to keep the debug-build test fast.
fn scan(body: Body, obs: &Observer, from: SystemTime, secs: u64, el: f64) -> Option<SystemTime> {
    (0..=secs)
        .map(|s| from + Duration::from_secs(s))
        .find(|&t| Meeus.apparent(body.into(), t, obs).el_deg < el)
}

#[test]
fn next_below_finds_moonset() {
    // Start with the Moon up and sinking (an hour or so before it sets), then
    // compare with a 1 s scan over the same 24 h window.
    let mut from = UNIX_EPOCH + Duration::from_secs(1_800_000_000);
    let el = |t| Meeus.apparent(Body::Moon.into(), t, &DENVER).el_deg;
    while !(el(from) > 10.0 && el(from + Duration::from_secs(600)) < el(from)) {
        from += Duration::from_secs(600);
    }
    let day = Duration::from_secs(86_400);
    let got =
        events::next_below(&Meeus, Body::Moon.into(), &DENVER, from, day, 0.0).expect("moonset");
    let want = scan(Body::Moon, &DENVER, from, 86_400, 0.0).expect("scan moonset");
    let diff = got
        .duration_since(want)
        .unwrap_or_else(|e| e.duration())
        .as_secs_f64();
    assert!(diff <= 1.0, "next_below off by {diff} s");
    // Not found when the window ends before the set.
    let short = want.duration_since(from).unwrap() - Duration::from_secs(5);
    assert_eq!(
        events::next_below(&Meeus, Body::Moon.into(), &DENVER, from, short, 0.0),
        None
    );
}

#[test]
fn next_below_finds_a_planet_crossing_a_raised_limit() {
    let mut from = UNIX_EPOCH + Duration::from_secs(1_900_000_000);
    let el = |t| Meeus.apparent(Body::Jupiter.into(), t, &DENVER).el_deg;
    while !(el(from) > 20.0 && el(from + Duration::from_secs(600)) < el(from)) {
        from += Duration::from_secs(600);
    }
    let day = Duration::from_secs(86_400);
    let got = events::next_below(&Meeus, Body::Jupiter.into(), &DENVER, from, day, 15.0).unwrap();
    let want = scan(Body::Jupiter, &DENVER, from, 86_400, 15.0).unwrap();
    let diff = got
        .duration_since(want)
        .unwrap_or_else(|e| e.duration())
        .as_secs_f64();
    assert!(diff <= 1.0, "next_below off by {diff} s");
}

#[test]
fn next_below_when_already_below_is_from() {
    let mut from = UNIX_EPOCH + Duration::from_secs(1_800_000_000);
    while Meeus.apparent(Body::Moon.into(), from, &DENVER).el_deg > -10.0 {
        from += Duration::from_secs(600);
    }
    let day = Duration::from_secs(86_400);
    assert_eq!(
        events::next_below(&Meeus, Body::Moon.into(), &DENVER, from, day, 0.0),
        Some(from)
    );
}

#[test]
fn next_above_finds_a_planet_climbing_past_a_limit() {
    let mut from = UNIX_EPOCH + Duration::from_secs(1_900_000_000);
    let el = |t| Meeus.apparent(Body::Jupiter.into(), t, &DENVER).el_deg;
    while !(el(from) > 5.0 && el(from) < 14.0 && el(from + Duration::from_secs(600)) > el(from)) {
        from += Duration::from_secs(600);
    }
    let day = Duration::from_secs(86_400);
    let got = events::next_above(&Meeus, Body::Jupiter.into(), &DENVER, from, day, 15.0).unwrap();
    // First whole second above the limit.
    let want = (0..=86_400)
        .map(|s| from + Duration::from_secs(s))
        .find(|&t| el(t) > 15.0)
        .unwrap();
    let diff = got
        .duration_since(want)
        .unwrap_or_else(|e| e.duration())
        .as_secs_f64();
    assert!(diff <= 1.0, "next_above off by {diff} s");
    // Never before the crossing.
    assert!(el(got) > 15.0, "{}", el(got));
}

#[test]
fn next_above_when_already_above_is_from() {
    let mut from = UNIX_EPOCH + Duration::from_secs(1_800_000_000);
    while Meeus.apparent(Body::Moon.into(), from, &DENVER).el_deg < 10.0 {
        from += Duration::from_secs(600);
    }
    let day = Duration::from_secs(86_400);
    assert_eq!(
        events::next_above(&Meeus, Body::Moon.into(), &DENVER, from, day, 0.0),
        Some(from)
    );
}

#[test]
fn next_above_is_none_for_a_limit_never_reached() {
    let from = UNIX_EPOCH + Duration::from_secs(1_900_000_000);
    let day = Duration::from_secs(86_400);
    assert_eq!(
        events::next_above(&Meeus, Body::Jupiter.into(), &DENVER, from, day, 89.0),
        None
    );
}
