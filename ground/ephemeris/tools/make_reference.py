#!/usr/bin/env python3
"""Generate tests/data/skyfield_reference.csv, the independent reference for
the ephemeris crate (not run in CI; the CSV is committed).

Usage (in a scratch venv, network needed once for de440s.bsp):

    python3 -m venv venv && venv/bin/pip install skyfield
    SKYFIELD_DIR=<dir with de440s.bsp> venv/bin/python -I tools/make_reference.py > tests/data/skyfield_reference.csv

Every row is `(earth + topos).at(t).observe(body).apparent().altaz()` with
no refraction, from JPL DE440s, for 3 observers x 40 seeded random instants
in 2000-2100 x 6 bodies, then the same observers and instants for the
named stars (Polaris, Sirius, Vega, Arcturus, Canopus and every 10th star of
`tools/stars.csv`), each built as `Star(ra_hours=ra/15, dec_degrees=dec,
ra/dec_mas_per_year=pm, parallax_mas=0)` at the default J2000 epoch. Body rows
come first and are unchanged; star rows are appended, `body` = star name.

The instant in `utc_iso` is passed to Skyfield as UT1 (`ts.ut1`). The crate
treats UTC as UT1 (leap seconds keep them within 0.9 s); Skyfield instead
extrapolates UTC with no future leap seconds, which puts UT1 - UTC near
-27 s by 2100 and would turn the Earth several arcminutes away from where the
crate's convention puts it. Using UT1 keeps the comparison about the
ephemeris, not about unknowable future leap seconds.
"""

import csv
import os
import random
import sys
from datetime import datetime, timedelta, timezone

from skyfield.api import Loader, Star, wgs84

OBSERVERS = [(40.0, -100.0, 800.0), (51.5, -0.1, 20.0), (-33.9, 151.2, 50.0)]
BODIES = [
    ("Moon", "moon"),
    ("Mercury", "mercury"),
    ("Venus", "venus"),
    ("Mars", "mars barycenter"),
    ("Jupiter", "jupiter barycenter"),
    ("Saturn", "saturn barycenter"),
]
SEED = 20261221
COUNT = 40
NAMED = ["Polaris", "Sirius", "Vega", "Arcturus", "Canopus"]


def pick_stars():
    path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "stars.csv")
    with open(path) as f:
        rows = list(csv.DictReader(f))
    chosen = [r for r in rows if r["name"] in NAMED]
    chosen += [r for i, r in enumerate(rows) if i % 10 == 9 and r["name"] not in NAMED]
    return chosen


def main():
    load = Loader(os.environ.get("SKYFIELD_DIR", "."))
    ts = load.timescale()
    eph = load("de440s.bsp")
    earth = eph["earth"]

    rng = random.Random(SEED)
    start = datetime(2000, 1, 1, tzinfo=timezone.utc)
    span_s = int((datetime(2100, 1, 1, tzinfo=timezone.utc) - start).total_seconds())
    instants = sorted(start + timedelta(seconds=rng.randrange(span_s)) for _ in range(COUNT))

    stars = [
        (
            r["name"],
            Star(
                ra_hours=float(r["ra_deg"]) / 15.0,
                dec_degrees=float(r["dec_deg"]),
                ra_mas_per_year=float(r["pm_ra_mas_yr"]),
                dec_mas_per_year=float(r["pm_dec_mas_yr"]),
                parallax_mas=0.0,
            ),
        )
        for r in pick_stars()
    ]

    out = sys.stdout
    out.write("utc_iso,lat,lon,alt,body,az_deg,el_deg\n")
    times = [
        (w, ts.ut1(w.year, w.month, w.day, w.hour, w.minute, w.second)) for w in instants
    ]
    for when, t in times:
        for lat, lon, alt in OBSERVERS:
            site = earth + wgs84.latlon(lat, lon, elevation_m=alt)
            for name, key in BODIES:
                emit(out, site, t, when, lat, lon, alt, name, eph[key])
    for when, t in times:
        for lat, lon, alt in OBSERVERS:
            site = earth + wgs84.latlon(lat, lon, elevation_m=alt)
            for name, star in stars:
                emit(out, site, t, when, lat, lon, alt, name, star)


def emit(out, site, t, when, lat, lon, alt, name, target):
    alt_a, az_a, _ = site.at(t).observe(target).apparent().altaz()
    out.write(
        f"{when.strftime('%Y-%m-%dT%H:%M:%SZ')},{lat},{lon},{alt},"
        f"{name},{az_a.degrees:.6f},{alt_a.degrees:.6f}\n"
    )


if __name__ == "__main__":
    main()
