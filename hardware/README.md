# Mount

The parts between the telescope tube and its stand, all 3D printed, plus the list of what to
measure before printing them. V2's telescope, stand and camera holder are used unchanged.

> [!WARNING]
> Nothing has been printed yet. Many sizes come from the V2 models or are guesses. Files whose
> name contains `UNMEASURED` depend on one of them: measure the real part first
> ([MEASURE.md](MEASURE.md)).

| Path | Contents |
| --- | --- |
| [`ASSEMBLY.pdf`](ASSEMBLY.pdf) | Picture booklet: how to put it together, and what each piece is for, generated |
| [`MEASURE.md`](MEASURE.md) | What still has to be measured, generated |
| `cad/measurements.toml` | Every real-world size, with where its value comes from |
| `cad/params.py` | The sizes the design chooses: axle position, travel, fits |
| `cad/parts/` | The printed parts, in Python with [build123d](https://build123d.readthedocs.io) |
| `cad/assembly.py` | The whole mount at any azimuth and elevation |
| `cad/details.py` | Every screw, nut, insert and bearing in its place |
| `cad/steps.py` | The order in which it goes together |
| `cad/printing.py` | Finds plastic that would print over air |
| `cad/out/` | Exported files, not in git |

## Set up and export

Needs Python 3.12. In `hardware/cad/`:

```sh
python3 -m venv .venv && .venv/bin/pip install -r requirements.txt
.venv/bin/python export.py              # every part, the assembly, pictures and the parts list
.venv/bin/python export.py cradle rail  # only these parts
./check.sh                              # all checks, a few minutes
```

`out/` then holds, for each part, an `.stl` for the slicer and a `.step` for other CAD programs.
`assembly.step` is the whole mount; it opens in SolidWorks and FreeCAD. The `mount-*.png` files
show it from several sides.

`check.sh` builds each part and checks that it prints without supports, that nothing collides
over the whole travel, that the weight stays over the rollers, that the screws fit and can be
reached, and that the kits hold enough of them. CI runs the same script.

## Change a measurement

1. Change the value in `cad/measurements.toml` and set its `source` to `"measured"`.
2. Run `.venv/bin/python measure.py`, `./check.sh`, `.venv/bin/python export.py` and
   `.venv/bin/python guide.py` (this one takes a few minutes).

If a check fails, the design has to change before you print. The usual places are the constants
in `params.py`.

## Print

Print the four `coupon_*` parts first. They show which fits work on your printer; set the
`FIT_*` values in `params.py` and `fasteners.py` from them. On `coupon_holes`, one, two and
three dots mark the tight, middle and loose size.

The files are already turned the right way up: turn supports off and do not rotate them. Use
0.2 mm layers, because the seats of some screw heads are drawn for that height. What still prints
over air is short: overhangs up to 1.5 mm, and bridges up to 26 mm, of which the longest is over
the servo opening of `ring_rear`. Keep the part fan on for it.

Everything prints in PETG. Use a brim for `cap` and `ring_rear`, which are tall and narrow, and for
the small spacers. `arm_right` is 194 mm long; a brim of 5 mm still fits on the bed.

| Part | Copies | Notes |
| --- | --- | --- |
| `base`, `azimuth_ring`, `turntable` | 1 each | 164 mm across |
| `center_post` | 1 | Its height sets how hard the rollers press |
| `bearing_spacer` | 3 | |
| `arm_left`, `arm_right`, `brace` | 1 each | At least 5 walls: these decide how stiff it is |
| `sector` | 1 | At least 5 walls: its peg is the solid stop |
| `pinion` | 2 | 0.12 mm layers |
| `cradle`, `rail` | 1 each | |
| `ring_front`, `cap_imu`, `ring_rear`, `cap` | 1 each | |
| `tray` | 1 | |

`export.py` prints the total of screws, nuts, inserts and bearings, next to what the kits hold.
To buy: four **brass or nylon** M3x8 screws for the IMU boards, and eight M2x12 screws with four
nuts for the limit switches, unless V2's can be used again. Also 1 mm felt or rubber tape with a
sticky back for the rings, and a hook-and-loop strap for the battery.

## Assemble

[ASSEMBLY.pdf](ASSEMBLY.pdf) shows one small action per picture and says what each piece is for.
Print it on A4 at 100 %: then the screws are drawn in their real size.

`cad/steps.py` holds the order of the steps. The checks follow it: at each step, every part must
get to its place, and a screwdriver or hex key must reach every screw. `cad/guide.py` draws the
booklet from the same list, with the words in `cad/guide_text.py`.

**No magnets anywhere on the mount, and no steel screws on the IMU platform.** They would
disturb the magnetometer.
