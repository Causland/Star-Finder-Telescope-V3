# Mount

The parts between the telescope tube and its stand, all 3D printed, plus the list of what to
measure before printing them. V2's telescope, stand and camera holder are used unchanged.

> [!WARNING]
> Nothing has been printed yet. Many sizes come from the V2 models or are guesses. Files whose
> name contains `UNMEASURED` depend on one of them: measure the real part first
> ([MEASURE.md](MEASURE.md)).

| Path | Contents |
| --- | --- |
| [`MEASURE.md`](MEASURE.md) | What still has to be measured, generated |
| `cad/measurements.toml` | Every real-world size, with where its value comes from |
| `cad/params.py` | The sizes the design chooses: axle position, travel, fits |
| `cad/parts/` | The printed parts, in Python with [build123d](https://build123d.readthedocs.io) |
| `cad/assembly.py` | The whole mount at any azimuth and elevation |
| `cad/out/` | Exported files, not in git |

## Set up and export

Needs Python 3.12. In `hardware/cad/`:

```sh
python3 -m venv .venv && .venv/bin/pip install -r requirements.txt
.venv/bin/python export.py              # every part, the assembly, pictures and the parts list
.venv/bin/python export.py cradle rail  # only these parts
./check.sh                              # all checks, about two minutes
```

`out/` then holds, for each part, an `.stl` for the slicer and a `.step` for other CAD programs.
`assembly.step` is the whole mount; it opens in SolidWorks and FreeCAD. The `mount-*.png` files
show it from several sides.

`check.sh` builds each part and checks that nothing collides over the whole travel, that the
weight stays over the rollers, that the screws fit and that the kits hold enough of them. CI runs
the same script.

## Change a measurement

1. Change the value in `cad/measurements.toml` and set its `source` to `"measured"`.
2. Run `.venv/bin/python measure.py`, `./check.sh` and `.venv/bin/python export.py`.

If a check fails, the design has to change before you print. The usual places are the constants
in `params.py`.

## Print

Print the four `coupon_*` parts first. They show which fits work on your printer; set the
`FIT_*` values in `params.py` and `fasteners.py` from them. On `coupon_holes`, one, two and
three dots mark the tight, middle and loose size.

The files are already turned the right way up. Only `switch_rail` (under the slotted wall) and
`ring_rear` (under the focus servo's arm) need supports.

| Part | Copies | Material | Notes |
| --- | --- | --- | --- |
| `base`, `azimuth_ring`, `turntable` | 1 each | PETG | 164 mm across |
| `center_post` | 1 | PETG | Its height sets how hard the rollers press |
| `center_spacer` | 1 | PETG | |
| `bearing_spacer` | 2 | PETG | |
| `arm_left`, `arm_right`, `brace` | 1 each | PETG | At least 5 walls: these decide how stiff it is |
| `sector`, `axle_spacer` | 1 each | PETG | |
| `pinion` | 2 | PETG | 0.12 mm layers |
| `cradle`, `rail` | 1 each | PETG | |
| `ring_front`, `cap_imu`, `ring_rear`, `cap` | 1 each | PETG | |
| `switch_rail`, `tray` | 1 each | PETG | |
| `tube_liner` | 4 | TPU | |
| `friction_pad` | 1 | TPU | |

`export.py` prints the total of screws, nuts, inserts and bearings, next to what the kits hold.
To buy: four **brass or nylon** M3x8 screws for the IMU boards, and eight M2x12 screws with four
nuts for the limit switches, unless V2's can be used again.

**No magnets anywhere on the mount, and no steel screws on the IMU platform.** They would
disturb the magnetometer.

## Assemble

Melt all brass inserts in first.

1. **Base.** Put the M5x40 center bolt through `base` from below: its head ends up inside the
   pipe. Clamp the base on the stand pipe with three M5x30, the pipe's end against its floor.
   Screw `azimuth_ring` on from below with six M3x12, and set `center_post` on the bolt.
2. **Turntable.** Put in the eight 624 bearings on M4x20 screws. Press in two 685 bearings with
   `center_spacer` between them. Screw the azimuth servo on from above, then a `pinion` on its
   horn from below. Do not put the turntable on the base yet.
3. **Arms.** Press two 685 bearings into each arm with a `bearing_spacer` between them. Bolt the
   elevation servo to the outside of `arm_right`, and a `pinion` onto its horn from the inside.
   Screw the two limit switches into their seats.
4. **Cradle.** Put the two M5x40 axle screws and the M5x20 stop screw in **from the inside, before
   the tube**: they cannot be reached later. The stop screw cuts its own thread in the `sector`.
   Screw the `sector` to the right side and slide `axle_spacer` on the left screw.
5. **Fork.** Put the arms on the axle screws, the stop screw's end in the curved slot. Join them
   with the `brace` (M4x30), then screw them to the turntable from below: two M6x20 and one
   M5x20 each. Tighten the axle nuts. Lower the turntable onto the center bolt so that the teeth
   mesh, and tighten the nut until it turns without rocking. Use thread lock. If it still rocks
   when the nut is tight, print `center_post` a little shorter; if it turns hard, a little taller.
6. **Tube.** Slide the `rail` through the cradle and screw on both lower ring halves. Line them
   with `tube_liner`, lay the tube in with the front ring against the black band at the lens,
   and close the caps. V2's coupling joins the focus servo's horn to the knob.
7. **Balance.** With the camera on and the friction screw loose, slide the rail until the tube
   stays level, then tighten the two M4x10 under the cradle. A few millimeters off is fine: the
   friction pad and the servo hold it. A telescope lighter than about 670 g may run out of slide.
8. **Friction.** Tighten the M3x16 on `arm_right` until the tube stays put without power at 0°,
   40° and 80°, and no further.
9. **Tray.** Screw `tray` on, then lay a roll of 40 US nickels (200 g, not magnetic) in its front
   channel as a counterweight. The battery and the ESP32 slide in from the left, with the USB
   port facing out. The flat place next to the ESP32 is for the GPS.

Leave a loop of cable at the elevation axle long enough for 90° of tilt, and lead it through the
hole in `arm_left`. The right-angle eyepiece must point up.
