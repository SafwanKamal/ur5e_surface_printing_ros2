# Path designer and `make_custom_path`

The Path tab's designer builds a path from editable numbers instead of fixed
presets, orients it, and previews it before anything touches ROS. Its geometry
lives in `surface_printing/path_builder.py`, which is pure Python. The GUI preview
and the `make_custom_path` executable both call it, so the preview matches the
CSV that is written.

## Conventions

- The path is designed in a local frame in millimetres. Its origin is the
  captured nozzle tip, so the first waypoint is always the tip. The planner
  requires the robot to start there; there is no automatic approach move.
- Local axes: `u` forward (lines, rows and lead-ins), `v` sideways, `w` build
  direction (tubes, helices and columns rise along `+w`).
- **Base plane** places the local frame: `xy` (flat, default), `xz` or `yz`
  (upright), matching the original planar generators. **Mirror** (`-1`) turns
  the design 180° in its plane.
- **Yaw / pitch / roll** then rotate the whole design about the tip around
  world Z, Y and X (applied in that order: `R = Rz(yaw)·Ry(pitch)·Rx(roll)`).
- By default (**Needle: captured**) every waypoint keeps the captured nozzle
  quaternion. A path that leaves the print plane (tube, helix, column tube, or any
  tilted design) is then only generated when the nozzle is within 15° of downward
  (`max_nozzle_tilt_deg`). **Needle: surface** sets the needle relative to the
  printed surface instead; see below.
- Limits: up to 100 000 intervals and a 250 mm span in any direction. Point
  spacing is 0.01–2 mm. Sizes are otherwise free, so circles larger than the
  old 100 mm limit are allowed. Robot reach and collisions are still checked
  by planning.

## Needle orientation relative to the printed surface

The printed surface is the design's local u-v plane (for tube, helix and column
shapes: the plate they stand on), after base plane and yaw/pitch/roll. Its normal
is taken on the side the nozzle already points from.

| Setting | Meaning |
|---|---|
| `needle_mode` | `captured` (default, unchanged behaviour) or `surface` |
| `needle_tilt_deg` | angle from perpendicular, −45..45 |
| `needle_reference` | `travel`: + leans the tip ahead of the motion (push), − behind (drag); `side`: + to the left of travel; `fixed`: toward `needle_azimuth_deg` in the surface (0 = design u axis) |
| `needle_turn_rate` | maximum needle rotation per mm of travel (°/mm, default 10) |
| `needle_smoothing_mm` | window for the travel direction (default 1 mm) |

The first waypoint keeps the captured orientation, because the planner requires
the robot to start at its first pose. The needle then turns toward the requested
angle no faster than the turn rate, so the first few millimetres are printed while
it settles (the preview reports the distance). The same limit smooths corners and
back-and-forth passes. Roll about the needle stays as close to the captured roll
as possible. A design that would turn the needle more than 60° from its captured
direction is refused. Wrist limits, collisions and joint speeds are still checked
by planning.

Tested on the mock stack: a 20° push line, a return to perpendicular, a −15° drag
circle and a square on a surface pitched 25° all planned, checked and rehearsed,
and the live nozzle angle at the end matched the request (20.00°, 0.00°, 15.00°,
25.00° from vertical).

## Shapes

| Shape | Parameters | Notes |
|---|---|---|
| line | length | along +u |
| rectangle, square | width, depth / width | closed; the tip is a corner |
| circle, arc | diameter (+ sweep) | the centre is diameter/2 along +u |
| polygon | diameter, sides | the tip is a vertex |
| spiral | inner/outer diameter, pitch | planar Archimedean |
| zigzag | width, depth, row spacing | serpentine raster fill |
| tube | diameter, height, pitch | same points as `make_tube_path` |
| lead_circle | lead-in, inner diameter, bead width | same as `make_lead_circle_path` |
| lead_helix | + height, pitch | same as `make_lead_helix_path` |
| column_tube | + overlap, column count | same as `make_column_tube_path`, keeps phase columns |
| waypoints | `u,v,w; u,v,w; …` | your own polyline; the tip is prepended |

All shapes also take point spacing and passes (closed shapes repeat; open ones
go back and forth). With no rotation, the tube, lead and column shapes produce
exactly the original generators' points (`tests/test_path_builder.py`).

## Command line

The GUI writes the design next to the output CSV as `<name>.request.json`. The
same file works from a terminal:

```bash
cat > /tmp/tilted_tube.json <<'JSON'
{"shape": "tube", "diameter": 10, "height": 2, "pitch": 0.5, "spacing": 0.25,
 "passes": 1, "plane": "xy", "direction": 1, "yaw": 45, "pitch_deg": 10, "roll": 0}
JSON
ros2 run surface_printing make_custom_path --ros-args \
  -p spec_path:=/tmp/tilted_tube.json -p output_path:=/tmp/tilted_tube.csv \
  -p simulation:=true
```

It writes the world-meter CSV (`line_id, point_index, x, y, z, qx, qy, qz, qw`,
plus `phase, column_index` for column tubes) and `<csv>.spec.json` with the
design, the captured start and quaternion. It commands no robot or pump motion.
In physical mode it requires the enabled, calibrated tool, as the tube
generators do.

## Planning and execution limits

- **Plan age:** `execute_surface_print` accepts plans up to `max_plan_age_sec`
  old (default 1200 s = 20 minutes, maximum 3600 s). The start state, scene,
  model hash and controller are still re-verified at execution, so this bound
  only limits drift between planning and running.
- **Duration budget:** this is the executor's runaway deadline
  (`min(budget, planned time + 5 s)`) and the basis of the pulse/volume budgets.
  It must be finite. The GUI sizes it from the saved plan by default (plan + 8 s)
  and accepts manual values up to 3600 s.
