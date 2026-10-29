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
- The nozzle orientation is never changed. Every waypoint keeps the captured
  quaternion, which the planner and executor already require at the start. A
  path that leaves the print plane (tube, helix, column tube, or any tilted
  design) is only generated when the nozzle is within 15° of downward
  (`max_nozzle_tilt_deg`).
- Limits: up to 100 000 intervals and a 250 mm span in any direction. Point
  spacing is 0.01–2 mm. Sizes are otherwise free, so circles larger than the
  old 100 mm limit are allowed. Robot reach and collisions are still checked
  by planning.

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
