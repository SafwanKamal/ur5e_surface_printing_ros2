"""Capture the current nozzle pose and write a parametric, orientable path CSV.

The path is described by a JSON spec (see path_builder) written by the GUI or by
hand. The first waypoint is the captured tip, every waypoint keeps the captured
nozzle orientation, and this command never moves the robot or starts the pump.
"""
import csv
import json
import math
from pathlib import Path

import rclpy
from moveit_msgs.srv import GetPositionFK

from .common import WorkNode
from .demo_safety import live_model, validate_tube_tool
from .path_builder import build, needle_parameters, resolve_goto, validate_goto, world_poses
from .tube_geometry import normalized_orientation


def run(node):
    spec_path = node.parameter('spec_path', '')
    output = Path(node.parameter('output_path', '/tmp/custom_path.csv'))
    simulation = bool(node.parameter('simulation', False))
    max_tilt = float(node.parameter('max_nozzle_tilt_deg', 15.0))
    if not spec_path:
        raise ValueError('Set spec_path to a path-spec JSON file')
    if not math.isfinite(max_tilt) or not 0 < max_tilt <= 45:
        raise ValueError('max_nozzle_tilt_deg must be in (0, 45]')
    spec = json.loads(Path(spec_path).read_text())
    requested = spec
    # A move spec ({'target_world_m': ...}) is resolved against the captured tip below;
    # validate everything that does not need live state first.
    goto = 'target_world_m' in spec
    if goto:
        target, _ = validate_goto(spec)
        build(resolve_goto(spec, (target[0], target[1], target[2] + 0.001)))
    else:
        build(spec)
    needle_parameters(spec)  # validate needle settings before touching live state
    xml, _ = live_model(node)
    validate_tube_tool(xml, simulation=simulation)
    client = node.create_client(GetPositionFK, '/compute_fk')
    if not client.wait_for_service(timeout_sec=5):
        raise RuntimeError('MoveIt /compute_fk unavailable')
    joints = node.fresh_joints()
    required = {f'{name}_joint' for name in
                ('shoulder_pan', 'shoulder_lift', 'elbow', 'wrist_1', 'wrist_2', 'wrist_3')}
    if not required.issubset(joints.name) or not all(math.isfinite(v) for v in joints.position):
        raise RuntimeError('Missing or invalid arm joints in live state')
    stamp = joints.header.stamp.sec * 1000000000 + joints.header.stamp.nanosec
    age = (node.get_clock().now().nanoseconds - stamp) / 1e9
    if stamp <= 0 or not -0.1 <= age <= 0.5:
        raise RuntimeError('Joint state timestamp is stale or incompatible with the node clock')
    request = GetPositionFK.Request()
    request.header.frame_id = 'world'
    request.fk_link_names = ['probe_tcp']
    request.robot_state.joint_state = joints
    request.robot_state.is_diff = True
    result = node.wait(client.call_async(request))
    if result.error_code.val != 1 or len(result.pose_stamped) != 1:
        raise RuntimeError('FK failed for probe_tcp in world')
    if result.pose_stamped[0].header.frame_id != 'world':
        raise RuntimeError('FK returned an unexpected coordinate frame')
    pose = result.pose_stamped[0].pose
    start = tuple(getattr(pose.position, a) for a in 'xyz')
    q = normalized_orientation(tuple(getattr(pose.orientation, a) for a in 'xyzw'))
    zz = 1 - 2 * (q[0]**2 + q[1]**2)
    tilt = math.degrees(math.acos(max(-1., min(1., -zz))))
    # With a fixed (captured) needle, paths that leave the print plane need it pointing
    # down. In surface mode the needle is set relative to the surface instead and the
    # builder limits how far it may turn from the captured direction.
    if goto:
        spec = resolve_goto(spec, start)
    _, _, preview = build(spec)
    surface_mode = spec.get('needle_mode', 'captured') == 'surface'
    if preview['needs_downward'] and not surface_mode and tilt > max_tilt:
        raise RuntimeError(f'Nozzle is {tilt:.1f} degrees from downward; this path leaves the '
                           f'print plane and needs it within {max_tilt:g} degrees. Reorient and recapture.')
    points, quats, phases, info = world_poses(spec, start, q)
    output.parent.mkdir(parents=True, exist_ok=True)
    with output.open('w', newline='') as handle:
        writer = csv.writer(handle)
        header = ['line_id', 'point_index', 'x', 'y', 'z', 'qx', 'qy', 'qz', 'qw']
        writer.writerow(header + (['phase', 'column_index'] if phases else []))
        for i, (point, orientation) in enumerate(zip(points, quats)):
            writer.writerow([0, i, *point, *orientation] + (list(phases[i]) if phases else []))
    Path(str(output) + '.spec.json').write_text(json.dumps(
        {'spec': spec, 'request': requested, 'start_m': start, 'quaternion': q, 'nozzle_tilt_deg': tilt,
         'needle': {k: v for k, v in info.items() if k.startswith('needle_')},
         'points': info['points'], 'length_mm': info['length_mm']}, indent=2))
    if goto:
        node.get_logger().info(f'MOVE TARGET world m={list(requested["target_world_m"])}; '
                               f'clearance={requested.get("clearance_mm", 10)} mm')
    node.get_logger().info(
        f'PATH ONLY: {output}; shape={spec.get("shape")}; {info["points"]} points; '
        f'length={info["length_mm"]:.2f} mm; extent mm={[round(v, 2) for v in info["extent_mm"]]}; '
        f'plane={spec.get("plane", "xy")} yaw={spec.get("yaw", 0)} pitch={spec.get("pitch_deg", 0)} '
        f'roll={spec.get("roll", 0)} deg; start={start}; captured quaternion={q}; nozzle tilt={tilt:.1f} deg; '
        + (f'needle {spec.get("needle_tilt_deg", 0)} deg from perpendicular ({spec.get("needle_reference", "travel")}), '
           f'reached after {info.get("needle_settle_mm") or 0:.1f} mm, max turn {info.get("needle_max_turn_deg", 0):.1f} deg. '
           if info.get('needle_mode') == 'surface' else 'needle orientation fixed as captured. ') +
        'No robot/pump motion commanded.')


def main(args=None):
    rclpy.init(args=args)
    node = WorkNode('make_custom_path')
    try:
        run(node)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
