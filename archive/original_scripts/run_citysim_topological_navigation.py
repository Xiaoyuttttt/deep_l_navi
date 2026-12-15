"""Image-topology-guided NaviBridger rollout in original Gazebo CitySim.

The route is built offline from Gazebo RGB. This is a hybrid diagnostic runner:
Gazebo yaw currently affects online turning and heading control. Its results
must not be reported as pure-RGB navigation.
"""
import argparse
import json
import math
import subprocess
import time
from collections import deque
from pathlib import Path

import numpy as np
from PIL import Image, ImageStat
import yaml

from topological_navigation import Node, RouteFollower, TopologicalRoute


ROOT = Path(__file__).resolve().parents[1]
RUNTIME = ROOT / 'citysim_runtime'
INSIDE = RUNTIME / 'rootfs/tmp'
POSE_FILE = INSIDE / 'jackal_pose.txt'
RGB_FILE = INSIDE / 'jackal_rgb.ppm'
COMMAND_FILE = INSIDE / 'jackal_cmd.txt'
PROBE_RGB = INSIDE / 'citysim_rgb.ppm'
OVERHEAD_RGB = INSIDE / 'citysim_overhead.ppm'
PROOT = RUNTIME / 'proot/usr/bin/proot'


def gz_model(*arguments):
    return subprocess.run([
        str(PROOT), '-0', '-r', str(RUNTIME / 'rootfs'),
        '-b', '/dev', '-b', '/proc', '-b', '/sys',
        '-b', f'{ROOT}:/workspace', '-w', '/', 'gz', 'model', *arguments,
    ], check=True, text=True, capture_output=True, timeout=60)


def pose():
    deadline = time.monotonic() + 30
    while time.monotonic() < deadline:
        try:
            values = [float(x) for x in POSE_FILE.read_text().split()]
            if len(values) == 5:
                return values
        except (OSError, ValueError):
            pass
        time.sleep(.05)
    raise TimeoutError('No Jackal pose from Gazebo plugin')


def teleport(node):
    before = pose()[0]
    gz_model('-m', 'navibridger_jackal', '-x', str(node.x), '-y', str(node.y),
             '-z', '5.1335', '-R', '0', '-P', '0', '-Y', str(node.yaw))
    issued = time.time_ns()
    deadline = time.monotonic() + 60
    while time.monotonic() < deadline:
        current = pose()
        yaw_error = (current[4] - node.yaw + math.pi) % (2 * math.pi) - math.pi
        if (current[0] - before > 1.0 and
                math.hypot(current[1] - node.x, current[2] - node.y) < .25 and
                abs(yaw_error) < .15 and RGB_FILE.exists() and
                RGB_FILE.stat().st_mtime_ns > issued):
            return current
        time.sleep(.05)
    raise TimeoutError('Jackal teleport did not settle')


def save_rgb(path):
    image = Image.open(RGB_FILE).convert('RGB')
    if image.size != (320, 240) or max(ImageStat.Stat(image).stddev) < 10:
        raise ValueError('Invalid Gazebo Jackal RGB')
    image.save(path)


def save_updated_camera(source, path, move_arguments):
    gz_model(*move_arguments)
    issued = time.time_ns()
    deadline = time.monotonic() + 40
    while time.monotonic() < deadline:
        if source.exists() and source.stat().st_mtime_ns > issued:
            try:
                image = Image.open(source).convert('RGB')
                if image.size == (320, 240) and max(ImageStat.Stat(image).stddev) > 10:
                    image.save(path)
                    return
            except OSError:
                pass
        time.sleep(.1)
    raise TimeoutError(f'No camera frame: {source}')


def ensure_overhead_camera():
    sdf = INSIDE / 'navibridger_overhead_probe.sdf'
    sdf.write_text('''<sdf version="1.6"><model name="navibridger_overhead_probe">
      <static>true</static><pose>0 0 15 0 0 0</pose><link name="camera_mount">
      <sensor name="down_rgb" type="camera"><pose>0 0 0 0 1.57079632679 0</pose>
      <always_on>true</always_on><update_rate>5</update_rate><camera>
      <horizontal_fov>1.57079632679</horizontal_fov>
      <image><width>320</width><height>240</height><format>R8G8B8</format></image>
      <clip><near>0.1</near><far>100</far></clip></camera>
      <plugin name="navibridger_overhead_capture" filename="libNaviCameraCapture.so">
      <output>/tmp/citysim_overhead.ppm</output></plugin></sensor></link></model></sdf>''')
    gz_model('-m', 'navibridger_overhead_probe', '-d')
    gz_model('-m', 'navibridger_overhead_probe', '-f', '/tmp/' + sdf.name)


def capture_views(current, step, out):
    x, y, z, yaw = current[1:]
    third = out / f'third_person_{step:04d}.png'
    overhead = out / f'overhead_{step:04d}.png'
    save_updated_camera(PROBE_RGB, third, [
        '-m', 'navibridger_rgb_probe',
        '-x', str(x - 2.5 * math.cos(yaw)),
        '-y', str(y - 2.5 * math.sin(yaw)), '-z', str(z + 1.7),
        '-R', '0', '-P', '.38', '-Y', str(yaw)])
    save_updated_camera(OVERHEAD_RGB, overhead, [
        '-m', 'navibridger_overhead_probe', '-x', str(x), '-y', str(y),
        '-z', str(z + 8), '-R', '0', '-P', '0', '-Y', '0'])
    return {'step': step, 'first_person': f'frame_{step:04d}.png',
            'third_person': third.name, 'overhead': overhead.name}


def drive(linear, angular, duration=.5):
    before = pose()
    COMMAND_FILE.write_text(f'{linear:.6f} {angular:.6f}\n')
    try:
        deadline = time.monotonic() + 30
        while time.monotonic() < deadline:
            current = pose()
            if current[0] - before[0] >= duration:
                return current
            time.sleep(.02)
        raise TimeoutError('Gazebo clock did not advance')
    finally:
        COMMAND_FILE.write_text('0 0\n')


def ask(worker, request):
    worker.stdin.write(json.dumps(request) + '\n')
    worker.stdin.flush()
    while True:
        line = worker.stdout.readline()
        if not line:
            raise RuntimeError('NaviBridger worker exited')
        if line.startswith('ERROR '):
            raise RuntimeError(line.strip())
        if line.startswith('RESULT '):
            return json.loads(line[7:])


def lane_center_px(image_path):
    """Return the yellow centerline position in the lower forward view, if visible."""
    array = np.asarray(Image.open(image_path).convert('RGB'), dtype=np.int16)
    red, green, blue = [array[145:225, :, channel] for channel in range(3)]
    mask = ((red > 90) & (green > 75) & (blue < 120) &
            (red * 5 > green * 4) & (green * 4 > blue * 5))
    _, xs = np.where(mask)
    xs = xs[(xs > 30) & (xs < 290)]
    return float(np.median(xs)) if len(xs) >= 80 else None


def angle_error(target, actual):
    return (target - actual + math.pi) % (2 * math.pi) - math.pi


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--topomap', type=Path, default=ROOT /
                        'outputs/citysim_topomap/jackal_route/topomap.json')
    parser.add_argument('--output', type=Path, default=ROOT /
                        'outputs/citysim_topological_navigation/first_run')
    parser.add_argument('--max-steps', type=int, default=1000)
    parser.add_argument('--seed', type=int, default=0)
    parser.add_argument('--view-every', type=int, default=25)
    parser.add_argument('--lane-assist', action=argparse.BooleanOptionalAction,
                        default=True)
    parser.add_argument('--resume', action='store_true',
                        help='Continue from the robot pose and summary in --output')
    parser.add_argument('--later-turn-delay-m', type=float, default=1.9,
                        help='Extra commanded travel before turns after the first')
    parser.add_argument('--diagnostic-log', action='store_true',
                        help='Save full per-inference tensors and telemetry; does not change control')
    args = parser.parse_args()
    robot_config = yaml.safe_load((ROOT / 'NaiviBridger/deployment/config/robot.yaml').read_text())
    official_action_scale = 3 * robot_config['max_v'] / robot_config['frame_rate']
    metadata = json.loads(args.topomap.read_text())
    nodes = [Node(Path(n['image']), n['x'], n['y'], n['yaw'])
             for n in metadata['nodes']]
    route = TopologicalRoute(nodes, [tuple(e) for e in metadata['edges']]).shortest_path(
        metadata['start_node'], metadata['goal_node'])
    route_distance = [0.0]
    for a, b in zip(route, route[1:]):
        route_distance.append(route_distance[-1] + math.hypot(
            nodes[a].x - nodes[b].x, nodes[a].y - nodes[b].y))
    turns = [i for i in range(1, len(route)) if abs(angle_error(
        nodes[route[i]].yaw, nodes[route[i-1]].yaw)) > .6]
    follower = RouteFollower(route, radius=5, subgoal_offset=3,
                           arrival_distance=2.5)
    out = args.output.resolve()
    out.mkdir(parents=True, exist_ok=True)
    COMMAND_FILE.write_text('0 0\n')
    if args.resume:
        previous = json.loads((out / 'summary.json').read_text())
        if previous['topomap'] != str(args.topomap.resolve()):
            raise ValueError('Resume topomap does not match previous run')
        records = previous['records']
        views = previous['views']
        step_offset = len(records)
        follower.cursor = route.index(records[-1]['localized_node']) if records else 0
        commanded_distance = records[-1]['commanded_distance_m'] if records else 0.0
        completed_turns = {r['turn_node'] for r in records if 'turn_node' in r}
        frame_paths = [str(out / f'frame_{i:04d}.png')
                       for i in range(max(0, step_offset-3), step_offset+1)]
        history = deque(([frame_paths[0]] * (4-len(frame_paths)) + frame_paths),
                        maxlen=4)
    else:
        gz_model('-m', 'navibridger_jackal', '-d')
        gz_model('-m', 'navibridger_jackal', '-f', '/tmp/navibridger_jackal.sdf')
        teleport(nodes[route[0]])
        start_frame = out / 'frame_0000.png'
        save_rgb(start_frame)
        history = deque([str(start_frame)] * 4, maxlen=4)
        views = []
        records = []
        step_offset = 0
        commanded_distance = 0.0
        completed_turns = set()
    if args.view_every > 0:
        ensure_overhead_camera()
        if not args.resume:
            try:
                views.append(capture_views(pose(), 0, out))
            except (OSError, TimeoutError, subprocess.SubprocessError) as error:
                print(f'VIEW_ERROR step=0 {error}', flush=True)
    worker_log = (out / 'worker_stderr.log').open('w')
    worker = subprocess.Popen([str(ROOT / 'scripts/run_python.sh'),
                               str(ROOT / 'scripts/navibridger_topology_worker.py')],
                              stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                              stderr=worker_log, text=True, bufsize=1)
    diagnostic_file = (out / 'inference_diagnostics.jsonl').open('a') if args.diagnostic_log else None
    goal = nodes[route[-1]]
    status = 'max_steps'
    uncertain_steps = 0
    view_errors = []
    try:
        for step in range(step_offset, args.max_steps):
            current = pose()
            goal_distance = math.hypot(current[1] - goal.x, current[2] - goal.y)
            due_turn = next((i for i in turns if i not in completed_turns and
                             commanded_distance >= route_distance[i] * 1.03 +
                             (args.later_turn_delay_m if i != turns[0] else 0.0)), None)
            if due_turn is not None:
                target = nodes[route[due_turn]].yaw
                for _ in range(40):
                    error = angle_error(target, pose()[4])
                    if abs(error) < .05:
                        break
                    drive(0.0, max(-.4, min(.4, 1.2 * error)), .5)
                else:
                    status = 'turn_failed'
                    break
                after = pose()
                frame = out / f'frame_{step+1:04d}.png'
                save_rgb(frame)
                history = deque([str(frame)] * 4, maxlen=4)
                completed_turns.add(due_turn)
                uncertain_steps = 0
                record = {
                    'step': step, 'sim_time': after[0], 'x': after[1],
                    'y': after[2], 'yaw': after[4],
                    'localized_node': route[follower.cursor],
                    'subgoal_node': route[due_turn],
                    'turn_node': due_turn, 'predicted_distances': {},
                    'linear_cmd': 0.0, 'angular_cmd': 0.0,
                    'lane_center_px': None, 'lane_correction': 0.0,
                    'commanded_distance_m': commanded_distance,
                    'goal_distance_m': math.hypot(after[1]-goal.x,
                                                  after[2]-goal.y),
                    'frame': frame.name,
                }
                records.append(record)
                print('TURN', json.dumps(record), flush=True)
                continue
            # The motor speed and elapsed command time bound reachable nodes.
            # This uses neither Gazebo pose nor goal coordinates for localization.
            max_position = max(i for i, d in enumerate(route_distance)
                               if d <= commanded_distance + 4.0)
            candidates = {str(i): str(nodes[i].image)
                          for i in follower.candidates(max_position)}
            observation_paths = list(history)
            inference_started = time.perf_counter()
            # Distances and trajectory are evaluated in a single model pass.
            initial_subgoal = route[min(len(route)-1, follower.cursor+3)]
            preliminary = ask(worker, {
                'observations': observation_paths, 'candidates': candidates,
                'subgoal_id': initial_subgoal,
                'subgoal_image': str(nodes[initial_subgoal].image),
                'seed': args.seed + step,
                'diagnostics': args.diagnostic_log,
            })
            predicted = {int(k): v for k, v in preliminary['distances'].items()}
            localized, subgoal, visual_arrival = follower.update(
                predicted, max_position)
            nearest_prediction = min(predicted.values())
            uncertain_steps = uncertain_steps + 1 if nearest_prediction > 8.0 else 0
            if uncertain_steps >= 25:
                status = 'visual_localization_lost'
                break
            if visual_arrival:
                status = 'visual_arrival'
                break
            # Requery trajectory only if localization changed the target node.
            result = preliminary
            second_query = None
            if initial_subgoal != subgoal:
                result = ask(worker, {
                    'observations': observation_paths, 'candidates': {str(subgoal): str(nodes[subgoal].image)},
                    'subgoal_id': subgoal, 'subgoal_image': str(nodes[subgoal].image),
                    'seed': args.seed + step,
                    'diagnostics': args.diagnostic_log,
                })
                second_query = result
            inference_seconds = time.perf_counter() - inference_started
            waypoint = (np.asarray(result['waypoints'][1], dtype=float) * official_action_scale).tolist()
            bearing = math.atan2(waypoint[1], max(.01, waypoint[0]))
            lane_px = lane_center_px(history[-1]) if args.lane_assist else None
            lane_correction = 0.0
            if lane_px is not None and abs(bearing) < .35:
                lane_correction = max(-.25, min(.25,
                    -.8 * (lane_px - 150.0) / 160.0))
            heading_error = angle_error(nodes[subgoal].yaw, current[4])
            same_segment = abs(angle_error(nodes[subgoal].yaw,
                                           nodes[localized].yaw)) < .6
            heading_recovery = (same_segment and nearest_prediction > 5.0 and
                                abs(heading_error) > .04)
            if heading_recovery:
                angular = max(-.4, min(.4, 1.2 * heading_error))
                linear = .12
            else:
                heading_assist = .5 * heading_error if same_segment else 0.0
                angular = max(-.4, min(.4, 1.2 * bearing + lane_correction +
                                        heading_assist))
                linear = .22 if abs(bearing) < .5 else .08
            after = drive(linear, angular)
            if diagnostic_file:
                diagnostic_file.write(json.dumps({
                    'sim_time_observation': current[0],
                    'sim_time_after_control': after[0],
                    'step': step, 'observation_rgb': observation_paths,
                    'candidate_node_ids': [int(x) for x in candidates],
                    'candidate_goal_rgb': candidates,
                    'dist_pred_net': preliminary['distances'],
                    'closest_node': localized, 'subgoal_idx': subgoal,
                    'subgoal_rgb': str(nodes[subgoal].image),
                    'goal_switch_reason': ('RouteFollower.update changed subgoal after local distance comparison'
                         if subgoal != initial_subgoal else 'unchanged after distance comparison'),
                    'preliminary_network': preliminary.get('diagnostics'),
                    'selected_network': result.get('diagnostics'),
                    'required_second_query': second_query is not None,
                    'inference_wall_seconds': inference_seconds,
                    'coordinate_transform': {'actual_action_scale': official_action_scale,
                        'action_scale_formula': '3 * max_v / frame_rate',
                        'actual_world_transform': 'none for control',
                        'bearing_formula': 'atan2(selected_waypoint_y_m, max(0.01, selected_waypoint_x_m))'},
                    'controller_target_local': waypoint,
                    'controller_bearing_rad': bearing,
                    'linear_cmd_mps': linear, 'angular_cmd_radps': angular,
                    'control_duration_requested_sim_seconds': 0.5,
                    'ground_truth_evaluation_only': {'before': current, 'after': after},
                }) + '\n')
                diagnostic_file.flush()
            commanded_distance += linear * .5
            frame = out / f'frame_{step+1:04d}.png'
            save_rgb(frame)
            history.append(str(frame))
            if args.view_every > 0 and (step + 1) % args.view_every == 0:
                try:
                    views.append(capture_views(after, step + 1, out))
                except (OSError, TimeoutError, subprocess.SubprocessError) as error:
                    view_errors.append({'step': step+1, 'error': str(error)})
                    print(f'VIEW_ERROR step={step+1} {error}', flush=True)
            record = {
                'step': step, 'sim_time': after[0], 'x': after[1], 'y': after[2],
                'yaw': after[4], 'localized_node': localized, 'subgoal_node': subgoal,
                'visual_arrival': visual_arrival, 'predicted_distances': predicted,
                'linear_cmd': linear, 'angular_cmd': angular,
                'lane_center_px': lane_px, 'lane_correction': lane_correction,
                'heading_error': heading_error,
                'heading_recovery': heading_recovery,
                'commanded_distance_m': commanded_distance,
                'goal_distance_m': math.hypot(after[1]-goal.x, after[2]-goal.y),
                'frame': frame.name,
            }
            records.append(record)
            if step % 10 == 0:
                print(json.dumps(record), flush=True)
    except KeyboardInterrupt:
        status = 'interrupted'
    finally:
        COMMAND_FILE.write_text('0 0\n')
        worker.stdin.close()
        worker.wait(timeout=30)
        worker_log.close()
        if diagnostic_file:
            diagnostic_file.close()
        final_pose = pose()
        successful = math.hypot(final_pose[1]-goal.x,
                                final_pose[2]-goal.y) < 1.0
        summary = {
            'scene': 'original Gazebo CitySim simple_city.world',
            'local_network': 'released NaviBridger Gaussian prior and weights',
            'high_level': 'NoMaD-inspired image topological localization and subgoal selection',
            'obstacles': {'added': 'none',
                          'scene': 'original CitySim static/parked models'},
            'topomap': str(args.topomap.resolve()), 'route_nodes': route,
            'start_xy_m': [nodes[route[0]].x, nodes[route[0]].y],
            'goal_xy_m': [goal.x, goal.y], 'goal_coordinates_provisional': True,
            'success_threshold_m': 1.0, 'status': status, 'steps': len(records),
            'success': successful, 'episodes': 1,
            'successes': int(successful), 'success_rate': float(successful),
            'lane_assist': args.lane_assist,
            'later_turn_delay_m': args.later_turn_delay_m,
            'views': views,
            'view_errors': view_errors,
            'records': records,
        }
        (out / 'summary.json').write_text(json.dumps(summary, indent=2))
        print('SUMMARY', json.dumps({k: summary[k] for k in
              ['status', 'steps', 'start_xy_m', 'goal_xy_m']}), flush=True)


if __name__ == '__main__':
    main()
