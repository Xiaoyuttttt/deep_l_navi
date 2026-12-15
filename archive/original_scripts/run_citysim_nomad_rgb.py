"""Online CitySim RGB-only NaviBridger navigation with NoMaD node selection.

Gazebo pose is used to spawn at the specified start, time the motor command,
position recording-only cameras, and evaluate the result. It never affects
candidate search, subgoal choice, action generation, or motor commands.
"""
import argparse
import json
import math
import subprocess
import time
from collections import deque
from pathlib import Path

import numpy as np
import yaml

from nomad_node_selector import NomadNodeSelector, MonotonicSubgoalSelector
from run_citysim_topological_navigation import (
    COMMAND_FILE, Node, capture_views, drive, ensure_overhead_camera,
    gz_model, pose, save_rgb, teleport,
)

ROOT = Path(__file__).resolve().parents[1]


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


def official_pd(point, max_v, max_w, dt):
    """NoMaD pd_controller.py two-coordinate branch; point is in meters."""
    dx, dy = point
    if abs(dx) < 1e-8:
        v, w = 0., float(np.sign(dy)) * math.pi / (2 * dt)
    else:
        v, w = dx / dt, math.atan(dy / dx) / dt
    return float(np.clip(v, 0, max_v)), float(np.clip(w, -max_w, max_w))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--topomap', type=Path, default=ROOT / 'outputs/citysim_continuous_topomap_no_dynamic_agents/nomad_style_dt1_r1p5/topomap.json')
    parser.add_argument('--output', type=Path, default=ROOT / 'outputs/citysim_nomad_rgb_online_01')
    parser.add_argument('--max-steps', type=int, default=600)
    parser.add_argument('--control-seconds', type=float, default=.75)
    parser.add_argument('--view-every', type=int, default=4)
    parser.add_argument('--seed', type=int, default=0)
    parser.add_argument('--monotonic-subgoal', action='store_true',
                        help='Apply max(previous_subgoal, raw_subgoal) after original NoMaD selection')
    args = parser.parse_args()
    out = args.output.resolve()
    if out.exists() and list(out.glob('frame_*.png')):
        raise FileExistsError(f'Output already contains frames: {out}')
    out.mkdir(parents=True, exist_ok=True)
    metadata = json.loads(args.topomap.read_text())
    nodes = metadata['nodes']
    selector = (MonotonicSubgoalSelector if args.monotonic_subgoal else NomadNodeSelector)(
        len(nodes)-1, radius=4, close_threshold=3.)
    robot = yaml.safe_load((ROOT / 'NaiviBridger/deployment/config/robot.yaml').read_text())
    action_scale = 3 * robot['max_v'] / robot['frame_rate']
    dt = 1 / robot['frame_rate']
    gz_model('-m', 'navibridger_jackal', '-d')
    gz_model('-m', 'navibridger_jackal', '-f', '/tmp/navibridger_jackal.sdf')
    start = nodes[0]['offline_ground_truth']
    teleport(Node(Path('unused'), start['x'], start['y'], start['yaw']))
    drive(0, 0, 1.)
    ensure_overhead_camera()
    frame = out / 'frame_0000.png'
    save_rgb(frame)
    history = deque([str(frame)]*4, maxlen=4)
    records=[]; views=[]; status='max_steps'; view_errors=[]
    step_log=(out/'steps.jsonl').open('w')
    try:
        views.append(capture_views(pose(), 0, out))
    except Exception as exc:
        view_errors.append({'step':0,'error':str(exc)})
    worker_log=(out/'worker_stderr.log').open('w')
    worker=subprocess.Popen([str(ROOT/'scripts/run_python.sh'),
                             str(ROOT/'scripts/navibridger_topology_worker.py')],
        stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=worker_log,text=True,bufsize=1)
    start_time=pose()[0]
    try:
        for step in range(args.max_steps):
            observation=list(history)
            candidates=selector.candidates()
            candidate_images={str(i):nodes[i]['image'] for i in candidates}
            began=time.perf_counter()
            distance_response=ask(worker,{'observations':observation,
                'candidates':candidate_images,'distance_only':True})
            distances={int(k):float(v) for k,v in distance_response['distances'].items()}
            selection=selector.update(distances)
            subgoal=selection['subgoal_idx']
            action_response=ask(worker,{'observations':observation,
                'candidates':{str(subgoal):nodes[subgoal]['image']},
                'subgoal_id':subgoal,'subgoal_image':nodes[subgoal]['image'],
                'seed':args.seed+step})
            inference_seconds=time.perf_counter()-began
            action_m=np.asarray(action_response['waypoints'],dtype=float)*action_scale
            selected_point=action_m[1]
            v,w=official_pd(selected_point,robot['max_v'],robot['max_w'],dt)
            if selection['reached_goal_official_rule']:
                status='visual_goal_node_reached'
                v,w=0.,0.
            before=pose()
            after=before if status=='visual_goal_node_reached' else drive(v,w,args.control_seconds)
            next_frame=out/f'frame_{step+1:04d}.png'
            save_rgb(next_frame)
            history.append(str(next_frame))
            if args.view_every and (step+1)%args.view_every==0:
                try:
                    views.append(capture_views(after,step+1,out))
                except Exception as exc:
                    view_errors.append({'step':step+1,'error':str(exc)})
            record={'step':step,'sim_time_before':before[0],
                'sim_time_after':after[0],'observation_rgb':observation,
                'next_rgb':str(next_frame),'candidates':candidates,
                'predicted_distances':distances,**selection,
                'subgoal_rgb':nodes[subgoal]['image'],
                'action_waypoints_m':action_m.tolist(),
                'controller_target_m':selected_point.tolist(),
                'linear_cmd_mps':v,'angular_cmd_radps':w,
                'inference_wall_seconds':inference_seconds,
                'offline_ground_truth':{'x':after[1],'y':after[2],'z':after[3],'yaw':after[4]}}
            if not args.monotonic_subgoal:
                previous = records[-1]['subgoal_idx'] if records else None
                record.update({'raw_subgoal':subgoal,'previous_subgoal':previous,
                    'current_subgoal':subgoal,'monotonic_constraint_triggered':False,
                    'subgoal_progress_count':sum(1 for a,b in zip(records,records[1:])
                        if b['subgoal_idx']>a['subgoal_idx']) + (1 if previous is not None and subgoal>previous else 0),
                    'subgoal_hold_count':sum(1 for a,b in zip(records,records[1:])
                        if b['subgoal_idx']==a['subgoal_idx']) + (1 if previous is not None and subgoal==previous else 0)})
            records.append(record)
            step_log.write(json.dumps(record)+'\n');step_log.flush()
            if step%10==0 or status!='max_steps':
                print('RGB',step,'closest',selection['closest_node'],'subgoal',subgoal,
                      'score',round(selection['minimum_distance'],2),
                      'xy',round(after[1],2),round(after[2],2),
                      'vw',round(v,2),round(w,2),flush=True)
            if status!='max_steps':
                break
    finally:
        COMMAND_FILE.write_text('0 0\n')
        worker.stdin.close()
        worker.wait(timeout=30)
        worker_log.close()
        step_log.close()
        final=pose()
        goal=nodes[-1]['offline_ground_truth']
        summary={'mode':'online RGB-only navigation; Gazebo GT for recording/evaluation only',
            'scene':'CitySim no dynamic agents, static parked vehicles retained',
            'topomap':str(args.topomap.resolve()),'node_count':len(nodes),
            'selector':{'radius':4,'close_threshold':3.,'rule':'NoMaD argmin plus one when below threshold',
                        'monotonic_subgoal':args.monotonic_subgoal},
            'local_model':'released NaviBridger Gaussian prior',
            'action_scale_m':action_scale,'controller':'NoMaD PD two-coordinate branch',
            'control_seconds':args.control_seconds,'seed':args.seed,
            'status':status,'steps':len(records),'sim_elapsed':final[0]-start_time,
            'final_ground_truth_xy':[final[1],final[2]],
            'goal_ground_truth_xy':[goal['x'],goal['y']],
            'final_goal_error_m':math.hypot(final[1]-goal['x'],final[2]-goal['y']),
            'view_errors':view_errors,'views':views,'records':records}
        (out/'summary.json').write_text(json.dumps(summary,indent=2))
        print('SUMMARY',status,'steps',len(records),'goal_error_m',
              round(summary['final_goal_error_m'],2),'view_errors',len(view_errors),flush=True)


if __name__=='__main__':
    main()
