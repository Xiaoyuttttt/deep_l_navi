"""Fixed-RGB, fixed-oracle-goal offline first-turn probe; Gazebo is not used."""
import argparse
import json
import math
import subprocess
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

from run_citysim_nomad_rgb import ask

ROOT=Path(__file__).resolve().parents[1]
MAP=ROOT/'outputs/citysim_continuous_topomap_no_dynamic_agents/nomad_style_dt1_r1p5'
OBS=list(range(73,77))
SEEDS=list(range(8))
SCALE=.225


def local_xy(point, origin):
    dx=point['x']-origin['x'];dy=point['y']-origin['y'];yaw=origin['yaw']
    return [math.cos(yaw)*dx+math.sin(yaw)*dy,
            -math.sin(yaw)*dx+math.cos(yaw)*dy]


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--goal',type=int,default=85)
    parser.add_argument('--output',type=Path)
    args=parser.parse_args()
    goal_index=args.goal
    out=args.output or ROOT/f'outputs/subgoal_manager_ABC/oracle_goal_node_{goal_index}'
    out=out.resolve()
    out.mkdir(parents=True,exist_ok=False)
    nodes=json.loads((MAP/'topomap.json').read_text())['nodes']
    obs=[nodes[i]['image'] for i in OBS]
    goal=nodes[goal_index]['image']
    origin=nodes[OBS[-1]]['offline_ground_truth']
    route=np.array([local_xy(nodes[i]['offline_ground_truth'],origin) for i in range(OBS[-1],goal_index+1)])
    stderr=(out/'worker_stderr.log').open('w')
    worker=subprocess.Popen([str(ROOT/'scripts/run_python.sh'),str(ROOT/'scripts/navibridger_topology_worker.py')],
        stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=stderr,text=True,bufsize=1)
    results=[]
    try:
        for seed in SEEDS:
            reply=ask(worker,{'observations':obs,'candidates':{str(goal_index):goal},
                'subgoal_id':goal_index,'subgoal_image':goal,'seed':seed,'diagnostics':True})
            d=reply['diagnostics']
            action=np.asarray(reply['waypoints'],float)*SCALE
            result={'seed':seed,'obs_nodes':OBS,'goal_node':goal_index,
                'observation_rgb':obs,'goal_rgb':goal,
                'predicted_distance':reply['distances'][str(goal_index)],
                'nfe':reply['nfe'],'gaussian_initial_raw':d['gaussian_prior_raw'],
                'ddbm_raw':d['ddbm_raw'],'get_action_unscaled':d['action_unscaled'],
                'action_m':action.tolist(),'final_y_m':float(action[-1,1]),
                'first_y_m':float(action[0,1]),'net_heading_rad':float(math.atan2(action[-1,1],action[-1,0]))}
            results.append(result)
    finally:
        worker.stdin.close();worker.wait(timeout=30);stderr.close()
    (out/'all_seeds.json').write_text(json.dumps(results,indent=2))
    (out/'selection.json').write_text(json.dumps({'observation_nodes':OBS,'goal_node':goal_index,
        'observation_ground_truth':origin,'goal_ground_truth':nodes[goal_index]['offline_ground_truth'],
        'goal_local_xy_m':local_xy(nodes[goal_index]['offline_ground_truth'],origin),
        'route_local_xy_m':route.tolist(),'action_scale_m':SCALE,'seeds':SEEDS},indent=2))
    fig,axs=plt.subplots(1,2,figsize=(12,5))
    ax=axs[0]
    ax.plot(route[:,0],route[:,1],'ko-',label='Recorded route, offline GT')
    for result in results:
        a=np.asarray(result['action_m']);ax.plot(np.r_[0,a[:,0]],np.r_[0,a[:,1]],label=f"Seed {result['seed']}",lw=1)
    ax.scatter([0],[0],c='black',marker='s',label='Current RGB')
    ax.scatter([route[-1,0]],[route[-1,1]],c='red',marker='*',s=120,label='Oracle Goal')
    ax.set(xlabel='Robot forward x (m)',ylabel='Robot left y (m)',title='Official get_action × 0.225 m')
    ax.axis('equal');ax.grid(alpha=.3);ax.legend(fontsize=7)
    ax=axs[1]
    for result in results:
        d=np.asarray(result['ddbm_raw']);ax.plot(d[:,0],d[:,1],label=f"Seed {result['seed']}",lw=1)
    ax.set(xlabel='Raw x',ylabel='Raw y',title='DDBM raw output (before get_action)')
    ax.axis('equal');ax.grid(alpha=.3)
    fig.tight_layout();fig.savefig(out/'oracle_turn_trajectories.png',dpi=170)
    summary={'right_turn_gt':bool(route[-1,1]<0),
        'right_turn_predicted_count':sum(x['final_y_m']<0 for x in results),
        'seed_count':len(results),'final_y_m':[x['final_y_m'] for x in results],
        'distance_score':[x['predicted_distance'] for x in results]}
    (out/'summary.json').write_text(json.dumps(summary,indent=2))
    print(json.dumps(summary,indent=2))


if __name__=='__main__':main()
