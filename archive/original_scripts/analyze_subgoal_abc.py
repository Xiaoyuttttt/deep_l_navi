"""Make comparable A/B/C logs, plots and a factual experiment report."""
import csv
import json
import math
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT/'outputs/subgoal_manager_ABC'
MODES = {'A':'nomad_original','B':'soft_monotonic','C':'soft_monotonic_recovery'}


def rows(path):
    return [json.loads(x) for x in path.open()]


def longest_hold(values):
    best = run = 0
    for i,v in enumerate(values):
        run = run+1 if i and v == values[i-1] else 1
        best = max(best,run)
    return best


def main():
    for section in ('replay','online'):
        data={}
        for key in MODES:
            path=OUT/section/key/'steps.jsonl'
            if path.exists() and (section=='replay' or (OUT/section/key/'summary.json').exists()):
                data[key]=rows(path)
        if not data: continue
        for key,items in data.items():
            if not items: continue
            fields=['step','planner_mode','navigation_state','candidate_start','candidate_end','candidate_count',
                'closest_node','min_distance','raw_subgoal','previous_subgoal','current_subgoal',
                'pending_subgoal','advance_count','distance_bad_count','backward_bad_count',
                'relocalization_triggered','relocalization_radius','relocalization_candidate',
                'relocalization_distance','relocalization_success','hold_count','subgoal_updated',
                'observation_rgb','subgoal_rgb','ground_truth_x','ground_truth_y','ground_truth_yaw',
                'collision_status']
            with (OUT/'logs'/f'{section}_{key}.csv').open('w',newline='') as f:
                w=csv.DictWriter(f,fields,extrasaction='ignore');w.writeheader()
                for row in items:
                    w.writerow({**row,'observation_rgb':row['observation_rgb'][-1]
                        if isinstance(row['observation_rgb'],list) else row['observation_rgb'],
                        'ground_truth_x':row.get('ground_truth_x','unavailable'),
                        'ground_truth_y':row.get('ground_truth_y','unavailable'),
                        'ground_truth_yaw':row.get('ground_truth_yaw','unavailable'),
                        'collision_status':row.get('collision_status','unavailable')})
        figure_map={'subgoal_comparison':('current_subgoal','Executed subgoal'),
                    'closest_node_comparison':('closest_node','Visual closest node'),
                    'distance_comparison':('min_distance','Minimum predicted distance'),
                    'hold_count_comparison':('hold_count','Cumulative hold count')}
        for name,(field,ylabel) in figure_map.items():
            fig,ax=plt.subplots(figsize=(12,4))
            for key,items in data.items():
                ax.plot([x['step'] for x in items],[x[field] for x in items],label=key,lw=1)
            ax.set(xlabel='Step',ylabel=ylabel,title=f'{section}: {ylabel}')
            ax.grid(alpha=.3);ax.legend();fig.tight_layout()
            fig.savefig(OUT/'figures'/f'{section}_{name}.png',dpi=150);plt.close(fig)
        if 'C' in data:
            items=data['C'];fig,ax=plt.subplots(figsize=(12,2))
            mapping={'TRACKING':0,'RELOCALIZATION':1,'LOST':2}
            ax.step([x['step'] for x in items],[mapping[x['navigation_state']] for x in items],where='post')
            ax.set(xlabel='Step',yticks=[0,1,2],yticklabels=list(mapping),title=f'{section}: C recovery state')
            ax.grid(alpha=.3);fig.tight_layout()
            fig.savefig(OUT/'figures'/f'{section}_recovery_state_timeline.png',dpi=150);plt.close(fig)
        metrics={}
        for key,items in data.items():
            sg=[x['current_subgoal'] for x in items]
            metrics[key]={'steps':len(items),'final_subgoal':sg[-1],
                'subgoal_updates':sum(a!=b for a,b in zip(sg,sg[1:])),
                'subgoal_regressions':sum(b<a for a,b in zip(sg,sg[1:])),
                'longest_hold_steps':longest_hold(sg),
                'distance_anomaly_steps':sum(x['min_distance']>5 for x in items),
                'relocalization_triggers':sum(x['relocalization_triggered'] for x in items),
                'relocalization_successes':sum(x['relocalization_success'] for x in items),
                'final_state':items[-1]['navigation_state']}
            if section=='online':
                summary=json.loads((OUT/section/key/'summary.json').read_text())
                metrics[key].update({'navigation_status':summary['status'],
                    'goal_error_m':summary['final_goal_error_m'],
                    'collision_status':'unavailable',
                    'active_control_s':sum(x['sim_time_after']-x['sim_time_before'] for x in items),
                    'navigation_distance_m':sum(math.hypot(b['ground_truth_x']-a['ground_truth_x'],
                        b['ground_truth_y']-a['ground_truth_y']) for a,b in zip(items,items[1:]))})
        (OUT/'reports'/f'{section}_metrics.json').write_text(json.dumps(metrics,indent=2))
        print(section,json.dumps(metrics,indent=2))


if __name__=='__main__':main()
