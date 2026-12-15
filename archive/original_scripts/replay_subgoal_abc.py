"""Replay one saved RGB history sequence through A/B/C with live distance inference."""
import csv
import json
import subprocess
from pathlib import Path

from run_citysim_nomad_rgb import ask
from subgoal_manager_abc import SubgoalManager

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / 'outputs/subgoal_manager_ABC'
SOURCE = ROOT / 'outputs/citysim_nomad_monotonic_450/steps.jsonl'
MAP = ROOT / 'outputs/citysim_continuous_topomap_no_dynamic_agents/nomad_style_dt1_r1p5/topomap.json'
MODES = {'A':'nomad_original','B':'soft_monotonic','C':'soft_monotonic_recovery'}


def score(worker, observations, candidates, nodes):
    result = {}
    for offset in range(0, len(candidates), 32):
        ids = candidates[offset:offset+32]
        response = ask(worker, {'observations':observations,'candidates':
            {str(i):nodes[i]['image'] for i in ids},'distance_only':True})
        result.update({int(k):float(v) for k,v in response['distances'].items()})
    return result


def main():
    records = [json.loads(line) for line in SOURCE.open()]
    nodes = json.loads(MAP.read_text())['nodes']
    managers = {key:SubgoalManager(len(nodes)-1,mode) for key,mode in MODES.items()}
    for key in MODES:
        (OUT/'replay'/key).mkdir(parents=True,exist_ok=True)
    worker_log = (OUT/'replay/worker_stderr.log').open('w')
    worker = subprocess.Popen([str(ROOT/'scripts/run_python.sh'),str(ROOT/'scripts/navibridger_topology_worker.py')],
        stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=worker_log,text=True,bufsize=1)
    files = {key:(OUT/'replay'/key/'steps.jsonl').open('w') for key in MODES}
    event_file = (OUT/'replay/events.jsonl').open('w')
    try:
        for step, source in enumerate(records):
            if source['step'] != step:
                raise ValueError('Source step discontinuity')
            observations = source['observation_rgb']
            if len(observations) != 4 or any(not Path(p).is_file() for p in observations):
                raise ValueError(f'Missing actual RGB context at step {step}')
            needed = sorted(set().union(*(m.candidates() for m in managers.values() if m.state!='LOST')))
            distances = score(worker,observations,needed,nodes) if needed else {}
            for key,manager in managers.items():
                if manager.state == 'LOST':
                    continue
                selection = manager.update(distances)
                row = {'step':step,'source_step':source['step'],'observation_rgb':observations,
                    'predicted_distances':{str(i):distances[i] for i in selection['candidate_nodes']},
                    'subgoal_rgb':nodes[selection['current_subgoal']]['image'],**selection}
                files[key].write(json.dumps(row)+'\n')
                for event in selection['events']:
                    event_file.write(json.dumps({'step':step,'mode':key,'event':event,
                        'closest_node':selection['closest_node'],'min_distance':selection['min_distance'],
                        'current_subgoal':selection['current_subgoal']})+'\n')
            if step%25==0:
                print('REPLAY',step,{key:(m.state,m.current_subgoal,m.closest_node) for key,m in managers.items()},flush=True)
    finally:
        worker.stdin.close();worker.wait(timeout=30);worker_log.close()
        for f in files.values():f.close()
        event_file.close()
    summary={key:{'state':m.state,'final_subgoal':m.current_subgoal,
                  'progress_count':m.progress_count,'hold_count':m.hold_count}
             for key,m in managers.items()}
    (OUT/'replay/summary.json').write_text(json.dumps(summary,indent=2))
    print(json.dumps(summary,indent=2))


if __name__=='__main__':
    main()
