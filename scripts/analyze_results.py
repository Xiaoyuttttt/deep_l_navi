"""Recompute course figures/metrics from real, bundled experiment logs (no simulator)."""
import argparse,json,math,hashlib,gzip
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
ROOT=Path(__file__).resolve().parents[1]
def rows(path):
 text=gzip.decompress(path.read_bytes()).decode() if path.suffix=='.gz' else path.read_text()
 return [json.loads(s) for s in text.splitlines() if s.strip()]
def longest_hold(s):
 best=run=0
 for i,v in enumerate(s):
  run=run+1 if i and v==s[i-1] else 1;best=max(best,run)
 return best
def main():
 p=argparse.ArgumentParser();p.add_argument('--output',type=Path,default=ROOT/'generated');a=p.parse_args();a.output.mkdir(parents=True,exist_ok=True)
 for name,digest in json.loads((ROOT/'data/SHA256SUMS.json').read_text()).items():
  assert hashlib.sha256((ROOT/name).read_bytes()).hexdigest()==digest, f'Changed evidence: {name}'
 fig,axes=plt.subplots(2,4,figsize=(10,4.3))
 for ax,i,label in zip(axes.flat,[73,74,75,76,78,80,85,None],['History 73','History 74','History 75','Current 76','Near Goal 78','Middle Goal 80','Far Goal 85','Fixed history; only Goal changes']):
  if i is not None: ax.imshow(plt.imread(ROOT/f'data/rgb/node_{i:03d}.png'))
  ax.set_title(label,fontsize=9);ax.axis('off')
 fig.tight_layout();fig.savefig(a.output/'oracle_inputs.png',dpi=180);plt.close(fig)
 metrics={};traces={}
 for group in 'ABC':
  r=rows(ROOT/f'data/online/{group}_steps.jsonl.gz');traces[group]=r
  s=[x['current_subgoal'] for x in r];summary=json.loads((ROOT/f'data/online/{group}_summary.json').read_text())
  metrics[group]={'steps':len(r),'regressions':sum(b<a for a,b in zip(s,s[1:])), 'longest_hold_steps':longest_hold(s),'last_subgoal':s[-1], 'goal_error_m':summary['final_goal_error_m'], 'status':summary['status'], 'path_length_m':sum(math.hypot(b['ground_truth_x']-a['ground_truth_x'], b['ground_truth_y']-a['ground_truth_y']) for a,b in zip(r,r[1:])), 'sim_elapsed_s':summary['sim_elapsed']}
 fig,axs=plt.subplots(1,2,figsize=(11,4))
 nodes=json.loads((ROOT/'data/topomap_metadata.json').read_text())['nodes'];xy=np.array([[n['offline_ground_truth']['x'],n['offline_ground_truth']['y']] for n in nodes])
 axs[0].plot(xy[:,0],xy[:,1],'k--',label='Recorded map route',lw=1)
 axs[0].scatter(*xy[0],c='black',marker='s');axs[0].scatter(*xy[-1],c='red',marker='*',s=100,label='Goal')
 for k,r in traces.items():
  axs[0].plot([x['ground_truth_x'] for x in r],[x['ground_truth_y'] for x in r],label=k,lw=1.5)
  axs[1].plot([x['step'] for x in r],[x['current_subgoal'] for x in r],label=k,lw=1)
 axs[0].set(xlabel='World x (m)',ylabel='World y (m)',title='Offline ground-truth routes');axs[0].axis('equal')
 axs[1].set(xlabel='Inference step',ylabel='Executed subgoal',title='Subgoal progression')
 for ax in axs:ax.grid(alpha=.25);ax.legend(fontsize=8)
 fig.tight_layout();fig.savefig(a.output/'abc_routes_subgoals.png',dpi=180);plt.close(fig)
 oracle=[];fig,axs=plt.subplots(1,3,figsize=(11,3.5),sharex=True,sharey=True)
 for ax,goal in zip(axs,[78,80,85]):
  r=json.loads((ROOT/f'data/oracle/goal_{goal}_all_seeds.json').read_text());sel=json.loads((ROOT/f'data/oracle/goal_{goal}_selection.json').read_text());end=np.array([x['action_m'][-1] for x in r]);route=np.array(sel['route_local_xy_m'])
  oracle.append({'goal':goal,'distance_score':r[0]['predicted_distance'],'right_turn_count':int((end[:,1]<0).sum()),'n':len(r),'endpoint_mean_m':end.mean(0).tolist(),'endpoint_std_m':end.std(0).tolist()})
  ax.plot(route[:,0],route[:,1],'ko--',ms=3,label='Recorded route')
  for j,x in enumerate(r):
   v=np.vstack([[0,0],x['action_m']]);ax.plot(v[:,0],v[:,1],alpha=.8,lw=1,label='Prediction (8 seeds)' if j==0 else None)
  ax.scatter(*route[-1],c='red',marker='*',s=80,label='Goal');ax.set(title=f'Goal {goal}; d={r[0]["predicted_distance"]:.2f}',xlabel='Forward x (m)');ax.grid(alpha=.25)
 axs[0].set_ylabel('Left y (m); negative = right');axs[0].legend(fontsize=6,loc='lower left');fig.tight_layout();fig.savefig(a.output/'oracle_comparison.png',dpi=180);plt.close(fig)
 out={'online':metrics,'oracle':oracle,'note':'One online run per group; no statistical success-rate estimate.'}
 (a.output/'metrics.json').write_text(json.dumps(out,indent=2));print(json.dumps(out,indent=2))
if __name__=='__main__':main()
