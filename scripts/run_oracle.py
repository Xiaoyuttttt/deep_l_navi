"""Real pretrained inference on fixed RGB nodes 73--76; no Gazebo or motor commands."""
import argparse,json,os,subprocess,sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
def ask(worker,req):
 worker.stdin.write(json.dumps(req)+'\n');worker.stdin.flush()
 while True:
  line=worker.stdout.readline()
  if not line:raise RuntimeError('Inference worker exited; see stderr log')
  if line.startswith('ERROR '):raise RuntimeError(line.strip())
  if line.startswith('RESULT '):return json.loads(line[7:])
def main():
 p=argparse.ArgumentParser();p.add_argument('--navibridger',type=Path,required=True);p.add_argument('--diffusion-policy',type=Path,required=True);p.add_argument('--weights',type=Path,required=True);p.add_argument('--python',default=sys.executable);p.add_argument('--goals',type=int,nargs='+',default=[78,80,85]);p.add_argument('--seeds',type=int,nargs='+',default=list(range(8)));p.add_argument('--output',type=Path,default=ROOT/'generated/inference');a=p.parse_args()
 a.output.mkdir(parents=True,exist_ok=False);env=os.environ.copy();nv=a.navibridger.resolve();env['PYTHONPATH']=os.pathsep.join(map(str,[nv/'train',nv/'deployment/src',a.diffusion_policy.resolve()]));env['NAVIBRIDGER_WEIGHTS']=str(a.weights.resolve());env['NAVIBRIDGER_CONFIG']=str(ROOT/'configs/navibridger_noise.yaml');env['WANDB_MODE']='disabled'
 with (a.output/'worker_stderr.log').open('w') as err:
  w=subprocess.Popen([a.python,str(ROOT/'scripts/inference_worker.py')],stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=err,text=True,env=env,bufsize=1)
  try:
   for goal in a.goals:
    result=[]
    for seed in a.seeds:
     rgb=str(ROOT/f'data/rgb/node_{goal:03d}.png')
     reply=ask(w,{'observations':[str(ROOT/f'data/rgb/node_{i:03d}.png') for i in range(73,77)],'candidates':{str(goal):rgb},'subgoal_id':goal,'subgoal_image':rgb,'seed':seed,'diagnostics':True})
     result.append({'goal':goal,'seed':seed,**reply,'action_m':[[.225*v for v in xy] for xy in reply['waypoints']]})
    (a.output/f'goal_{goal}.json').write_text(json.dumps(result,indent=2));print('Completed Goal',goal,flush=True)
  finally:
   w.stdin.close();w.wait(timeout=30)
if __name__=='__main__':main()
