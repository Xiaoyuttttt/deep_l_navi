"""Persistent NaviBridger worker: image-node distances and subgoal trajectory."""
import json
import sys
import time
from pathlib import Path

from PIL import Image
import torch
import yaml

from utils_inference import transform_images
from vint_train.models.model_utils import create_model, create_noise_scheduler
from vint_train.models.navibridge.ddbm.karras_diffusion import karras_sample
from vint_train.training.train_utils import get_action

root = Path(__file__).resolve().parents[1]
weights = root / 'NaiviBridger/deployment/model_weights'
config = yaml.safe_load((weights / 'navibridger_noise.yaml').read_text())
device = torch.device('cuda:0' if torch.cuda.is_available() else 'cpu')
torch.set_num_threads(4)
model = create_model(config, device).to(device)
state = torch.load(weights / 'navibridger_noise.pth', map_location='cpu', weights_only=True)
model.load_state_dict(state, strict=True)
model.eval()
_, diffusion = create_noise_scheduler(config)


def image(path):
    with Image.open(path) as source:
        return source.convert('RGB').copy()


for line in sys.stdin:
    try:
        started = time.perf_counter()
        req = json.loads(line)
        obs = transform_images([image(p) for p in req['observations']],
                               config['image_size']).to(device)
        candidate_ids = [int(k) for k in req['candidates']]
        if not candidate_ids or len(set(candidate_ids)) != len(candidate_ids):
            raise ValueError('Candidate node IDs must be nonempty and unique')
        goals = torch.cat([transform_images(image(req['candidates'][str(k)]),
                                            config['image_size']) for k in candidate_ids]).to(device)
        with torch.inference_mode():
            conditions = model('vision_encoder',
                obs_img=obs.repeat(len(candidate_ids), 1, 1, 1), goal_img=goals,
                input_goal_mask=torch.zeros(len(candidate_ids), dtype=torch.long, device=device))
            distances = model('dist_pred_net', obsgoal_cond=conditions).flatten()
            if not torch.isfinite(distances).all():
                raise ValueError('Nonfinite distance prediction')
            if req.get('distance_only'):
                response = {'distances': dict(zip(candidate_ids, distances.cpu().tolist()))}
                sys.stdout.write('RESULT ' + json.dumps(response) + '\n')
                sys.stdout.flush()
                continue
            subgoal_id = int(req['subgoal_id'])
            if subgoal_id in candidate_ids:
                cond = conditions[candidate_ids.index(subgoal_id):candidate_ids.index(subgoal_id)+1]
            else:
                goal = transform_images(image(req['subgoal_image']), config['image_size']).to(device)
                cond = model('vision_encoder', obs_img=obs, goal_img=goal,
                    input_goal_mask=torch.zeros(1, dtype=torch.long, device=device))
            torch.manual_seed(int(req.get('seed', 0)))
            initial = torch.randn((1, config['len_traj_pred'], 2), device=device)
            raw, _, nfe = karras_sample(diffusion, model, initial, None,
                steps=config['num_diffusion_iters'], model_kwargs=initial,
                global_cond=cond, device=device, clip_denoised=config['clip_denoised'],
                sampler='heun', sigma_min=diffusion.sigma_min,
                sigma_max=diffusion.sigma_max, churn_step_ratio=config['churn_step_ratio'],
                rho=config['rho'], guidance=config['guidance'])
            waypoints = get_action(raw)[0]
            if not torch.isfinite(waypoints).all():
                raise ValueError('Nonfinite waypoint prediction')
        response = {'distances': dict(zip(candidate_ids, distances.cpu().tolist())),
                    'waypoints': waypoints.cpu().tolist(), 'nfe': int(nfe)}
        if req.get('diagnostics'):
            response['diagnostics'] = {
                'prior_type': config['prior_policy'],
                'gaussian_prior_raw': initial[0].cpu().tolist(),
                'ddbm_raw': raw[0].cpu().tolist(),
                'action_unscaled': waypoints.cpu().tolist(),
                'observation_tensor_shape': list(obs.shape),
                'candidate_goal_tensor_shape': list(goals.shape),
                'vision_condition_tensor_shape': list(conditions.shape),
                'distance_tensor_shape': list(distances.shape),
                'prior_tensor_shape': list(initial.shape),
                'ddbm_tensor_shape': list(raw.shape),
                'inference_wall_seconds': time.perf_counter() - started,
            }
        sys.stdout.write('RESULT ' + json.dumps(response) + '\n')
    except Exception as error:
        sys.stdout.write('ERROR ' + json.dumps({'type': type(error).__name__,
                                                'message': str(error)}) + '\n')
    sys.stdout.flush()
