"""Time-subsample ROS1 camera bag as NoMaD create_topomap.py does.

NoMaD samples a playing image topic every dt wall seconds. Here the bag is
read directly and sampled at dt * playback_rate simulation seconds, which
preserves the same nominal spacing without requiring ROS runtime.
"""
import argparse
import json
import math
from pathlib import Path

import numpy as np
from PIL import Image
from rosbags.rosbag1 import Reader
from rosbags.typesys import Stores, get_typestore

ROOT = Path(__file__).resolve().parents[1]
TYPESTORE = get_typestore(Stores.ROS1_NOETIC)


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--bag',type=Path,default=ROOT/'outputs/citysim_continuous_topomap/jackal_continuous_route.bag')
    parser.add_argument('--output',type=Path,default=ROOT/'outputs/citysim_continuous_topomap/nomad_style_dt1_r1p5')
    parser.add_argument('--dt',type=float,default=1.0)
    parser.add_argument('--playback-rate',type=float,default=1.5)
    args=parser.parse_args()
    if args.dt<=0 or args.playback_rate<=0: parser.error('positive dt and playback rate required')
    out=args.output.resolve();out.mkdir(parents=True,exist_ok=True)
    if list(out.glob('node_*.png')): raise FileExistsError(f'{out} already has node images')
    poses={};frames=[]
    with Reader(args.bag) as reader:
        for connection,stamp,data in reader.messages():
            msg=TYPESTORE.deserialize_ros1(data,connection.msgtype)
            if connection.topic=='/offline_ground_truth/pose':
                position=msg.pose.position;orientation=msg.pose.orientation
                poses[stamp]={'x':position.x,'y':position.y,'z':position.z,
                              'yaw':2*math.atan2(orientation.z,orientation.w)}
            elif connection.topic=='/usb_cam/image_raw':
                if msg.encoding!='rgb8' or msg.width!=320 or msg.height!=240:
                    raise ValueError('Unexpected RGB format')
                frames.append((stamp,np.asarray(msg.data,dtype=np.uint8).reshape(240,320,3).copy()))
    if len(frames)<2: raise ValueError('No continuous RGB sequence in bag')
    spacing_ns=round(args.dt*args.playback_rate*1e9)
    last=None;nodes=[]
    for stamp,array in frames:
        if last is not None and stamp-last<spacing_ns: continue
        index=len(nodes);path=out/f'node_{index:03d}.png'
        Image.fromarray(array,'RGB').save(path)
        gt=poses.get(stamp)
        if gt is None: raise ValueError(f'No synchronized offline pose for {stamp}')
        nodes.append({'id':index,'image':str(path),'sim_time':stamp/1e9,
                      'offline_ground_truth':gt})
        last=stamp
    if nodes[-1]['sim_time']<frames[-1][0]/1e9-args.dt*args.playback_rate:
        stamp,array=frames[-1];index=len(nodes);path=out/f'node_{index:03d}.png'
        Image.fromarray(array,'RGB').save(path)
        nodes.append({'id':index,'image':str(path),'sim_time':stamp/1e9,
                      'offline_ground_truth':poses[stamp]})
    metadata={'method':'NoMaD-style time subsampling of /usb_cam/image_raw from ROS1 bag',
              'official_nomad_dt_wall_s':args.dt,'official_nomad_playback_rate':args.playback_rate,
              'effective_sim_spacing_s':args.dt*args.playback_rate,
              'source_bag':str(args.bag.resolve()),'num_source_frames':len(frames),
              'start_node':0,'goal_node':len(nodes)-1,
              'nodes':nodes,'edges':[[i,i+1] for i in range(len(nodes)-1)]}
    (out/'topomap.json').write_text(json.dumps(metadata,indent=2))
    (out/'node_images_only.json').write_text(json.dumps([n['image'] for n in nodes],indent=2))
    print('TOPOMAP',len(nodes),'nodes from',len(frames),'frames',out)


if __name__=='__main__':main()
