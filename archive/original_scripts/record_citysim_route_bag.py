"""Continuously drive a fixed CitySim route and record Jackal RGB to ROS1 bag.

Gazebo pose is used by this *map acquisition* driver and stored on a separate
offline-evaluation topic. It is never passed to NaviBridger navigation.
"""
import json
import math
import time
import argparse
from pathlib import Path

import numpy as np
from PIL import Image
from rosbags.rosbag1 import Writer
from rosbags.typesys import Stores, get_typestore

from run_citysim_topological_navigation import COMMAND_FILE, RGB_FILE, Node, drive, gz_model, pose, teleport

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / 'outputs/citysim_continuous_topomap'
TYPESTORE = get_typestore(Stores.ROS1_NOETIC)
T = TYPESTORE.types


def route():
    start = np.column_stack((np.linspace(0, 43, 431), np.zeros(431)))
    a = np.linspace(0, math.pi/2, 80)
    first = np.column_stack((43+2*np.sin(a), -2+2*np.cos(a)))
    south = np.column_stack((np.full(411, 45.), np.linspace(-2, -43, 411)))
    second = np.column_stack((43+2*np.cos(a), -43-2*np.sin(a)))
    west = np.column_stack((np.linspace(43,35,81), np.full(81,-45.)))
    return np.vstack((start, first[1:], south[1:], second[1:], west[1:]))


def timestamp(sim_time):
    sec = int(sim_time)
    nanosec = round((sim_time-sec)*1e9)
    return sec*1_000_000_000+nanosec, T['builtin_interfaces/msg/Time'](sec,nanosec)


def rgb_frame():
    for _ in range(20):
        try:
            frame = Image.open(RGB_FILE).convert('RGB')
            array = np.asarray(frame, dtype=np.uint8)
            if array.shape == (240,320,3) and array.std() > 10:
                return array.copy()
        except (OSError,ValueError):
            pass
        time.sleep(.02)
    raise RuntimeError('Camera frame unavailable or invalid')


def write_sample(writer, image_connection, pose_connection, state, seq):
    stamp_ns, stamp = timestamp(state[0])
    image = rgb_frame()
    header = T['std_msgs/msg/Header'](seq,stamp,'jackal_front_rgb')
    image_msg = T['sensor_msgs/msg/Image'](header,240,320,'rgb8',0,320*3,image.flatten())
    writer.write(image_connection,stamp_ns,TYPESTORE.serialize_ros1(image_msg,'sensor_msgs/msg/Image'))
    yaw = state[4]
    pose_msg = T['geometry_msgs/msg/PoseStamped'](
        T['std_msgs/msg/Header'](seq,stamp,'gazebo_world'),
        T['geometry_msgs/msg/Pose'](
            T['geometry_msgs/msg/Point'](state[1],state[2],state[3]),
            T['geometry_msgs/msg/Quaternion'](0.,0.,math.sin(yaw/2),math.cos(yaw/2))))
    writer.write(pose_connection,stamp_ns,TYPESTORE.serialize_ros1(pose_msg,'geometry_msgs/msg/PoseStamped'))
    return {'seq':seq,'sim_time':state[0],'x':state[1],'y':state[2],
            'z':state[3],'yaw':state[4]}


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--output',type=Path,default=OUT)
    parser.add_argument('--world-variant',default='original_citysim',help='World variant recorded in manifest')
    args=parser.parse_args()
    out=args.output.resolve()
    out.mkdir(parents=True,exist_ok=True)
    planned = route()
    gz_model('-m','navibridger_jackal','-d')
    gz_model('-m','navibridger_jackal','-f','/tmp/navibridger_jackal.sdf')
    teleport(Node(Path('unused'),0.,0.,0.))
    # Let the chassis settle before recording the first map frame.
    drive(0.,0.,2.)
    bag = out/'jackal_continuous_route.bag'
    if bag.exists():
        raise FileExistsError(bag)
    samples=[]
    with Writer(bag) as writer:
        image_connection=writer.add_connection('/usb_cam/image_raw','sensor_msgs/msg/Image',typestore=TYPESTORE)
        pose_connection=writer.add_connection('/offline_ground_truth/pose','geometry_msgs/msg/PoseStamped',typestore=TYPESTORE)
        samples.append(write_sample(writer,image_connection,pose_connection,pose(),0))
        for step in range(550):
            state=pose()
            delta=planned-np.array(state[1:3])
            nearest=int(np.argmin(np.einsum('ij,ij->i',delta,delta)))
            target_index=min(nearest+8,len(planned)-1) # approximately 0.8-m lookahead
            target=planned[target_index]
            dx,dy=target[0]-state[1],target[1]-state[2]
            c,s=math.cos(state[4]),math.sin(state[4])
            lx,ly=c*dx+s*dy,-s*dx+c*dy
            curvature=2*ly/max(lx*lx+ly*ly,.04)
            linear=.28
            angular=max(-.4,min(.4,linear*curvature))
            after=drive(linear,angular,1.0)
            sample=write_sample(writer,image_connection,pose_connection,after,step+1)
            sample.update({'nearest_path_index':nearest,'target_path_index':target_index,
                           'linear_cmd':linear,'angular_cmd':angular})
            samples.append(sample)
            if step%25==0:
                print('MAP',step,round(after[1],2),round(after[2],2),
                      round(after[4],2),'nearest',nearest,flush=True)
            if math.hypot(after[1]-35,after[2]+45)<.6:
                break
    COMMAND_FILE.write_text('0 0\n')
    summary={'bag':str(bag),'image_topic':'/usb_cam/image_raw',
             'ground_truth_topic':'/offline_ground_truth/pose',
             'world_variant':args.world_variant,
             'map_acquisition_uses_ground_truth':True,
             'continuous_drive':True,'samples':samples,
             'planned_route_world_xy':planned.tolist(),
             'reached_end':math.hypot(samples[-1]['x']-35,samples[-1]['y']+45)<.6,
             'final_xy':[samples[-1]['x'],samples[-1]['y']]}
    (out/'recording_manifest.json').write_text(json.dumps(summary,indent=2))
    print('RECORDING',bag,'samples',len(samples),'reached_end',summary['reached_end'],flush=True)


if __name__=='__main__':
    try: main()
    finally: COMMAND_FILE.write_text('0 0\n')
