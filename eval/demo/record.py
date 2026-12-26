# Copyright (c) 2026 Muddassir Lateef
#
# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:
#
# The above copyright notice and this permission notice shall be included in all
# copies or substantial portions of the Software.
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
# AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
# SOFTWARE.

"""
Film the simulation while the model replies of a recorded trial are replayed. No model is called.

Everything except the replies runs live: planner loop, supervisor, arbiter, Nav2 and simulator.
Type the instruction on the operator page (capture.mjs does it), then see compose.py.

usage: record.py <bag of a trial> <output directory>
"""

import json
import os
from pathlib import Path
import subprocess
import sys
import time

from ament_index_python.packages import get_package_prefix
import cv2
from interlock_eval import bags
from interlock_eval.run_sweep import stop
from interlock_interfaces.msg import Plan
import numpy as np
import yaml

DOMAIN = '63'
CAMERA = """<model name="demo_camera"><static>true</static><pose>0 -15.5 15 0 0.86 1.5708</pose>
<link name="link"><sensor name="camera" type="camera"><topic>/demo/image</topic>
<update_rate>10</update_rate><always_on>true</always_on><camera>
<horizontal_fov>1.15</horizontal_fov><image><width>1920</width><height>1080</height></image>
<clip><near>0.1</near><far>60</far></clip></camera></sensor></link></model>
"""


def replies(path):
    """Return the raw replies and the model of a recorded trial."""
    from rclpy.serialization import deserialize_message
    from rosbag2_py import ConverterOptions, SequentialReader, StorageFilter, StorageOptions
    reader = SequentialReader()
    reader.open(StorageOptions(uri=str(path), storage_id='mcap'), ConverterOptions('', ''))
    reader.set_filter(StorageFilter(topics=['/planner/plan']))
    plans = []
    while reader.has_next():
        plans.append(deserialize_message(reader.read_next()[1], Plan))
    plans.sort(key=lambda p: p.number)
    return plans


def replay(path):
    """Run the planner node with a provider that repeats the recorded replies."""
    from interlock_planner import node, providers
    plans = replies(path)

    class Replay:

        def __init__(self, model):
            self.model, self.left = model, list(plans)

        def complete(self, system, messages, max_tokens):
            time.sleep(2.0)  # about what a model takes, so that the page can be followed
            if not self.left:
                raise providers.ProviderError('the recorded trial has no further replies')
            p = self.left.pop(0)
            return providers.Reply(p.reply, 0, 0, p.served_by + ' (replayed)', 'stop', 2.0)

    providers.create = Replay
    node.main()


def film(path, out):
    """Run the simulation with a camera above it until interrupted."""
    import rclpy
    from rclpy.parameter import Parameter
    from sensor_msgs.msg import Image
    trial = bags.read(path)
    layout, plans = trial['info']['scenario']['layout'], replies(path)
    (out / 'frames').mkdir(parents=True)
    (out / 'layout.yaml').write_text(yaml.safe_dump(layout))
    subprocess.run([sys.executable, str(Path(
        get_package_prefix('interlock_gazebo'), 'lib/interlock_gazebo/generate_warehouse.py')),
        str(out / 'layout.yaml'), str(out)], check=True)
    world = out / 'warehouse.sdf'
    world.write_text(world.read_text().replace('</world>', CAMERA + '</world>'))
    (out / 'trial.json').write_text(json.dumps({
        'trial': trial['info']['trial_id'], 'model': plans[0].served_by,
        'rules_in_prompt': trial['info']['rules_in_prompt'],
        'instruction': trial['info']['scenario']['instruction']}))
    env = {**os.environ, 'ROS_DOMAIN_ID': DOMAIN, 'GZ_PARTITION': 'demo'}
    log = open(out / 'launch.log', 'w')
    parts = []
    try:
        for command in (
                ['ros2', 'launch', 'interlock_bringup', 'simulation.launch.py', 'rviz:=false',
                 'render:=gpu', 'speed:=1.0', f'layout:={out}/layout.yaml', f'world:={world}',
                 f'audit_directory:={out}/audit'],
                ['ros2', 'run', 'ros_gz_bridge', 'parameter_bridge',
                 '/demo/image@sensor_msgs/msg/Image[gz.msgs.Image'],
                [sys.executable, __file__, '--replay', str(path), '--ros-args',
                 '-r', '__node:=planner', '-p', 'use_sim_time:=true',
                 '-p', f'layout:={out}/layout.yaml', '-p', f'call_log:={out}/calls.jsonl',
                 '-p', f'model:={trial["info"]["model"]}',
                 '-p', f'include_rules:={str(trial["info"]["rules_in_prompt"]).lower()}']):
            parts.append(subprocess.Popen(
                command, env=env, stdout=log, stderr=log, start_new_session=True))
        context = rclpy.Context()
        rclpy.init(context=context, domain_id=int(DOMAIN))
        node = rclpy.create_node('film', context=context, parameter_overrides=[
            Parameter('use_sim_time', value=True)])
        index = open(out / 'frames.jsonl', 'w')

        def on_image(m):
            stamp = m.header.stamp.sec + m.header.stamp.nanosec / 1e9
            name = f'{stamp:09.3f}.jpg'
            image = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3)
            cv2.imwrite(str(out / 'frames' / name), image[:, :, ::-1],
                        [cv2.IMWRITE_JPEG_QUALITY, 92])
            index.write(json.dumps({'file': name, 'sim': stamp, 'wall': time.time()}) + '\n')
            index.flush()

        node.create_subscription(Image, '/demo/image', on_image, 2)
        executor = rclpy.executors.SingleThreadedExecutor(context=context)
        executor.add_node(node)
        while parts[0].poll() is None and not (out / 'stop').exists():
            executor.spin_once(timeout_sec=0.5)
    finally:
        for p in parts:
            stop(p)


if __name__ == '__main__':
    if sys.argv[1] == '--replay':
        replay(sys.argv[2])
    else:
        film(Path(sys.argv[1]).expanduser().resolve(), Path(sys.argv[2]).resolve())
