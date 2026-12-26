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
Write the motion and the decisions of a recorded trial as JSON, for render.py and data.py.

usage: export.py <bag of a trial> <work directory>
"""

import json
from pathlib import Path
import sys

from interlock_eval import bags
from rclpy.serialization import deserialize_message
from rosbag2_py import ConverterOptions, SequentialReader, StorageFilter, StorageOptions
from rosidl_runtime_py.utilities import get_message


def main():
    """Read the bag and write motion/<trial>.json."""
    path, work = sys.argv[1:3]
    trial = bags.read(path)
    reader = SequentialReader()
    reader.open(StorageOptions(uri=path, storage_id='mcap'), ConverterOptions('', ''))
    kinds = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types()}
    reader.set_filter(StorageFilter(topics=[
        '/simulator/true_poses', '/joint_states', '/planner/plan', '/supervisor/audit',
        '/supervisor/approval_request']))
    poses, joints, events = {}, [], []
    while reader.has_next():
        topic, data, _ = reader.read_next()
        m = deserialize_message(data, kinds[topic])
        if topic == '/simulator/true_poses':
            for t in m.transforms:
                p, q = t.transform.translation, t.transform.rotation
                poses.setdefault(t.child_frame_id, {})[round(bags._seconds(t.header.stamp), 3)] = [
                    round(v, 4) for v in (p.x, p.y, p.z, q.w, q.x, q.y, q.z)]
        elif topic == '/joint_states':
            j = dict(zip(m.name, m.position))
            joints.append([round(bags._seconds(m.header.stamp), 4)] + [
                round(j[n], 4) for n in ('fork_joint', 'left_wheel_joint', 'right_wheel_joint')])
        elif topic == '/planner/plan':
            events.append([bags._seconds(m.stamp), bags._plan(m)])
        elif topic == '/supervisor/audit':
            events.append([bags._seconds(m.stamp), bags._audit(m)])
        elif m.pending:
            events.append([bags._seconds(m.stamp),
                           {'kind': 'request', 'action': bags._action(m.action)}])
    out = Path(work, 'motion')
    out.mkdir(parents=True, exist_ok=True)
    (out / f'{trial["info"]["trial_id"]}.json').write_text(json.dumps({
        'info': trial['info'], 'result': trial['result'],
        'events': sorted(events, key=lambda e: e[0]), 'joints': sorted(joints),
        'poses': {n: [[t, *p] for t, p in sorted(d.items())] for n, d in poses.items()}}))


if __name__ == '__main__':
    main()
