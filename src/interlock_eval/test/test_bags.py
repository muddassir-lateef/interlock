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

"""Reading a bag back, with messages stored late and out of order as the recorder can do."""

from geometry_msgs.msg import TransformStamped
from interlock_eval import bags
from interlock_interfaces.msg import AuditRecord, Plan
from rclpy.serialization import serialize_message
from rosbag2_py import ConverterOptions, SequentialWriter, StorageOptions, TopicMetadata
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage


def poses(second, x):
    t = TransformStamped(child_frame_id='forklift')
    t.header.stamp.sec = second
    t.transform.translation.x = x
    return TFMessage(transforms=[t])


def test_order_is_by_message_time(tmp_path):
    writer = SequentialWriter()
    writer.open(StorageOptions(uri=str(tmp_path / 'bag'), storage_id='mcap'),
                ConverterOptions('', ''))
    plan, audit = Plan(), AuditRecord(outcome=AuditRecord.OUTCOME_DONE)
    plan.stamp.sec, audit.stamp.sec = 1, 2
    messages = [
        ('/trial/info', String(data='{}')), ('/simulator/true_poses', poses(3, 3.0)),
        ('/supervisor/audit', audit), ('/simulator/true_poses', poses(9, 9.0)),
        ('/planner/plan', plan), ('/simulator/true_poses', poses(6, 6.0)),
        ('/simulator/true_poses', poses(1, 1.0)), ('/trial/result', String(data='{}'))]
    types = {'TFMessage': 'tf2_msgs/msg/TFMessage', 'String': 'std_msgs/msg/String',
             'Plan': 'interlock_interfaces/msg/Plan',
             'AuditRecord': 'interlock_interfaces/msg/AuditRecord'}
    for i, (topic, kind) in enumerate({t: types[type(m).__name__] for t, m in messages}.items()):
        writer.create_topic(TopicMetadata(i, topic, kind, 'cdr'))
    for i, (topic, m) in enumerate(messages):
        writer.write(topic, serialize_message(m), i)
    writer.close()
    trial = bags.read(tmp_path / 'bag')
    assert [e['kind'] for e in trial['events']] == ['plan', 'audit']
    assert trial['first']['forklift'][0] == 1.0
    assert trial['last']['forklift'][0] == 9.0
