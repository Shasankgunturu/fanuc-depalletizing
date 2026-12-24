"""Contact-triggered Gazebo suction, adapted from Das2905/vacuum-sorting-cell
(task/suction_node.py and task/gzcli.py). MIT license:

Copyright (c) 2026 Sourav Das

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
"""

from time import monotonic, sleep

from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.empty_pb2 import Empty
from gz.msgs10.entity_plugin_v_pb2 import EntityPlugin_V
from gz.msgs10.scene_pb2 import Scene
from gz.msgs10.serialized_map_pb2 import SerializedStepMap
from gz.transport13 import Node as Transport
import rclpy
from rclpy.node import Node
from ros_gz_interfaces.msg import Contacts
from std_srvs.srv import SetBool


class Vacuum(Node):
    def __init__(self):
        super().__init__('vacuum')
        self.gz = Transport()
        self.cartons = set(self.declare_parameter('cartons', ['']).value)
        self.touching = set()
        self.last_contact = 0.0
        self.target = None
        self.commands = {}
        self.joints = {}
        for name in self.cartons:
            base = f'/suction/{name}'

            for command in ('attach', 'detach'):
                self.commands[name, command] = self.gz.advertise(f'{base}/{command}', Empty)
        self.create_subscription(Contacts, '/suction/contact', self.contact, 1)
        self.create_service(SetBool, '/suction/set', self.set_vacuum)

    def contact(self, msg):
        self.touching = {entity.name.split('::')[0] for c in msg.contacts
                         for entity in (c.collision1, c.collision2)} & self.cartons
        self.last_contact = monotonic()

    def attached(self, name):
        # The initial state topic can fire before discovery. Check the actual joint instead.
        ok, result = self.gz.request('/world/warehouse/state', Empty(), Empty, SerializedStepMap, 500)
        if not ok:
            return None
        return any(c.component == self.joints[name] for entity in result.state.entities.values()
                   for c in entity.components.values())

    def load_joint(self, name):
        # Harmonic attaches immediately on load, so create each joint only at first contact.
        ok, scene = self.gz.request('/world/warehouse/scene/info', Empty(), Empty, Scene, 1500)
        if not ok:
            return False
        models = {m.name: m for m in scene.model}
        try:
            robot = models['crx']
            cup = next(link.id for link in robot.link if link.name == 'vacuum_gripper')
            body = next(link.id for link in models[name].link if link.name == 'body')
        except (KeyError, StopIteration):
            return False
        # gz-sim8 serializes DetachableJoint as 'parentLink childLink jointType'.
        self.joints[name] = f'{cup} {body} fixed'.encode()
        base = f'/suction/{name}'
        req = EntityPlugin_V()
        req.entity.id = robot.id
        req.plugins.add(name='gz::sim::systems::DetachableJoint', filename='gz-sim-detachable-joint-system',
                        innerxml=f'<parent_link>vacuum_gripper</parent_link><child_model>{name}</child_model>'
                                 f'<child_link>body</child_link><attach_topic>{base}/attach</attach_topic>'
                                 f'<detach_topic>{base}/detach</detach_topic><output_topic>{base}/state</output_topic>')
        ok, reply = self.gz.request('/world/warehouse/entity/system/add', req, EntityPlugin_V, Boolean, 2000)
        return ok and reply.data

    def set_vacuum(self, req, res):
        if req.data and self.target is not None:
            res.success = self.attached(self.target) is True
            res.message = f'Attached {self.target}' if res.success else 'Request release before retrying'
            return res
        if req.data:
            if len(self.touching) != 1 or monotonic() - self.last_contact > 0.1:
                res.message = 'Expected contact with exactly one carton'
                return res
            self.target = next(iter(self.touching))
        name = self.target
        if name is None:
            res.success, res.message = True, 'Released'
            return res
        if name not in self.joints:
            if not self.load_joint(name):
                if name not in self.joints:
                    self.target = None
                res.message = 'Joint load failed; request release before retrying'
                return res
        else:
            command = self.commands[name, 'attach' if req.data else 'detach']
            if not command.has_connections():
                res.message = 'Joint control unavailable'
                return res
            command.publish(Empty())
        deadline = monotonic() + 2
        while monotonic() < deadline:
            sleep(0.05)
            if self.attached(name) == req.data:
                res.success = True
                break
        if res.success:
            res.message = f'Attached {name}' if req.data else 'Released'
            if not req.data:
                self.target = None
                self.touching.clear()
        else:
            res.message = 'No joint confirmation; stop motion and request release'
        return res


def main(args=None):
    rclpy.init(args=args)
    node = Vacuum()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
