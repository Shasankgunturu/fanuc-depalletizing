from math import atan2, cos, sin, sqrt
from time import monotonic
import xml.etree.ElementTree as ET

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_path
from controller_manager_msgs.srv import ListControllers
from geometry_msgs.msg import Point, Pose, Quaternion
from moveit_msgs.action import ExecuteTrajectory
from moveit_msgs.msg import Constraints, JointConstraint, MoveItErrorCodes
from moveit_msgs.srv import GetCartesianPath, GetMotionPlan, GetPositionIK
import rclpy
from rclpy.action import ActionClient
from rclpy.wait_for_message import wait_for_message
from ros_gz_interfaces.msg import Contacts
from std_msgs.msg import Header
from std_srvs.srv import SetBool


def _pose(x, y, z, yaw):
    # Rz(yaw) Ry(pi/2) points TCP +X down in world coordinates.
    s, c = sin(yaw / 2) / sqrt(2), cos(yaw / 2) / sqrt(2)
    return Pose(position=Point(x=float(x), y=float(y), z=float(z)),
                orientation=Quaternion(x=-s, y=c, z=s, w=c))


class Motion:
    def __init__(self, node):
        self.node = node
        self.ik = node.create_client(GetPositionIK, '/compute_ik')
        self.plan = node.create_client(GetMotionPlan, '/plan_kinematic_path')
        self.cartesian = node.create_client(GetCartesianPath, '/compute_cartesian_path')
        self.execute = ActionClient(node, ExecuteTrajectory, '/execute_trajectory')
        for client in (self.plan, self.cartesian, self.ik):
            if not client.wait_for_service(timeout_sec=60):
                raise RuntimeError(f'{client.srv_name} unavailable')
        if not self.execute.wait_for_server(timeout_sec=60):
            raise RuntimeError('/execute_trajectory unavailable')
        controllers = node.create_client(ListControllers, '/controller_manager/list_controllers')
        if not controllers.wait_for_service(timeout_sec=30):
            raise RuntimeError('Controller manager unavailable')
        deadline = monotonic() + 45
        while monotonic() < deadline:
            status = self._wait(controllers.call_async(ListControllers.Request()))
            active = {c.name for c in status.controller if c.state == 'active'}
            if {'arm_controller', 'joint_state_broadcaster'} <= active:
                break
            rclpy.spin_once(node, timeout_sec=0.25)
        else:
            raise RuntimeError('Arm controllers did not start')

    def _wait(self, future):
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=120)
        if not future.done() or future.result() is None:
            raise RuntimeError('Motion interrupted')
        return future.result()

    def vacuum(self, service, enabled):
        if enabled:
            received, contact = wait_for_message(Contacts, self.node, '/suction/contact', time_to_wait=2.0)
            if not received or not contact.contacts:
                raise RuntimeError('No cup contact after descent')
        response = self._wait(service.call_async(SetBool.Request(data=enabled)))
        if not response.success:
            raise RuntimeError(response.message)
        self.node.get_logger().info(response.message)

    def _execute(self, trajectory):
        if not trajectory.joint_trajectory.points:
            raise RuntimeError('Empty trajectory')
        goal = ExecuteTrajectory.Goal(trajectory=trajectory)
        handle = self._wait(self.execute.send_goal_async(goal))
        if not handle.accepted:
            raise RuntimeError('Trajectory rejected')
        future = handle.get_result_async()
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=120)
        if not future.done():
            self._wait(handle.cancel_goal_async())
            result = self._wait(future)
            if result.status != GoalStatus.STATUS_CANCELED:
                raise RuntimeError(f'Trajectory timed out; final status={result.status}')
            raise RuntimeError('Trajectory timed out and was canceled')
        result = future.result()
        code = result.result.error_code.val
        if result.status != GoalStatus.STATUS_SUCCEEDED or code != MoveItErrorCodes.SUCCESS:
            raise RuntimeError(f'Execution failed: status={result.status}, MoveIt={code}')

    def _plan(self, joints):
        request = GetMotionPlan.Request()
        plan = request.motion_plan_request
        plan.group_name = 'manipulator'
        plan.pipeline_id = 'ompl'
        plan.start_state.is_diff = True
        plan.goal_constraints = [Constraints(joint_constraints=[
            JointConstraint(joint_name=name, position=float(angle), tolerance_above=0.001,
                            tolerance_below=0.001, weight=1.0) for name, angle in joints])]
        plan.num_planning_attempts = 1
        plan.allowed_planning_time = 5.0
        plan.max_velocity_scaling_factor = plan.max_acceleration_scaling_factor = 0.2
        response = self._wait(self.plan.call_async(request)).motion_plan_response
        if response.error_code.val != MoveItErrorCodes.SUCCESS:
            raise RuntimeError(f'Planning failed: MoveIt={response.error_code.val}')
        self._execute(response.trajectory)

    def move(self, x, y, z, yaw):
        request = GetPositionIK.Request()
        ik = request.ik_request
        ik.group_name = 'manipulator'
        ik.ik_link_name = 'tcp'
        ik.pose_stamped.header.frame_id = 'world'
        ik.pose_stamped.pose = _pose(x, y, z, yaw)
        ik.timeout.sec = 1
        ik.avoid_collisions = True
        # Seed an elbow-up solution so the forearm stays above the pallets.
        shoulder = atan2(y, x)
        ik.robot_state.is_diff = True
        ik.robot_state.joint_state.name = ['J1', 'J2', 'J3', 'J4', 'J5', 'J6']
        ik.robot_state.joint_state.position = [shoulder, 0.5, -0.25, 0.0, -0.8, yaw - shoulder]
        response = self._wait(self.ik.call_async(request))
        if response.error_code.val != MoveItErrorCodes.SUCCESS:
            raise RuntimeError(f'No valid approach pose: MoveIt={response.error_code.val}')
        joints = response.solution.joint_state
        self._plan(zip(joints.name, joints.position))

    def line(self, x, y, z, yaw):
        """Execute a complete collision-checked Cartesian segment."""
        request = GetCartesianPath.Request(
            header=Header(frame_id='world'), group_name='manipulator', link_name='tcp',
            waypoints=[_pose(x, y, z, yaw)], max_step=0.005, avoid_collisions=True,
            max_velocity_scaling_factor=0.2, max_acceleration_scaling_factor=0.2)
        request.start_state.is_diff = True
        response = self._wait(self.cartesian.call_async(request))
        code = response.error_code.val
        if code != MoveItErrorCodes.SUCCESS or response.fraction != 1.0:
            raise RuntimeError(f'Cartesian path failed: MoveIt={code}, fraction={response.fraction}')
        self._execute(response.solution)

    def home(self):
        config = get_package_share_path('depalletize_description') / 'config/moveit/workcell.srdf'
        joints = ET.parse(config).findall("group_state[@group='manipulator'][@name='home']/joint")
        if len(joints) != 6:
            raise RuntimeError('Expected six home joints in workcell.srdf')
        self._plan((joint.attrib['name'], joint.attrib['value']) for joint in joints)
