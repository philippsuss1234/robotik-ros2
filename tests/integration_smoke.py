#!/usr/bin/env python3
"""Exercise the shared ROS interfaces and the existing Student 3 state machine."""
import os
import signal
import subprocess
import tempfile
import time

os.environ['ROS_DOMAIN_ID'] = '86'
os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'

import cv2
import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose
from project_interfaces.action import MoveToPose, SetGripper
from project_interfaces.msg import PickTargetArray


def wait(node, predicate, timeout=20):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
        if predicate():
            return
    raise AssertionError('Timed out waiting for the expected ROS response')


def spin_for(node, seconds):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.05)


def stamp(header):
    return header.stamp.sec, header.stamp.nanosec


def verify_invalid_dashboard_argument():
    """Reject malformed launch input without leaving any background nodes."""
    with tempfile.TemporaryFile(mode='w+') as log:
        process = subprocess.Popen(
            ['ros2', 'launch', 'project_bringup', 'team_mock.launch.py', 'dashboard:=true~'],
            stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            process.wait(timeout=15)
            log.seek(0)
            output = log.read()
            assert process.returncode != 0, output
            assert 'not valid' in output, output
            try:
                os.killpg(process.pid, 0)
            except ProcessLookupError:
                pass
            else:
                raise AssertionError('Invalid launch input left background processes running')
            print('PASS: invalid dashboard argument rejected before any nodes start')
        finally:
            try:
                os.killpg(process.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
            process.wait()


def verify_team_pc_typed_flow():
    with tempfile.TemporaryFile(mode='w+') as log:
        process = subprocess.Popen(
            ['ros2', 'launch', 'project_bringup', 'team_pc.launch.py',
             'use_hardware:=false', 'detector:=false', 'object_timeout_sec:=5.0',
             'workspace_x_min:=-1.0', 'workspace_x_max:=1.0',
             'workspace_y_min:=0.0', 'workspace_y_max:=1.0'],
            stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        node = None
        try:
            rclpy.init()
            node = Node('team_pc_typed_integration_test')
            states, targets, readiness = [], [], []
            qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            node.create_subscription(
                String, '/pc_demo/system_state',
                lambda message: states.append(message.data), qos)
            node.create_subscription(
                PickTargetArray, '/pc_demo/pick_targets', targets.append, 10)
            node.create_subscription(
                Bool, '/pc_demo/robot_ready',
                lambda message: readiness.append(message.data), 10)
            image_pub = node.create_publisher(Image, '/pc_demo/camera/image_raw', 10)
            detection_pub = node.create_publisher(
                Detection2DArray, '/pc_demo/vision/detections', 10)
            start = node.create_client(Trigger, '/pc_demo/start_cycle')
            calibrate = node.create_client(Trigger, '/pc_demo/calibrate_camera')

            wait(
                node,
                lambda: (
                    start.service_is_ready()
                    and len(readiness) >= 2
                    and all(readiness[-2:])
                    and states
                ),
            )
            wait(
                node,
                lambda: (
                    node.get_subscriptions_info_by_topic('/pc_demo/camera/image_raw')
                    and node.get_subscriptions_info_by_topic('/pc_demo/vision/detections')
                ),
            )
            response_future = start.call_async(Trigger.Request())
            wait(node, response_future.done)
            assert response_future.result().success, response_future.result().message
            wait(node, lambda: states[-1] == 'SEARCH_OBJECT')

            image = Image()
            image.height, image.width = 480, 640
            image.encoding = 'rgb8'
            image.step = 640 * 3
            frame = np.zeros((image.height, image.width, 3), dtype=np.uint8)
            marker_rgb = {
                'red': (175, 75, 50),
                'green': (120, 150, 60),
                'blue': (65, 85, 150),
                'turquoise': (110, 190, 215),
                'yellow': (200, 200, 90),
            }
            robot_points_m = {
                'red': (-0.0032, 0.631),
                'green': (0.1709, 0.4173),
                'blue': (0.0763, 0.631),
                'turquoise': (0.11521, 0.631),
                'yellow': (0.1992, 0.631),
            }
            marker_positions = {
                name: (
                    round(300 + point[0] * 1000),
                    round(350 - point[1] * 300),
                )
                for name, point in robot_points_m.items()
            }
            for name, rgb in marker_rgb.items():
                cv2.circle(frame, marker_positions[name], 10, rgb, thickness=-1)
            image.data = frame.tobytes()
            image.header.frame_id = 'camera_optical_frame'

            detection = Detection2D()
            detection.id = 'pc_demo_object'
            detection.bbox.center.position.x = 320.0
            detection.bbox.center.position.y = 240.0
            detection.bbox.size_x, detection.bbox.size_y = 40.0, 40.0
            hypothesis = ObjectHypothesisWithPose()
            hypothesis.hypothesis.class_id = 'Cube'
            hypothesis.hypothesis.score = 0.99
            detection.results = [hypothesis]

            image.header.stamp = node.get_clock().now().to_msg()
            detection.header = image.header
            array = Detection2DArray()
            array.header = image.header
            array.detections = [detection]
            image_pub.publish(image)
            detection_pub.publish(array)
            spin_for(node, 0.2)
            assert not targets, 'PickTargets were published before the dashboard calibration request'

            wait(node, calibrate.service_is_ready)
            calibration_future = calibrate.call_async(Trigger.Request())
            wait(node, calibration_future.done)
            assert calibration_future.result().success, calibration_future.result().message

            for _ in range(10):
                image.header.stamp = node.get_clock().now().to_msg()
                detection.header = image.header
                array = Detection2DArray()
                array.header = image.header
                array.detections = [detection]
                image_pub.publish(image)
                detection_pub.publish(array)
                spin_for(node, 0.1)
                if states[-1] != 'SEARCH_OBJECT':
                    break

            wait(node, lambda: targets and targets[-1].targets)
            wait(node, lambda: states[-1] == 'FINISHED')
            target = targets[-1].targets[0]
            assert target.class_id == 'Cube'
            assert targets[-1].header.frame_id == 'base_link'
            assert -1.0 <= target.grasp_pose.pose.position.x <= 1.0
            assert 0.0 <= target.grasp_pose.pose.position.y <= 1.0
            assert abs(target.grasp_pose.pose.position.z - (-0.075)) < 1e-6
            print('PASS: team_pc typed detections complete a cycle without detector dependency')
        except Exception:
            log.seek(0)
            print(log.read())
            print(f'PC integration states={states}; target_messages={len(targets)}')
            raise
        finally:
            if node is not None:
                node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
            try:
                os.killpg(process.pid, signal.SIGINT)
            except ProcessLookupError:
                pass
            try:
                process.wait(timeout=12)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait()


def verify_launch_cycle(package, launch_file, namespace, require_action_servers=False):
    with tempfile.TemporaryFile(mode='w+') as log:
        process = subprocess.Popen(
            ['ros2', 'launch', package, launch_file],
            stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        node = None
        try:
            rclpy.init()
            node = Node('launch_cycle_test')
            prefix = f'/{namespace}' if namespace else ''
            states, readiness, targets, motion_status, gripper_status, errors = (
                [], [], [], [], [], []
            )
            qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            node.create_subscription(
                String, f'{prefix}/system_state',
                lambda message: states.append(message.data), qos)
            node.create_subscription(
                Bool, f'{prefix}/robot_ready',
                lambda message: readiness.append(message.data), 10)
            node.create_subscription(
                PickTargetArray, f'{prefix}/pick_targets', targets.append, 10)
            node.create_subscription(
                String, f'{prefix}/motion_status',
                lambda message: motion_status.append(message.data), 10)
            node.create_subscription(
                String, f'{prefix}/gripper_status',
                lambda message: gripper_status.append(message.data), 10)
            node.create_subscription(
                String, f'{prefix}/error_status',
                lambda message: errors.append(message.data), qos)
            start = node.create_client(Trigger, f'{prefix}/start_cycle')
            motion = ActionClient(
                node,
                MoveToPose,
                f'{prefix}/motion/move_to_pose',
            )
            gripper = ActionClient(
                node,
                SetGripper,
                f'{prefix}/gripper/set_state',
            )

            wait(
                node,
                lambda: (
                    start.service_is_ready()
                    and readiness
                    and any(readiness)
                    and states
                ),
            )
            if require_action_servers:
                wait(
                    node,
                    lambda: (
                        motion.server_is_ready()
                        and gripper.server_is_ready()
                    ),
                )
            response = start.call_async(Trigger.Request())
            wait(node, response.done)
            assert response.result().success, response.result().message
            wait(
                node,
                lambda: states[-1] in ('FINISHED', 'ERROR'),
                timeout=20,
            )
            assert states[-1] == 'FINISHED', (
                f'{states=}, {len(targets)=}, {motion_status=}, '
                f'{gripper_status=}, {errors=}'
            )
            print(f'PASS: {package} {launch_file} completes a pick-and-place cycle')
        except Exception:
            log.seek(0)
            print(log.read())
            print(
                f'launch states={states}; targets={len(targets)}; '
                f'motion={motion_status}; gripper={gripper_status}; '
                f'readiness={readiness}; errors={errors}'
            )
            raise
        finally:
            if node is not None:
                node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
            try:
                os.killpg(process.pid, signal.SIGINT)
            except ProcessLookupError:
                pass
            try:
                process.wait(timeout=12)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait()


def main():
    verify_invalid_dashboard_argument()
    with tempfile.TemporaryFile(mode='w+') as log:
        process = subprocess.Popen(
            ['ros2', 'launch', 'project_bringup', 'team_mock.launch.py'],
            stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        node = None
        try:
            rclpy.init()
            node = Node('team_integration_test')
            images, detections, targets, states, readiness, stop_confirmations = (
                [], [], [], [], [], []
            )
            node.create_subscription(Image, '/mock_v1/camera/image_raw', images.append, qos_profile_sensor_data)
            node.create_subscription(Detection2DArray, '/mock_v1/vision/detections', detections.append, 10)
            node.create_subscription(PickTargetArray, '/mock_v1/pick_targets', targets.append, 10)
            node.create_subscription(
                String, '/mock_v1/system_state', lambda message: states.append(message.data),
                QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
            node.create_subscription(
                Bool, '/mock_v1/robot_ready',
                lambda message: readiness.append(message.data), 10)
            node.create_subscription(
                Bool, '/mock_v1/stop_confirmed',
                lambda message: stop_confirmations.append(message.data),
                QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
            start = node.create_client(Trigger, '/mock_v1/start_cycle')
            reset = node.create_client(Trigger, '/mock_v1/reset_cycle')
            stop = node.create_client(Trigger, '/mock_v1/stop_cycle')
            motion = ActionClient(node, MoveToPose, '/mock_v1/motion/move_to_pose')

            wait(node, lambda: images and detections and targets and states and start.service_is_ready())
            wait(
                node,
                lambda: (
                    any(
                        stamp(detection.header) in {
                            stamp(image.header) for image in images
                        }
                        for detection in detections
                    )
                    and any(
                        stamp(target.header) in {
                            stamp(image.header) for image in images
                        }
                        for target in targets
                    )
                ),
            )
            source_stamps = {stamp(image.header) for image in images}
            assert any(stamp(detection.header) in source_stamps for detection in detections)
            assert any(stamp(target.header) in source_stamps for target in targets)
            target = targets[-1]
            assert target.is_mock and target.header.frame_id == 'mock_base_link'
            assert target.targets[0].confidence == 0.99
            assert target.targets[0].grasp_pose.header == target.header
            assert abs(target.targets[0].grasp_pose.pose.position.x - 0.4) < 1e-6
            assert abs(target.targets[0].grasp_pose.pose.position.y) < 1e-6
            print('PASS: camera -> standard 2D detections -> typed mock grasp poses')

            def call(client):
                wait(node, client.service_is_ready)
                future = client.call_async(Trigger.Request())
                wait(node, future.done)
                response = future.result()
                assert response.success, response.message
                return response

            wait(node, lambda: readiness and any(readiness))
            call(start)
            wait(node, lambda: states[-1] in ('FINISHED', 'ERROR'))
            assert states[-1] == 'FINISHED', states
            expected = ['INITIAL_GRIPPER_OPEN', 'MOVE_TO_HOME', 'SEARCH_OBJECT',
                        'MOVE_TO_OBJECT', 'GRIP_OBJECT', 'MOVE_TO_TARGET',
                        'RELEASE_OBJECT', 'RETURN_HOME', 'FINISHED']
            assert all(state in states for state in expected), states
            print('PASS: existing Student 3 state machine completes a typed-action cycle')

            call(reset)
            call(start)
            wait(node, lambda: states[-1] == 'MOVE_TO_OBJECT')
            spin_for(node, 0.15)
            call(stop)
            reset_future = reset.call_async(Trigger.Request())
            wait(node, reset_future.done)
            assert not reset_future.result().success
            assert 'Stillstand' in reset_future.result().message
            wait(node, lambda: states[-1] == 'STOPPED')
            wait(node, lambda: False in stop_confirmations and stop_confirmations[-1])
            spin_for(node, 1.0)
            assert states[-1] == 'STOPPED', states
            call(reset)
            wait(node, lambda: states[-1] == 'IDLE')
            print('PASS: STOP does not resume on late action results')

            wait(node, motion.server_is_ready)
            invalid = MoveToPose.Goal()
            invalid.target.header.frame_id = 'base_link'
            invalid.target.pose.orientation.w = 1.0
            future = motion.send_goal_async(invalid)
            wait(node, future.done)
            assert not future.result().accepted
            print('PASS: mock actuator rejects a real robot frame')

            goal = MoveToPose.Goal()
            goal.target = targets[-1].targets[0].grasp_pose
            goal.mock_mode = True
            feedback = []
            future = motion.send_goal_async(goal, feedback_callback=feedback.append)
            wait(node, future.done)
            handle = future.result()
            assert handle.accepted
            result_future = handle.get_result_async()
            wait(node, lambda: len(feedback) > 0)
            cancel = handle.cancel_goal_async()
            wait(node, cancel.done)
            assert len(cancel.result().goals_canceling) == 1
            wait(node, result_future.done)
            result = result_future.result()
            assert result.status == GoalStatus.STATUS_CANCELED
            assert not result.result.success and result.result.error_code == result.result.CANCELLED
            print('PASS: action feedback and cancellation acknowledgement')
        except Exception:
            log.seek(0)
            print(log.read())
            raise
        finally:
            if node is not None:
                node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
            try:
                os.killpg(process.pid, signal.SIGINT)
            except ProcessLookupError:
                pass
            try:
                process.wait(timeout=12)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait()

    verify_team_pc_typed_flow()
    verify_launch_cycle(
        'project_bringup',
        'full_mock_system.launch.py',
        '',
        require_action_servers=True,
    )
    verify_launch_cycle('project_control', 'mock_demo.launch.py', 'mock')


if __name__ == '__main__':
    main()
