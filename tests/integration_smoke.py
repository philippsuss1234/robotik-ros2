#!/usr/bin/env python3
"""Exercise the shared ROS interfaces and the existing Student 3 state machine."""
import os
import signal
import subprocess
import tempfile
import time

os.environ['ROS_DOMAIN_ID'] = '86'
os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'

import rclpy
from action_msgs.msg import GoalStatus
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String
from std_srvs.srv import Trigger
from vision_msgs.msg import Detection2DArray
from project_interfaces.action import MoveToPose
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
            images, detections, targets, states = [], [], [], []
            node.create_subscription(Image, '/mock_v1/camera/image_raw', images.append, qos_profile_sensor_data)
            node.create_subscription(Detection2DArray, '/mock_v1/vision/detections', detections.append, 10)
            node.create_subscription(PickTargetArray, '/mock_v1/pick_targets', targets.append, 10)
            node.create_subscription(
                String, '/mock_v1/system_state', lambda message: states.append(message.data),
                QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
            start = node.create_client(Trigger, '/mock_v1/start_cycle')
            reset = node.create_client(Trigger, '/mock_v1/reset_cycle')
            stop = node.create_client(Trigger, '/mock_v1/stop_cycle')
            motion = ActionClient(node, MoveToPose, '/mock_v1/motion/move_to_pose')

            wait(node, lambda: images and detections and targets and states and start.service_is_ready())
            spin_for(node, 1.0)
            source_stamps = {stamp(image.header) for image in images}
            assert any(stamp(detection.header) in source_stamps for detection in detections)
            assert any(stamp(target.header) in source_stamps for target in targets)
            target = targets[-1]
            assert target.is_mock and target.header.frame_id == 'mock_base_link'
            assert target.targets[0].confidence == 0.99
            assert target.targets[0].grasp_pose.header == target.header
            print('PASS: camera -> standard 2D detections -> typed mock grasp poses')

            def call(client):
                wait(node, client.service_is_ready)
                future = client.call_async(Trigger.Request())
                wait(node, future.done)
                response = future.result()
                assert response.success, response.message
                return response

            call(start)
            wait(node, lambda: states[-1] in ('FINISHED', 'ERROR'))
            assert states[-1] == 'FINISHED', states
            expected = ['SEARCH_OBJECT', 'MOVE_TO_OBJECT', 'GRIP_OBJECT', 'MOVE_TO_TARGET',
                        'RELEASE_OBJECT', 'RETURN_HOME', 'FINISHED']
            assert all(state in states for state in expected), states
            print('PASS: existing Student 3 state machine completes a typed-action cycle')

            call(reset)
            call(start)
            wait(node, lambda: states[-1] == 'MOVE_TO_OBJECT')
            spin_for(node, 0.15)
            call(stop)
            wait(node, lambda: states[-1] == 'STOPPED')
            spin_for(node, 2.0)
            assert states[-1] == 'STOPPED', states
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


if __name__ == '__main__':
    main()
