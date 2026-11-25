#!/usr/bin/env python3
"""PC acceptance test. Synthetic detections are explicitly injected, never accuracy claims."""
import argparse
import os
import signal
import subprocess
import tempfile
import time
from pathlib import Path

os.environ["ROS_DOMAIN_ID"] = "87"
os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"

import cv2
import numpy as np
import rclpy
import torch
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from ultralytics.engine.results import Results
from vision_msgs.msg import Detection2DArray
from cube_detection.detector_node import CubeDetectorNode
from project_interfaces.msg import PickTargetArray
from project_control.dashboard_node import DashboardNode


def terminate(process):
    """Always clean the process group, including children of an exited launch process."""
    try:
        os.killpg(process.pid, signal.SIGINT)
    except ProcessLookupError:
        pass
    try:
        process.wait(timeout=10)
    except subprocess.TimeoutExpired:
        pass
    try:
        os.killpg(process.pid, signal.SIGKILL)
    except ProcessLookupError:
        pass
    process.wait()


def verify_bad_argument(*arguments):
    with tempfile.TemporaryFile(mode="w+") as log:
        process = subprocess.Popen(
            [
                "ros2",
                "launch",
                "project_bringup",
                "team_pc.launch.py",
                *arguments,
            ],
            stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            process.wait(timeout=15)
            log.seek(0)
            output = log.read()
            assert process.returncode != 0, output
            assert "[ERROR]" in output, output
            try:
                os.killpg(process.pid, 0)
            except ProcessLookupError:
                pass
            else:
                raise AssertionError("Invalid launch input left background nodes running")
        finally:
            terminate(process)
    print(
        f"PASS: rejected {' '.join(arguments)} without background nodes",
        flush=True,
    )


def verify_image_launch(image_path):
    """Exercise the actual common launch with the packaged model and a file source."""
    with tempfile.TemporaryFile(mode="w+") as log:
        process = subprocess.Popen(
            ["ros2", "launch", "project_bringup", "team_pc.launch.py",
             "use_hardware:=false", f"image_path:={image_path}"],
            stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        probe = None
        try:
            rclpy.init(args=[])
            probe = Node("file_launch_probe")
            images, detections = [], []
            probe.create_subscription(Image, "/pc_demo/camera/image_raw",
                                      images.append, qos_profile_sensor_data)
            probe.create_subscription(Detection2DArray, "/pc_demo/vision/detections",
                                      detections.append, 10)
            deadline = time.monotonic() + 45
            while time.monotonic() < deadline and not (images and detections):
                assert process.poll() is None, "Image launch exited before publishing"
                rclpy.spin_once(probe, timeout_sec=0.1)
            assert images and detections, "Common launch produced no image/detection pair"
            assert len(probe.get_publishers_info_by_topic("/pc_demo/vision/detections")) == 1
            print("PASS: common launch uses installed model and image path containing spaces", flush=True)
        except Exception:
            log.seek(0)
            print(log.read(), flush=True)
            raise
        finally:
            if probe is not None:
                probe.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
            terminate(process)


def run(dashboard):
    torch.set_num_threads(2)
    for arguments in (
        ("dashboard:=true~",),
        ("show_image:=true~",),
        ("use_hardware:=false", "image_path:=/no/such/robotik-image.png"),
        ("dashboard:=true",),
    ):
        verify_bad_argument(*arguments)
    with tempfile.TemporaryDirectory(prefix="robotik pc ") as folder, tempfile.TemporaryFile(mode="w+") as log:
        image_path = Path(folder) / "blank frame.png"
        blank = np.full((240, 320, 3), 255, dtype=np.uint8)
        marker_rgb = {
            "red": (180, 85, 63),
            "green": (115, 160, 100),
            "blue": (65, 85, 140),
            "turquoise": (65, 120, 170),
            "yellow": (200, 200, 90),
        }
        marker_positions = {
            "red": (60, 50),
            "green": (120, 50),
            "blue": (180, 50),
            "turquoise": (60, 180),
            "yellow": (260, 50),
        }
        for name, rgb in marker_rgb.items():
            cv2.circle(
                blank,
                marker_positions[name],
                10,
                tuple(reversed(rgb)),
                thickness=-1,
            )
        assert cv2.imwrite(str(image_path), blank)
        verify_image_launch(image_path)
        process = subprocess.Popen(
            ["ros2", "launch", "project_bringup", "team_pc.launch.py",
             "use_hardware:=false", "detector:=false",
             f"dashboard:={str(dashboard).lower()}",
             "object_timeout_sec:=2.0", "workspace_x_min:=-1.0", "workspace_x_max:=1.0",
             "workspace_y_min:=0.0", "workspace_y_max:=1.0"],
            stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        detector = probe = executor = startup_dashboard = None
        try:
            rclpy.init(args=["--ros-args", "-r", "__ns:=/pc_demo",
                             "-p", f"image_path:={image_path}"])
            detector = CubeDetectorNode()
            probe = Node("pc_integration_test")
            executor = SingleThreadedExecutor()
            executor.add_node(detector)
            executor.add_node(probe)
            if not dashboard:
                startup_dashboard = DashboardNode()
                executor.add_node(startup_dashboard)
            images, arrays, targets, states, errors, readiness, stop_confirmations = (
                [], [], [], [], [], [], []
            )
            vision_readiness, calibration_status = [], []
            status_qos = QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            probe.create_subscription(Image, "camera/image_raw", images.append, qos_profile_sensor_data)
            probe.create_subscription(Detection2DArray, "vision/detections", arrays.append, 10)
            probe.create_subscription(PickTargetArray, "pick_targets", targets.append, 10)
            probe.create_subscription(String, "system_state", lambda m: states.append(m.data), status_qos)
            probe.create_subscription(String, "error_status", lambda m: errors.append(m.data), status_qos)
            probe.create_subscription(Bool, "robot_ready", lambda m: readiness.append(m.data), 10)
            probe.create_subscription(
                Bool, "vision_ready", lambda m: vision_readiness.append(m.data), 10
            )
            probe.create_subscription(
                String,
                "calibration_status",
                lambda m: calibration_status.append(m.data),
                QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
            )
            probe.create_subscription(
                Bool, "stop_confirmed", lambda m: stop_confirmations.append(m.data), status_qos)
            clients = {name: probe.create_client(Trigger, name) for name in (
                "start_cycle", "stop_cycle", "reset_cycle")}

            def wait(predicate, timeout=15):
                deadline = time.monotonic() + timeout
                while time.monotonic() < deadline:
                    assert process.poll() is None, "Common launch exited unexpectedly"
                    executor.spin_once(timeout_sec=0.02)
                    if predicate():
                        return
                raise AssertionError(f"Timed out; states={states}; errors={errors}")

            def spin_for(seconds):
                until = time.monotonic() + seconds
                while time.monotonic() < until:
                    executor.spin_once(timeout_sec=0.02)

            def call(name):
                client = clients[name]
                wait(client.service_is_ready)
                future = client.call_async(Trigger.Request())
                wait(future.done)
                response = future.result()
                assert response.success, response.message

            wait(
                lambda: images and arrays and states and readiness and vision_readiness,
                timeout=45,
            )
            if not dashboard:
                spin_for(0.3)
                assert not targets, "Calibration ran before a dashboard/startup request"
                startup_dashboard.begin_startup_calibration()
                wait(lambda: startup_dashboard.process_text.startswith(
                    "Kalibrierung angefordert;"
                ) or startup_dashboard.process_text == "Kamerakalibrierung abgeschlossen.")
            wait(
                lambda: any("Abgeschlossen (affin)" in status for status in calibration_status),
                timeout=15,
            )
            assert vision_readiness[-1], "Detector did not report readiness"
            if startup_dashboard is not None:
                assert startup_dashboard.calibration_text.startswith("Abgeschlossen (affin)")
                assert startup_dashboard.is_vision_ready()
                assert "warte auf alle fünf RGB-Farbmarkierungen" not in (
                    startup_dashboard.process_text
                )
            assert images[-1].width == 320 and images[-1].height == 240
            assert images[-1].encoding == "bgr8"
            source_stamps = {(m.header.stamp.sec, m.header.stamp.nanosec) for m in images}
            assert any((m.header.stamp.sec, m.header.stamp.nanosec) in source_stamps for m in arrays)
            assert arrays[-1].header.frame_id == "camera_optical_frame"
            print("PASS: team YOLO model loads and publishes real inference from a calibration-only image; "
                  f"last detection count={len(arrays[-1].detections)} (no accuracy claim)", flush=True)

            # Controlled results exercise conversion and the actual ROS connection to the FSM.
            mode = ["empty"]
            def fixture_predict(source, **kwargs):
                boxes = torch.empty((0, 6))
                if mode[0] == "cube":
                    boxes = torch.tensor([[140, 100, 180, 140, 0.99, 0]])
                elif mode[0] == "low":
                    boxes = torch.tensor([[140, 100, 180, 140, 0.20, 0]])
                return [Results(orig_img=source, path="controlled-test-image",
                                names={0: "Cube"}, boxes=boxes)]
            detector.model.predict = fixture_predict
            count = len(arrays)
            wait(lambda: len(arrays) > count and not arrays[-1].detections)
            assert states[-1] == "IDLE"
            call("start_cycle")
            wait(lambda: states[-1] == "SEARCH_OBJECT")
            spin_for(0.7)
            assert states[-1] == "SEARCH_OBJECT", states
            print("PASS: motion mock does not invent a target for an empty detection array", flush=True)
            mode[0] = "low"
            wait(lambda: states[-1] == "ERROR")
            wait(lambda: bool(errors) and errors[-1].startswith("E002"))
            wait(lambda: False in stop_confirmations and stop_confirmations[-1])
            assert not arrays[-1].detections
            print("PASS: below-threshold detection is filtered; search times out with E002", flush=True)

            mode[0] = "cube"
            wait(lambda: arrays[-1].detections and targets[-1].targets)
            match = arrays[-1].detections[0]
            assert match.bbox.center.position.x == 160
            assert match.bbox.center.position.y == 120
            assert match.bbox.size_x == 40 and match.bbox.size_y == 40
            assert match.header == arrays[-1].header
            assert abs(match.results[0].hypothesis.score - 0.99) < 1e-6
            assert targets[-1].targets[0].class_id == "Cube"
            assert targets[-1].targets[0].confidence >= 0.70
            assert targets[-1].header.frame_id == "base_link"
            assert abs(targets[-1].targets[0].grasp_pose.pose.position.z - (-0.075)) < 1e-6
            print("PASS: controlled YOLO result becomes typed pixel box and PickTarget", flush=True)

            for number in (1, 2):
                call("reset_cycle")
                wait(lambda: states[-1] == "IDLE")
                first = len(states)
                call("start_cycle")
                wait(lambda: states[-1] in ("FINISHED", "ERROR"))
                assert states[-1] == "FINISHED", states[first:]
                expected = ("INITIAL_GRIPPER_OPEN", "MOVE_TO_HOME", "SEARCH_OBJECT",
                            "MOVE_TO_OBJECT", "GRIP_OBJECT",
                            "MOVE_TO_TARGET", "RELEASE_OBJECT", "RETURN_HOME", "FINISHED")
                assert all(s in states[first:] for s in expected), states[first:]
                print(f"PASS: controlled detection completes FSM cycle {number} with motion simulation", flush=True)

            call("reset_cycle")
            wait(lambda: states[-1] == "IDLE")
            call("start_cycle")
            wait(lambda: states[-1] == "MOVE_TO_OBJECT")
            call("stop_cycle")
            wait(lambda: states[-1] == "STOPPED")
            wait(lambda: False in stop_confirmations and stop_confirmations[-1])
            spin_for(1.0)
            assert states[-1] == "STOPPED", states
            call("reset_cycle")
            wait(lambda: states[-1] == "IDLE")
            print("PASS: software STOP persists and RESET restores IDLE", flush=True)
            names = [name for name, ns in probe.get_node_names_and_namespaces() if ns == "/pc_demo"]
            assert len(names) == len(set(names)), names
            if dashboard:
                assert "dashboard_node" in names, names
                print("PASS: dashboard participates in the tested ROS namespace", flush=True)
        except Exception:
            log.seek(0)
            print(log.read(), flush=True)
            raise
        finally:
            if executor is not None:
                executor.shutdown()
            for node in (detector, probe, startup_dashboard):
                if node is not None:
                    node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
            terminate(process)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--dashboard", action="store_true",
                        help="Show the dashboard during the automated acceptance test")
    run(parser.parse_args().dashboard)
