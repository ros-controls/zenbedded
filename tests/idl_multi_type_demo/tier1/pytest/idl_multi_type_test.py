# Copyright 2026 Open Source Robotics Foundation, Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import queue
import threading

import pytest
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import Imu, JointState
from twister_harness import DeviceAdapter

TIMEOUT_SEC = 10.0

IMU_TOPIC = "/robot/imu"
ODOM_TOPIC = "/robot/odom"
CMD_VEL_TOPIC = "/robot/cmd_vel"
JOINT_CMD_TOPIC = "/robot/joint_state_cmd"

JOINT_NAMES = ["shoulder", "elbow"]
FRAME_ID = "base_link"


class IdlHostNode(Node):
    def __init__(self):
        super().__init__("idl_multi_host_node")
        self.imu_queue = queue.Queue()
        self.odom_queue = queue.Queue()

        self.sub_imu = self.create_subscription(
            Imu, IMU_TOPIC, lambda msg: self.imu_queue.put(msg), 10
        )
        self.sub_odom = self.create_subscription(
            Twist, ODOM_TOPIC, lambda msg: self.odom_queue.put(msg), 10
        )

        self.pub_cmd_vel = self.create_publisher(Twist, CMD_VEL_TOPIC, 10)
        self.pub_joint_cmd = self.create_publisher(JointState, JOINT_CMD_TOPIC, 10)

    def publish_cmd_vel(self, linear_x):
        msg = Twist()
        msg.linear.x = linear_x
        self.pub_cmd_vel.publish(msg)

    def publish_joint_cmd(self, position):
        msg = JointState()
        msg.header.frame_id = FRAME_ID
        msg.name = list(JOINT_NAMES)
        msg.position = list(position)
        msg.velocity = [0.25, 0.75]
        msg.effort = [0.0, 0.0]
        self.pub_joint_cmd.publish(msg)


class IdlHostContext:
    def __enter__(self):
        rclpy.init()
        self.node = IdlHostNode()
        self.executor_thread = threading.Thread(target=rclpy.spin, args=(self.node,), daemon=True)
        self.executor_thread.start()
        return self.node

    def __exit__(self, exc_type, exc_val, exc_tb):
        rclpy.shutdown()
        self.executor_thread.join(timeout=1.0)


@pytest.fixture
def host_context(zenoh_router):
    return IdlHostContext


def test_idl_local_selftest_passes(dut: DeviceAdapter):
    """The generated codecs must round-trip locally before any network I/O."""
    dut.readlines_until(regex=r"\[SELFTEST\] Imu .*: PASS", timeout=TIMEOUT_SEC)
    dut.readlines_until(regex=r"\[SELFTEST\] Twist .*: PASS", timeout=TIMEOUT_SEC)
    dut.readlines_until(regex=r"\[SELFTEST\] JointState .*: PASS", timeout=TIMEOUT_SEC)
    dut.readlines_until(
        regex=r"\[SELFTEST\] JointState byte-parity vs zcdr: PASS", timeout=TIMEOUT_SEC
    )
    dut.readlines_until(regex=r"\[SELFTEST\] overall: PASS", timeout=TIMEOUT_SEC)


def test_idl_mcu_publishes_imu(zenoh_router, dut: DeviceAdapter, host_context):
    """MCU -> host: sensor_msgs/Imu with nested messages and fixed arrays."""
    dut.readlines_until(regex=r"\[SYS\] Entering IDL demo loop", timeout=TIMEOUT_SEC)

    with host_context() as node:
        msg = node.imu_queue.get(timeout=TIMEOUT_SEC)
        assert msg.header.frame_id == "imu_link"
        assert msg.orientation.w == 1.0
        assert msg.angular_velocity.z == 0.5
        assert abs(msg.linear_acceleration.y - 9.81) < 1e-6
        assert msg.orientation_covariance[0] == -1.0


def test_idl_mcu_publishes_twist(zenoh_router, dut: DeviceAdapter, host_context):
    """MCU -> host: geometry_msgs/Twist."""
    dut.readlines_until(regex=r"\[SYS\] Entering IDL demo loop", timeout=TIMEOUT_SEC)

    with host_context() as node:
        msg = node.odom_queue.get(timeout=TIMEOUT_SEC)
        assert msg.linear.x >= 1.0


def test_idl_host_commands_twist(zenoh_router, dut: DeviceAdapter, host_context):
    """Host -> MCU: geometry_msgs/Twist parsed by the generated inbound codec."""
    dut.readlines_until(regex=r"\[SYS\] Entering IDL demo loop", timeout=TIMEOUT_SEC)

    with host_context() as node:
        timer = node.create_timer(0.1, lambda: node.publish_cmd_vel(4.0))
        try:
            dut.readlines_until(
                regex=r"\[CB\] Twist cmd: lin=\[4\.00 0\.00 0\.00\]", timeout=TIMEOUT_SEC
            )
        finally:
            node.destroy_timer(timer)


def test_idl_host_commands_joint_state(zenoh_router, dut: DeviceAdapter, host_context):
    """Host -> MCU: JointState with a string sequence and numeric sequences."""
    dut.readlines_until(regex=r"\[SYS\] Entering IDL demo loop", timeout=TIMEOUT_SEC)

    with host_context() as node:
        timer = node.create_timer(0.1, lambda: node.publish_joint_cmd([1.5, -2.5]))
        try:
            dut.readlines_until(
                regex=r"\[CB\] JointState cmd: .*pos=\[1\.50 -2\.50\] vel=\[0\.25 0\.75\]",
                timeout=TIMEOUT_SEC,
            )
        finally:
            node.destroy_timer(timer)
