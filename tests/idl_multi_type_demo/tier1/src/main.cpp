// Copyright 2026 Open Source Robotics Foundation, Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.
//
// Minimal multi-type demo for IDL-generated, statically sized codecs.
//
// One node holds four typed endpoints carrying three different ROS IDL types:
//   * publish   sensor_msgs/msg/Imu   on /robot/imu              (nested msgs + fixed arrays)
//   * publish   geometry_msgs/msg/Twist on /robot/odom           (nested msgs)
//   * subscribe geometry_msgs/msg/Twist on /robot/cmd_vel        (nested msgs, inbound)
//   * subscribe sensor_msgs/msg/JointState on /robot/joint_state_cmd
//                                                  (string sequence + numeric sequences)
//
// The types come from tests/idl_multi_type_demo/tier1/config/idl_types.json, which
// was produced from the pico-ROS examples/example_types.h list. Swapping that JSON
// for another selection regenerates the codecs with no change here beyond the
// Include and the endpoint types.
//
// Before the network loop each codec is round-tripped locally (write() then
// read() into a stack buffer) so a serialization regression fails fast and loud.

#include <stdint.h>
#include <stdio.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>

#include "zenbedded_idl/idl_types.hpp"
#include "zenbedded_rcl/node.hpp"

using zenbedded::idl::ImuCodec;
using IdlJointStateCodec = zenbedded::idl::JointStateCodec;
using zenbedded::idl::TwistCodec;

static volatile uint32_t g_cmd_vel_calls = 0;
static volatile uint32_t g_joint_cmd_calls = 0;

static void on_cmd_vel(const TwistCodec::Value & v, void * user_data)
{
  ARG_UNUSED(user_data);
  g_cmd_vel_calls++;
  printk(
    "[CB] Twist cmd: lin=[%.2f %.2f %.2f] ang=[%.2f %.2f %.2f]\n", v.linear_x, v.linear_y,
    v.linear_z, v.angular_x, v.angular_y, v.angular_z);
}

static void on_joint_cmd(const IdlJointStateCodec::Value & v, void * user_data)
{
  ARG_UNUSED(user_data);
  g_joint_cmd_calls++;
  printk(
    "[CB] JointState cmd: stamp=%d.%09u pos=[%.2f %.2f] vel=[%.2f %.2f]\n", v.header_stamp_sec,
    v.header_stamp_nanosec, v.position != nullptr ? v.position[0] : 0.0,
    v.position != nullptr ? v.position[1] : 0.0, v.velocity != nullptr ? v.velocity[0] : 0.0,
    v.velocity != nullptr ? v.velocity[1] : 0.0);
}

// Serialize `in` and parse it back into `out` through a stack buffer sized from the
// codec's static bound. Exercises exactly the bytes that reach the wire.
template <typename Codec>
static bool codec_roundtrip(
  const typename Codec::Ctx & ctx, const typename Codec::Value & in, typename Codec::Value & out)
{
  uint8_t buffer[Codec::kMaxPayloadSize];
  Codec::write(ctx, in, buffer);
  return Codec::read(ctx, buffer, Codec::payload_size(ctx), out);
}

static bool selftest_imu()
{
  ImuCodec::InitParams params{"imu_link"};
  ImuCodec::Ctx ctx;
  uint8_t scratch[ImuCodec::kMaxPayloadSize];
  ImuCodec::init(ctx, params, scratch);

  ImuCodec::Value in{};
  in.header_stamp_sec = 42;
  in.header_stamp_nanosec = 7;
  in.orientation_w = 1.0;
  in.orientation_covariance[0] = -1.0;
  in.angular_velocity_z = 3.5;
  in.linear_acceleration_y = 9.81;

  ImuCodec::Value out{};
  bool ok = codec_roundtrip<ImuCodec>(ctx, in, out);
  ok = ok && out.header_stamp_sec == 42 && out.header_stamp_nanosec == 7;
  ok = ok && out.orientation_w == 1.0 && out.orientation_covariance[0] == -1.0;
  ok = ok && out.angular_velocity_z == 3.5 && out.linear_acceleration_y == 9.81;
  printk(
    "[SELFTEST] Imu (%u B): %s\n", (unsigned)ImuCodec::payload_size(ctx), ok ? "PASS" : "FAIL");
  return ok;
}

static bool selftest_twist()
{
  TwistCodec::InitParams params{};
  TwistCodec::Ctx ctx;
  uint8_t scratch[TwistCodec::kMaxPayloadSize];
  TwistCodec::init(ctx, params, scratch);

  TwistCodec::Value in{};
  in.linear_x = 1.0;
  in.angular_z = -2.0;

  TwistCodec::Value out{};
  bool ok = codec_roundtrip<TwistCodec>(ctx, in, out);
  ok = ok && out.linear_x == 1.0 && out.angular_z == -2.0 && out.linear_y == 0.0;
  printk(
    "[SELFTEST] Twist (%u B): %s\n", (unsigned)TwistCodec::payload_size(ctx), ok ? "PASS" : "FAIL");
  return ok;
}

static bool selftest_joint_state()
{
  const char * names[] = {"shoulder", "elbow"};
  constexpr uint32_t n = 2;
  IdlJointStateCodec::InitParams params{"base_link", names, n, n, n, n};
  IdlJointStateCodec::Ctx ctx;
  uint8_t scratch[IdlJointStateCodec::kMaxPayloadSize] = {0};
  IdlJointStateCodec::init(ctx, params, scratch);

  const double position[n] = {1.5, -2.5};
  const double velocity[n] = {0.25, 0.75};
  const double effort[n] = {10.0, -20.0};
  IdlJointStateCodec::Value in{};
  in.header_stamp_sec = 3;
  in.position = position;
  in.velocity = velocity;
  in.effort = effort;

  uint8_t gen_buf[IdlJointStateCodec::kMaxPayloadSize] = {0};
  IdlJointStateCodec::write(ctx, in, gen_buf);

  IdlJointStateCodec::Value out{};
  bool ok = IdlJointStateCodec::read(ctx, gen_buf, IdlJointStateCodec::payload_size(ctx), out);
  ok = ok && out.header_stamp_sec == 3 && out.position != nullptr && out.velocity != nullptr;
  ok = ok && out.position[0] == 1.5 && out.position[1] == -2.5;
  ok = ok && out.velocity[0] == 0.25 && out.velocity[1] == 0.75;
  ok = ok && out.effort != nullptr && out.effort[0] == 10.0 && out.effort[1] == -20.0;

  // Byte-parity with the hand-written Tier 1 codec: for the same message the generated
  // codec must emit exactly the same CDR bytes as zenbedded_rcl::JointStateCodec
  // (which wraps zcdr_serialize_joint_state). This ties the generator to the existing
  // on-wire format so a drift in either implementation is caught here.
  JointStateCodec::InitParams legacy_params{"base_link", names, n};
  JointStateCodec::Ctx legacy_ctx;
  uint8_t legacy_buf[JointStateCodec::kMaxPayloadSize] = {0};
  JointStateCodec::init(legacy_ctx, legacy_params, legacy_buf);
  JointStateCodec::Value legacy{};
  legacy.stamp_sec = 3;
  legacy.positions = position;
  legacy.velocities = velocity;
  legacy.efforts = effort;
  JointStateCodec::write(legacy_ctx, legacy, legacy_buf);

  bool parity = legacy_ctx.payload_size == IdlJointStateCodec::payload_size(ctx);
  for (size_t i = 0; parity && i < legacy_ctx.payload_size; i++)
  {
    parity = legacy_buf[i] == gen_buf[i];
  }
  printk(
    "[SELFTEST] JointState (%u B): %s\n", (unsigned)IdlJointStateCodec::payload_size(ctx),
    ok ? "PASS" : "FAIL");
  printk("[SELFTEST] JointState byte-parity vs zcdr: %s\n", parity ? "PASS" : "FAIL");
  return ok && parity;
}

int main()
{
  printk("\n=========================================\n");
  printk("  Zenbedded IDL Multi-Type Demo (Tier 1)  \n");
  printk("=========================================\n");

  bool healthy = selftest_imu() & selftest_twist() & selftest_joint_state();
  printk("[SELFTEST] overall: %s\n", healthy ? "PASS" : "FAIL");

  ZenbeddedNode node("idl_multi_node");
  if (node.init() != 0)
  {
    printk("[FATAL] Failed to initialize ZenbeddedNode\n");
    return -1;
  }
  printk("[SYS] ZenbeddedNode initialized successfully\n");

  ImuCodec::InitParams imu_params{"imu_link"};
  TwistCodec::InitParams twist_params{};
  const char * joint_names[] = {"shoulder", "elbow"};
  IdlJointStateCodec::InitParams joint_params{"base_link", joint_names, 2, 2, 2, 2};

  ZenbeddedPublisher<ImuCodec> imu_pub;
  if (node.create_publisher(imu_pub, "robot/imu", imu_params) != 0)
  {
    printk("[FATAL] Failed to create Imu publisher\n");
    return -1;
  }

  ZenbeddedPublisher<TwistCodec> odom_pub;
  if (node.create_publisher(odom_pub, "robot/odom", twist_params) != 0)
  {
    printk("[FATAL] Failed to create Twist publisher\n");
    return -1;
  }

  ZenbeddedSubscriber<TwistCodec> cmd_vel_sub;
  if (node.create_subscriber(cmd_vel_sub, "robot/cmd_vel", on_cmd_vel) != 0)
  {
    printk("[FATAL] Failed to create Twist subscriber\n");
    return -1;
  }

  ZenbeddedSubscriber<IdlJointStateCodec> joint_cmd_sub;
  if (
    node.create_subscriber(
      joint_cmd_sub, "robot/joint_state_cmd", on_joint_cmd, nullptr, joint_params) != 0)
  {
    printk("[FATAL] Failed to create JointState subscriber\n");
    return -1;
  }
  printk("[SYS] 2 typed publishers + 2 typed subscribers ready\n");

  double t = 0.0;
  uint32_t loop_count = 0;
  printk("\n[SYS] Entering IDL demo loop\n\n");

  while (1)
  {
    ImuCodec::Value imu{};
    imu.header_stamp_sec = static_cast<int32_t>(t);
    imu.orientation_w = 1.0;
    imu.angular_velocity_z = 0.5;
    imu.linear_acceleration_y = 9.81;
    imu.orientation_covariance[0] = -1.0;
    imu_pub.publish(imu);

    TwistCodec::Value odom{};
    odom.linear_x = 1.0 + t;
    odom.angular_z = 0.1 * t;
    odom_pub.publish(odom);

    loop_count++;
    if (loop_count % 20 == 0)
    {
      printk(
        "[PUB] imu t=%d | odom vx=%.2f | cmds: twist=%u joint=%u\n", imu.header_stamp_sec,
        odom.linear_x, g_cmd_vel_calls, g_joint_cmd_calls);
    }

    t += 0.05;
    k_sleep(K_MSEC(50));
  }

  return 0;
}
