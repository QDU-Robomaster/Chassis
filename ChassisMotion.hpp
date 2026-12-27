#pragma once

#include <cstdint>

// 本板底盘消息契约，不依赖具体底盘或抬升类 / Local chassis topic payloads.
namespace ChassisMotion
{
inline constexpr char FEEDBACK_TOPIC[] = "chassis_feedback";
inline constexpr char AUTO_CMD_TOPIC[] = "chassis_auto_cmd";
inline constexpr uint64_t TIMEOUT_US = 30000;

struct Feedback
{
  enum Wheel
  {
    FRONT_LEFT,
    REAR_LEFT,
    REAR_RIGHT,
    FRONT_RIGHT
  };
  // 沿车头滚动为正。电机侧 N·m 和 rad/s / Motor shaft, forward positive.
  float wheel_torque[4]{};
  float wheel_omega[4]{};
  float vy = 0;            // 麦轮解算值 m/s / Wheel odometry
  bool available = false;  // 反馈有效且底盘允许自动推进 / Auto drive permitted
};

struct AutoCmd
{
  bool active = false;
  float vy = 0;  // 车体正前方 m/s / Forward speed in body coordinates
};
}  // namespace ChassisMotion
