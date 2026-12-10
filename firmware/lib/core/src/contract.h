// Observation/action interface contract shared with the MuJoCo training code
// (src/standup/config.py + env.py, "owner spec"). Python mirror:
// robot/standup_robot/contract.py. Change all three together and bump
// kContractId; the firmware refuses policies built for another contract.
#pragma once
#include <stdint.h>

namespace sc {

constexpr uint32_t kContractId = 2;
constexpr int kFrame = 8;                 // acc(3) gyro(3) prev_cmd(2)
constexpr int kHist = 3;                  // current + 2 previous frames, newest first
constexpr int kObsDim = kHist * kFrame;   // 24
constexpr int kActDim = 2;
constexpr float kG = 9.81f;               // config.G
constexpr float kAccRange = 4.0f * kG;    // MPU-6050 +-4 g; sim clamps here
constexpr float kGyroRange = 1000.0f * 3.14159265358979f / 180.0f;  // +-1000 deg/s
constexpr float kAccScale = 1.0f / kG;
constexpr float kGyroScale = 1.0f / 8.0f;
constexpr float kCmdLimit = 1.57079632679f;  // 90 deg (ASSUMED servo span in sim)

// Frame layout (chassis frame, after IMU mounting rotation and bias removal):
//  0..2  clamp(specific force, +-4 g) / g            (+1 on z when upright)
//  3..5  clamp(angular velocity, +-1000 deg/s) / 8   (rad/s / 8)
//  6..7  previous joint command / kCmdLimit          (j_lower, j_upper)
enum FrameIndex : int { F_ACC = 0, F_GYR = 3, F_CMD = 6 };

// Action: a in [-1,1]^2 (actor output clamped). Joint position target in rad
// relative to the CAD pose = act_offset + act_scale * a, with act_scale =
// kCmdLimit for the current training setup (carried in the policy file).
enum ActIndex : int { ACT_LOWER = 0, ACT_UPPER = 1 };

// Plausibility limits on raw sensor values (beyond these the sample is invalid).
constexpr float kMaxAccMps2 = 16.0f * kG;
constexpr float kMaxGyroRadS = 34.9f;     // 2000 deg/s

// Legacy alias used by mock IMU / gravity math.
constexpr float kGravity = kG;

}  // namespace sc
