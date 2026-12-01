// Velocity command with heading hold for R1.
//
// Training used heading_command=True: the yaw-rate command was recomputed every
// step from the heading error, so small drift was corrected automatically.
// On the robot the right stick gives yaw rate directly, so with the stick
// released the policy only tries "do not turn" and small errors add up.
//
// This term mirrors the training behaviour:
//   - right stick used      -> pass it through, remember the new heading
//   - standing (no linear)  -> no correction, remember the heading
//   - walking, stick idle   -> wz = k * (target_yaw - yaw), clamped to range
//
// Same 3 outputs as velocity_commands, so the ONNX policy is unchanged.
#pragma once

#include <cmath>
#include "isaaclab/envs/mdp/observations/observations.h"

namespace isaaclab
{
namespace mdp
{

inline float heading_hold_wrap(float a)
{
    while (a > M_PI) a -= 2.0f * M_PI;
    while (a < -M_PI) a += 2.0f * M_PI;
    return a;
}

REGISTER_OBSERVATION(velocity_commands_heading_hold)
{
    static float target_yaw = 0.0f;
    static float err_integral = 0.0f;  // rad*s, removes steady turning bias

    auto obs = velocity_commands(env, params);  // joystick command, clamped

    // Stick -> forward speed. The default mapping uses the stick value as m/s
    // and clips to the training range [-0.3, 1.0], so full stick forward is
    // 1.0 m/s but backward saturates at 0.3 m/s. Scale each side so a full
    // push gives max_forward / max_backward.
    {
        const float ly = env->robot->data.joystick->ly();
        const float max_fwd = params["max_forward"] ? params["max_forward"].as<float>() : 1.0f;
        const float max_back = params["max_backward"] ? params["max_backward"].as<float>() : 0.3f;
        const auto rx = env->cfg["commands"]["base_velocity"]["ranges"]["lin_vel_x"];
        obs[0] = std::clamp(ly >= 0.0f ? ly * max_fwd : ly * max_back,
                            rx[0].as<float>(), rx[1].as<float>());
    }
    const auto & q = env->robot->data.root_quat_w;
    const float yaw = std::atan2(2.0f * (q.w() * q.z() + q.x() * q.y()),
                                 1.0f - 2.0f * (q.y() * q.y() + q.z() * q.z()));

    const float k = params["heading_stiffness"] ? params["heading_stiffness"].as<float>() : 0.5f;
    const float ki = params["heading_ki"] ? params["heading_ki"].as<float>() : 0.0f;
    const float max_bias = params["heading_max_bias"] ? params["heading_max_bias"].as<float>() : 0.3f;  // rad/s
    const float stick_deadband = params["stick_deadband"] ? params["stick_deadband"].as<float>() : 0.05f;
    const float walk_threshold = params["walk_threshold"] ? params["walk_threshold"].as<float>() : 0.05f;
    const auto range = env->cfg["commands"]["base_velocity"]["ranges"]["ang_vel_z"];

    const bool reset = env->episode_length == 0;
    const bool steering = std::fabs(obs[2]) > stick_deadband;
    const bool standing = std::hypot(obs[0], obs[1]) < walk_threshold;

    if (reset || steering || standing || k <= 0.0f) {
        target_yaw = yaw;
        if (reset) err_integral = 0.0f;  // keep learned bias between walks
        return obs;
    }

    // PI control: the P part alone leaves a fixed heading error when the
    // policy has a constant turning bias; the I part learns that bias.
    const float err = heading_hold_wrap(target_yaw - yaw);
    if (ki > 0.0f) {
        err_integral += err * env->step_dt;
        const float lim = max_bias / ki;  // anti-windup
        err_integral = std::clamp(err_integral, -lim, lim);
    }
    obs[2] = std::clamp(k * err + ki * err_integral,
                        range[0].as<float>(), range[1].as<float>());
    return obs;
}

}
}
