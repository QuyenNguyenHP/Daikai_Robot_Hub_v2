// Keep the R1 head centred while a policy without neck joints is running.
//
// The 24-joint policies never write the neck motors, so after a 26-joint policy
// the neck would stay frozen at its last command. step() is called every FSM tick
// and moves the command of every neck motor that the policy does not drive to its
// rest angle at a limited speed. Configured by "Neck" in config/config.yaml; no
// such section -> does nothing.
#pragma once

#include <algorithm>
#include <vector>
#include "FSM/FSMState.h"

namespace neck_hold
{
struct Cfg
{
    std::vector<int> ids;
    std::vector<float> kp, kd, q;
    float max_speed = 0.5f;  // rad/s
};

inline const Cfg & cfg()
{
    static const Cfg c = []{
        Cfg c;
        auto n = param::config["Neck"];
        if (!n) return c;
        c.ids = n["motor_ids"].as<std::vector<int>>();
        c.kp = n["kp"].as<std::vector<float>>();
        c.kd = n["kd"].as<std::vector<float>>();
        c.q = n["q"].as<std::vector<float>>();
        if (n["max_speed"]) c.max_speed = n["max_speed"].as<float>();
        if (c.kp.size() != c.ids.size() || c.kd.size() != c.ids.size() || c.q.size() != c.ids.size())
            throw std::runtime_error("config.yaml: Neck lists must have the same length");
        return c;
    }();
    return c;
}

// driven: motor slots the running policy writes itself. Called at 1 kHz.
template <typename T>
inline void step(LowCmd_t & lowcmd, const std::vector<T> & driven)
{
    const auto & c = cfg();
    const float dq = c.max_speed * 0.001f;
    for (size_t i = 0; i < c.ids.size(); ++i)
    {
        if (std::any_of(driven.begin(), driven.end(),
                        [&](T d){ return static_cast<int>(d) == c.ids[i]; })) continue;
        auto & m = lowcmd.msg_.motor_cmd()[c.ids[i]];
        m.kp() = c.kp[i];
        m.kd() = c.kd[i];
        m.dq() = 0;
        m.tau() = 0;
        m.q() = m.q() + std::clamp(c.q[i] - m.q(), -dq, dq);
    }
}
}
