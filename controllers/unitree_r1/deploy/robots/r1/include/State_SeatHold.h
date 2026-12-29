// Hold the seated pose between the sit-down and the stand-up policy.
//
// No policy: position hold with the gains of the stand-up policy. The targets move
// from the last command to the first frame of the stand-up clip in ramp_s seconds,
// so stand-up starts from exactly the hold it was trained to start from.
#pragma once

#include <cmath>
#include "State_Mimic.h"

class State_SeatHold : public FSMState
{
public:
    State_SeatHold(int state, std::string name) : FSMState(state, name)
    {
        auto cfg = param::config["FSM"][name];
        auto policy_dir = param::parser_policy_dir(cfg["policy_dir"].as<std::string>());
        auto deploy = YAML::LoadFile(policy_dir / "params" / "deploy.yaml");
        ids_ = deploy["joint_ids_map"].as<std::vector<int>>();
        kp_ = deploy["stiffness"].as<std::vector<float>>();
        kd_ = deploy["damping"].as<std::vector<float>>();
        if (cfg["ramp_s"]) ramp_s_ = cfg["ramp_s"].as<float>();

        const auto file = (param::proj_dir / cfg["motion_file"].as<std::string>()).string();
        State_Mimic::MotionLoader_ motion(file);
        motion.update(select_clip(file).first);
        q1_ = motion.joint_pos();
        if (static_cast<size_t>(q1_.size()) != ids_.size())
            throw std::runtime_error("SeatHold: motion and deploy.yaml have different joint counts");

        registered_checks.emplace_back(
            [min_cos = std::cos(cfg["max_tilt"] ? cfg["max_tilt"].as<float>() : 1.0f)]()->bool{
                return upright_cos() < min_cos;
            },
            FSMStringMap.right.at("Passive"));
    }

    void enter() override
    {
        q0_.resize(ids_.size());
        for (size_t i = 0; i < ids_.size(); ++i)
        {
            auto & m = lowcmd->msg_.motor_cmd()[ids_[i]];
            q0_[i] = m.q();
            m.kp() = kp_[i];
            m.kd() = kd_[i];
            m.dq() = 0;
            m.tau() = 0;
        }
        ticks_ = 0;
    }

    void run() override
    {
        const float a = std::min(1.0f, ++ticks_ * 0.001f / ramp_s_);
        for (size_t i = 0; i < ids_.size(); ++i)
            lowcmd->msg_.motor_cmd()[ids_[i]].q() = q0_[i] + a * (q1_[i] - q0_[i]);
    }

private:
    std::vector<int> ids_;
    std::vector<float> kp_, kd_, q0_;
    Eigen::VectorXf q1_;
    float ramp_s_ = 1.0f;
    long ticks_ = 0;
};

REGISTER_FSM(State_SeatHold)
