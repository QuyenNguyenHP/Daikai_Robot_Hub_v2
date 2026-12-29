// Copyright (c) 2025, Unitree Robotics Co., Ltd.
// All rights reserved.

#pragma once

#include "FSMState.h"
#include "isaaclab/envs/mdp/actions/joint_actions.h"
#include "isaaclab/envs/mdp/terminations.h"

class State_RLBase : public FSMState
{
public:
    State_RLBase(int state_mode, std::string state_string);
    
    void enter()
    {
        // set gain
        for (int i = 0; i < env->robot->data.joint_stiffness.size(); ++i)
        {
            const int motor_id = env->robot->data.joint_ids_map[i];
            lowcmd->msg_.motor_cmd()[motor_id].kp() = env->robot->data.joint_stiffness[i];
            lowcmd->msg_.motor_cmd()[motor_id].kd() = env->robot->data.joint_damping[i];
            lowcmd->msg_.motor_cmd()[motor_id].dq() = 0;
            lowcmd->msg_.motor_cmd()[motor_id].tau() = 0;
        }

        blend_ticks_ = 0;
        blend_from_.clear();
        for (int id : blend_ids_) blend_from_.push_back(lowcmd->msg_.motor_cmd()[id].q());

        env->robot->update();
        // Start policy thread
        policy_thread_running = true;
        policy_thread = std::thread([this]{
            using clock = std::chrono::high_resolution_clock;
            const std::chrono::duration<double> desiredDuration(env->step_dt);
            const auto dt = std::chrono::duration_cast<clock::duration>(desiredDuration);

            // Initialize timing
            auto sleepTill = clock::now() + dt;
            env->reset();

            while (policy_thread_running)
            {
                env->step();

                // Sleep
                std::this_thread::sleep_until(sleepTill);
                sleepTill += dt;
            }
        });
    }

    void run();
    
    void exit()
    {
        policy_thread_running = false;
        if (policy_thread.joinable()) {
            policy_thread.join();
        }
    }

private:
    std::unique_ptr<isaaclab::ManagerBasedRLEnv> env;

    std::thread policy_thread;
    bool policy_thread_running = false;

    // Optional "arm_blend" in config.yaml: these motors fade from their previous
    // command to the policy, so that a motion does not end with a jerk of the arms.
    std::vector<int> blend_ids_;
    std::vector<float> blend_from_;  // commands at enter()
    float blend_s_ = 0.0f;
    long blend_ticks_ = 0;           // FSM ticks (1 ms) since enter()
};

REGISTER_FSM(State_RLBase)
