// Copyright (c) 2025, Unitree Robotics Co., Ltd.
// All rights reserved.

#pragma once

#include <unitree/common/thread/recurrent_thread.hpp>
#include "BaseState.h"
#include <spdlog/spdlog.h>
#include <yaml-cpp/yaml.h>
#include <atomic>

class CtrlFSM
{
public:
    // A latched request: the FSM thread performs the transition, then keeps
    // publishing Passive until the owning supervisor stops this process.
    void requestWebState(int id) { web_state_.store(id); }
    void requestPassiveForHandover() { handover_requests_.fetch_add(1); }
    void setStateReporter(std::function<void(const std::string&, bool)> reporter)
    {
        state_reporter_ = std::move(reporter);
    }
    CtrlFSM(std::shared_ptr<BaseState> initstate)
    {
        // Initialize FSM states
        states.push_back(std::move(initstate));

    }

    CtrlFSM(YAML::Node cfg)
    {
        auto fsms = cfg["_"]; // enabled FSMs

        // register FSM string map; used for state transition
        for (auto it = fsms.begin(); it != fsms.end(); ++it)
        {
            std::string fsm_name = it->first.as<std::string>();
            int id = it->second["id"].as<int>();
            FSMStringMap.insert({id, fsm_name});
        }

        // Initialize FSM states
        for (auto it = fsms.begin(); it != fsms.end(); ++it)
        {
            std::string fsm_name = it->first.as<std::string>();
            int id = it->second["id"].as<int>();
            std::string fsm_type = it->second["type"] ? it->second["type"].as<std::string>() : fsm_name;
            auto fsm_class = getFsmMap().find("State_" + fsm_type);
            if (fsm_class == getFsmMap().end()) {
                throw std::runtime_error("FSM: Unknown FSM type " + fsm_type);
            }
            auto state_instance = fsm_class->second(id, fsm_name);
            add(state_instance);
        }
    }

    void start() 
    {
        // Start From State_Passive
        currentState = states[0];
        currentState->enter();

        fsm_thread_ = std::make_shared<unitree::common::RecurrentThread>(
            "FSM", 0, this->dt * 1e6, &CtrlFSM::run_, this);
        spdlog::info("FSM: Start {}", currentState->getStateString());
    }

    void add(std::shared_ptr<BaseState> state)
    {
        for(auto & s : states)
        {
            if(s->isState(state->getState()))
            {
                spdlog::error("FSM: State_{} already exists", state->getStateString());
                std::exit(0);
            }
        }

        states.push_back(std::move(state));
    }
    
    ~CtrlFSM()
    {
        states.clear();
    }

    std::vector<std::shared_ptr<BaseState>> states;
private:
    std::atomic<int> web_state_{0};
    std::atomic<unsigned> handover_requests_{0};
    std::function<void(const std::string&, bool)> state_reporter_;
    std::string last_reported_state_;
    unsigned reported_handover_request_ = 0;
    const double dt = 0.001;

    void run_()
    {
        const unsigned request = handover_requests_.load();
        const bool handover = request != 0;
        if (handover && currentState->getStateString() != "Passive") {
            for (auto & state : states) {
                if (state->getStateString() == "Passive") {
                    currentState->exit(); // joins a running policy thread
                    currentState = state;
                    currentState->enter();
                    break;
                }
            }
        }
        currentState->pre_run();
        currentState->run();
        currentState->post_run();

        const auto name = currentState->getStateString();
        const bool passive_handover = handover && name == "Passive";
        if (state_reporter_ && (name != last_reported_state_ ||
                               (passive_handover && request != reported_handover_request_))) {
            state_reporter_(name, passive_handover);
            last_reported_state_ = name;
            if (passive_handover) reported_handover_request_ = request;
        }
        if (handover) return; // remote transitions stay locked during handover
        
        // Check if need to change state
        int nextStateMode = 0;
        for(int i(0); i<currentState->registered_checks.size(); i++)
        {
            if(currentState->registered_checks[i].first())
            {
                nextStateMode = currentState->registered_checks[i].second;
                break;
            }
        }

        const int requested = web_state_.exchange(0);
        if (requested != 0 && (requested != 1 || currentState->getStateString() == "FixStand")) {
            // Web commands follow the same configured transition graph as the remote.
            for (const auto & check : currentState->registered_checks) {
                if (check.second == requested) { nextStateMode = requested; break; }
            }
        }
        if(nextStateMode != 0 && !currentState->isState(nextStateMode))
        {
            for(auto & state : states)
            {
                if(state->isState(nextStateMode))
                {
                    spdlog::info("FSM: Change state from {} to {}", currentState->getStateString(), state->getStateString());
                    currentState->exit();
                    currentState = state;
                    currentState->enter();
                    break;
                }
            }
        }
    }

    std::shared_ptr<BaseState> currentState;
    unitree::common::RecurrentThreadPtr fsm_thread_;
};
