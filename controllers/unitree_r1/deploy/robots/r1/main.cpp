#include "FSM/CtrlFSM.h"
#include "FSM/State_Passive.h"
#include "FSM/State_FixStand.h"
#include "FSM/State_RLBase.h"
#include "State_Mimic.h"
#include "State_SeatHold.h"
#include <mutex>

std::unique_ptr<LowCmd_t> FSMState::lowcmd = nullptr;
std::shared_ptr<LowState_t> FSMState::lowstate = nullptr;
std::shared_ptr<Keyboard> FSMState::keyboard = nullptr;

void init_fsm_state()
{
    auto lowcmd_sub = std::make_shared<unitree::robot::g1::subscription::LowCmd>();
    usleep(0.2 * 1e6);
    if(!lowcmd_sub->isTimeout())
    {
        spdlog::critical("The other process is using the lowcmd channel, please close it first.");
        std::exit(EXIT_FAILURE);
    }
    FSMState::lowcmd = std::make_unique<LowCmd_t>();
    FSMState::lowstate = std::make_shared<LowState_t>();
    spdlog::info("Waiting for connection to robot...");
    FSMState::lowstate->wait_for_connection();
    spdlog::info("Connected to robot.");
}

int main(int argc, char** argv)
{
    // Load parameters
    auto vm = param::helper(argc, argv);

    // Used by switch_controller.py: prevent remote transitions while testing
    // ownership handover on a supported robot. Do not load any ONNX policies.
    if (vm.count("passive-only")) {
        YAML::Node enabled(YAML::NodeType::Map);
        enabled["Passive"]["id"] = 1;
        param::config["FSM"]["_"] = enabled;
        param::config["FSM"]["Passive"]["transitions"] = YAML::Node(YAML::NodeType::Map);
    }

    std::cout << " --- Unitree Robotics --- \n";
    std::cout << "     R1 Controller \n";

    // Unitree DDS Config
    unitree::robot::ChannelFactory::Instance()->Init(0, vm["network"].as<std::string>());

    init_fsm_state();

    FSMState::lowcmd->msg_.mode_machine() = 1;
    if(!FSMState::lowcmd->check_mode_machine(FSMState::lowstate)) {
        spdlog::critical("Unmatched robot type.");
        exit(-1);
    }
    
    // Initialize FSM
    auto fsm = std::make_unique<CtrlFSM>(param::config["FSM"]);
    auto protocol_mutex = std::make_shared<std::mutex>();
    if (vm.count("handover-stdin")) {
        fsm->setStateReporter([protocol_mutex](const std::string& name, bool handover) {
            std::lock_guard<std::mutex> lock(*protocol_mutex);
            std::cout << "R1_FSM_STATE:" << name << std::endl;
            if (handover) std::cout << "R1_HANDOVER_PASSIVE_READY" << std::endl;
        });
    }
    fsm->start();

    if (vm.count("handover-stdin")) {
        {
            std::lock_guard<std::mutex> lock(*protocol_mutex);
            std::cout << "R1_CONTROLLER_READY" << std::endl;
        }
        std::string command;
        while (std::getline(std::cin, command)) {
            if (command == "WEB_PASSIVE") fsm->requestWebState(1);
            else if (command == "WEB_CROUCH_WALK") fsm->requestWebState(9);
            else if (command == "WEB_STAND") fsm->requestWebState(2);
            else if (command == "WEB_VELOCITY") fsm->requestWebState(3);
            else if (command == "WEB_ONE_LEG") fsm->requestWebState(5);
            else if (command == "WEB_SIT_DOWN") fsm->requestWebState(8);
            else if (command == "WEB_STAND_UP") fsm->requestWebState(11);
            else if (command == "WEB_EXERCISE") fsm->requestWebState(12);
            else if (command == "HANDOVER_PASSIVE") fsm->requestPassiveForHandover();
        }
        // Loss of the supervisor's pipe: fall back to Passive, not a policy.
        fsm->requestPassiveForHandover();
        while (true) sleep(1);
    }

    if (vm.count("passive-only")) {
        std::cout << "PASSIVE_ONLY_READY" << std::endl;
        std::cout << "Passive only: remote Stand/policy transitions are disabled." << std::endl;
        while (true) sleep(1);
    }

    std::cout << "Press [L2 + Up] to enter FixStand mode.\n";
    std::cout << "And then press [RT + A] to enter Velocity mode.\n";
    std::cout << "And then press [RB + A] to start the one-leg motion (Mimic).\n";
    std::cout << "Standing in Velocity: [RB + Y] to lie down on the back (Mimic_StandToLie, ends in Passive).\n";
    std::cout << "In Velocity: [RB + A] one leg, [LB + A] crouch walk, [LB + X] arm exercise.\n";
    std::cout << "In Velocity: [RB + B] sit down on the chair behind, then [RB + X] to stand up again.\n";

    while (true)
    {
        sleep(1);
    }
    
    return 0;
}

