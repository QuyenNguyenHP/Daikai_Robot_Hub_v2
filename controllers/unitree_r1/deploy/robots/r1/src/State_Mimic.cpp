#include "State_Mimic.h"
#include "unitree_articulation.h"
#include "isaaclab/envs/mdp/observations/observations.h"
#include "isaaclab/envs/mdp/actions/joint_actions.h"
#include "neck_hold.h"

static Eigen::Quaternionf init_quat;
std::shared_ptr<State_Mimic::MotionLoader_> State_Mimic::motion = nullptr;


Eigen::Quaternionf robot_quat_w(isaaclab::ManagerBasedRLEnv* env)
{
    // R1 waist: pelvis -> waist_roll (X, motor 12) -> torso via waist_yaw (Z, motor 13).
    // The anchor body used in training is torso_link.
    using R1Type = unitree::BaseArticulation<LowState_t::SharedPtr>;
    R1Type* robot = dynamic_cast<R1Type*>(env->robot.get());

    auto root_quat = env->robot->data.root_quat_w;
    auto & motors = robot->lowstate->msg_.motor_state();

    Eigen::Quaternionf torso_quat = root_quat \
        * Eigen::AngleAxisf(motors[12].q(), Eigen::Vector3f::UnitX()) \
        * Eigen::AngleAxisf(motors[13].q(), Eigen::Vector3f::UnitZ());

    return torso_quat;
}

Eigen::Quaternionf motion_anchor_quat_w(std::shared_ptr<State_Mimic::MotionLoader_> loader)
{
    // Motion joint order follows r1.xml: index 12 = waist_roll, 13 = waist_yaw.
    const auto root_quat = loader->root_quaternion();
    const auto joint_pos = loader->joint_pos();
    Eigen::Quaternionf torso_quat = root_quat \
        * Eigen::AngleAxisf(joint_pos[12], Eigen::Vector3f::UnitX()) \
        * Eigen::AngleAxisf(joint_pos[13], Eigen::Vector3f::UnitZ());

    return torso_quat;
}


namespace isaaclab
{
namespace mdp
{

REGISTER_OBSERVATION(motion_command)
{
    auto loader = State_Mimic::motion;
    std::vector<float> data;

    auto motion_joint_pos = loader->joint_pos();
    auto motion_joint_vel = loader->joint_vel();

    data.insert(data.end(),
                motion_joint_pos.data(),
                motion_joint_pos.data() + motion_joint_pos.size());
    data.insert(data.end(),
                motion_joint_vel.data(),
                motion_joint_vel.data() + motion_joint_vel.size());
    return data;
}

REGISTER_OBSERVATION(motion_anchor_ori_b)
{
    auto loader = State_Mimic::motion;
    std::vector<float> out;

    auto real_quat_w = robot_quat_w(env);
    auto ref_quat_w  = motion_anchor_quat_w(loader);

    // Concrete types: `auto` here kept references to destroyed Eigen temporaries (garbage obs).
    const Eigen::Quaternionf rot_ = (init_quat * ref_quat_w).conjugate() * real_quat_w;
    const Eigen::Matrix3f rot = rot_.toRotationMatrix().transpose();

    Eigen::Matrix<float, 6, 1> data;
    data << rot(0, 0), rot(0, 1), rot(1, 0), rot(1, 1), rot(2, 0), rot(2, 1);
    return std::vector<float>(data.data(), data.data() + data.size());
}

}
}


std::pair<float, float> select_clip(const std::string & motion_file)
{
    constexpr float frame_dt = 1.0f / 50.0f;
    constexpr float tolerance = 0.0126f;  // half the clip spacing = training jitter
    cnpy::npz_t npz = cnpy::npz_load(motion_file);
    if (!npz.count("chair_heights"))
        throw std::runtime_error(motion_file + " has no chair_heights");
    if (!param::config["chair_height"])
        throw std::runtime_error("config.yaml: chair_height (m) is missing");
    const float want = param::config["chair_height"].as<float>();
    const auto & heights = npz["chair_heights"];
    const float * h = heights.data<float>();
    size_t best = 0;
    for (size_t i = 1; i < heights.shape[0]; ++i)
        if (std::fabs(h[i] - want) < std::fabs(h[best] - want)) best = i;
    if (std::fabs(h[best] - want) > tolerance)
    {
        spdlog::critical("chair_height {:.3f} m is outside the trained range (nearest clip {:.3f} m)", want, h[best]);
        std::exit(1);
    }
    const auto start = npz["clip_starts"].data<int64_t>()[best];
    const auto length = npz["clip_lengths"].data<int64_t>()[best];
    spdlog::info("Chair {:.3f} m -> clip {} ({:.3f} m), frames {}..{}", want, best, h[best], start, start + length - 1);
    return {start * frame_dt, (start + length) * frame_dt};
}


State_Mimic::State_Mimic(int state_mode, std::string state_string)
: FSMState(state_mode, state_string) 
{
    auto cfg = param::config["FSM"][state_string];
    auto policy_dir = param::parser_policy_dir(cfg["policy_dir"].as<std::string>());

    auto articulation = std::make_shared<unitree::BaseArticulation<LowState_t::SharedPtr>>(FSMState::lowstate);

    std::filesystem::path motion_file = cfg["motion_file"].as<std::string>();
    if(!motion_file.is_absolute()) {
        motion_file = param::proj_dir / motion_file;
    }

    // Motion
    motion_ = std::make_shared<MotionLoader_>(motion_file.string());
    spdlog::info("Loaded motion file '{}' with duration {:.2f}s", motion_file.stem().string(), motion_->duration);
    motion = motion_;
    if(cfg["time_start"]) {
        float time_start = cfg["time_start"].as<float>();
        time_range_[0] = std::clamp(time_start, 0.0f, motion_->duration);
    } else {
        time_range_[0] = 0.0f;
    }
    if(cfg["time_end"]) {
        float time_end = cfg["time_end"].as<float>();
        time_range_[1] = std::clamp(time_end, 0.0f, motion_->duration);
    } else {
        time_range_[1] = motion_->duration;
    }
    if(cfg["use_chair_clip"] && cfg["use_chair_clip"].as<bool>()) {
        auto window = select_clip(motion_file.string());
        time_range_ = {window.first, window.second};
    }
    init_last_action_ = cfg["init_last_action"] && cfg["init_last_action"].as<bool>();
    if (cfg["blend_s"]) blend_s_ = cfg["blend_s"].as<float>();
    std::string end_state = "Velocity";
    if (cfg["end_state"]) {
        end_state = cfg["end_state"].as<std::string>();
    }

    env = std::make_unique<isaaclab::ManagerBasedRLEnv>(
        YAML::LoadFile(policy_dir / "params" / "deploy.yaml"),
        articulation
    );
    env->alg = std::make_unique<isaaclab::OrtRunner>(policy_dir / "exported" / "policy.onnx");

    const auto & joy = FSMState::lowstate->joystick;
    this->registered_checks.emplace_back(
        std::make_pair(
            [&]()->bool{ return (env->episode_length * env->step_dt) > time_range_[1] - time_range_[0]; }, // time out
            FSMStringMap.right.at(end_state)
        )
    );
    this->registered_checks.emplace_back(
        std::make_pair(
            [&]()->bool{ return isaaclab::mdp::bad_orientation(env.get(), 1.0); }, // bad orientation
            FSMStringMap.right.at("Passive")
        )
    );
    // isaaclab::mdp::bad_orientation() above always returns false (upstream), so
    // motions that must stay upright set their own limit: max_tilt (rad).
    if (cfg["max_tilt"])
    {
        const float min_cos = std::cos(cfg["max_tilt"].as<float>());
        this->registered_checks.emplace_back(
            [min_cos]()->bool{ return upright_cos() < min_cos; },
            FSMStringMap.right.at("Passive"));
    }
}

void State_Mimic::enter()
{
    // set gain
    // R1: policy joint i drives motor joint_ids_map[i] (24 joints on 29 motor slots).
    for (int i = 0; i < env->robot->data.joint_stiffness.size(); i++)
    {
        int motor_id = env->robot->data.joint_ids_map[i];
        lowcmd->msg_.motor_cmd()[motor_id].kp() = env->robot->data.joint_stiffness[i];
        lowcmd->msg_.motor_cmd()[motor_id].kd() = env->robot->data.joint_damping[i];
        lowcmd->msg_.motor_cmd()[motor_id].dq() = 0;
        lowcmd->msg_.motor_cmd()[motor_id].tau() = 0;
    }

    motion = motion_; // set for specific motion
    env->reset(); // also reads current IMU/joints, needed to align the motion yaw
    motion->reset(env->robot->data, time_range_[0]);
    // Turn about vertical that brings the motion's torso closest to the robot's torso.
    // Not a difference of two yaw angles: yaw is undefined at 90 deg pitch, i.e. when
    // the robot lies on its back (it was ~70 deg off there and lie-to-stand failed).
    const Eigen::Matrix3f rel = robot_quat_w(env.get()).toRotationMatrix()
        * motion_anchor_quat_w(motion).toRotationMatrix().transpose();
    init_quat = Eigen::AngleAxisf(std::atan2(rel(1, 0) - rel(0, 1), rel(0, 0) + rel(1, 1)),
                                  Eigen::Vector3f::UnitZ()).toRotationMatrix();

    // Actions before the first inference. Zero = default standing pose; without this
    // run() would send stale targets (or 0 rad) until the first step is done.
    // init_last_action: start from the action that holds the first motion frame, as in
    // training (multi_clip.py _init_action_history). Needed when starting seated.
    std::vector<float> action(env->action_manager->total_action_dim(), 0.0f);
    if (init_last_action_)
    {
        const auto act = env->cfg["actions"]["JointPositionAction"];
        const auto scale = act["scale"].as<std::vector<float>>();
        const auto offset = act["offset"].as<std::vector<float>>();
        const auto q_ref = motion->joint_pos();
        // scale 0 = joint fixed at its offset whatever the action is: keep 0, do not divide.
        for (size_t i = 0; i < action.size(); ++i)
            action[i] = scale[i] != 0.0f ? (q_ref[i] - offset[i]) / scale[i] : 0.0f;
    }
    env->action_manager->process_action(action);

    ticks_ = 0;
    q_enter_.clear();
    for (auto id : env->robot->data.joint_ids_map) q_enter_.push_back(lowcmd->msg_.motor_cmd()[id].q());

    // Start policy thread
    policy_thread_running = true;
    policy_thread = std::thread([this]{
        using clock = std::chrono::high_resolution_clock;
        const std::chrono::duration<double> desiredDuration(env->step_dt);
        const auto dt = std::chrono::duration_cast<clock::duration>(desiredDuration);

        // Initialize timing
        const auto start = clock::now();
        auto sleepTill = start + dt;

        while (policy_thread_running)
        {
            env->robot->update();
            // Stay on the last frame of this clip: the next frame is another chair height.
            motion->update(std::min(env->episode_length * env->step_dt + time_range_[0],
                                    time_range_[1] - motion->dt));
            env->step();

            // Sleep
            std::this_thread::sleep_until(sleepTill);
            sleepTill += dt;
        }
    });
}


void State_Mimic::run()
{
    auto action = env->action_manager->processed_actions();
    const float a = blend_s_ > 0.0f ? std::min(1.0f, ++ticks_ * 0.001f / blend_s_) : 1.0f;
    for(int i(0); i < env->robot->data.joint_ids_map.size(); i++) {
        lowcmd->msg_.motor_cmd()[env->robot->data.joint_ids_map[i]].q() = q_enter_[i] + a * (action[i] - q_enter_[i]);
    }
    neck_hold::step(*lowcmd, env->robot->data.joint_ids_map);
}
