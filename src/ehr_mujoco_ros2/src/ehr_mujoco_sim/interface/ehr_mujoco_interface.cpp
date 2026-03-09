#include "ehr_mujoco_interface.h"

#include <algorithm>
#include <chrono>
#include <filesystem>
#include <iostream>
#include <optional>
#include <stdexcept>
#include <system_error>
#include <thread>
#include <utility>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

#ifdef EHR_MJ_DEBUG
    #define MJ_INFO(msg) std::cout << "[MJ_INFO] " << msg << std::endl
    #define MJ_WARN(msg) std::cout << "\033[33m[MJ_WARN] " << msg << "\033[0m" << std::endl
    #define MJ_ERROR(msg) std::cout << "\033[31m[MJ_ERROR] " << msg << "\033[0m" << std::endl
#else
    #define MJ_INFO(msg)
    #define MJ_WARN(msg)
    #define MJ_ERROR(msg) std::cout << "\033[31m[MJ_ERROR] " << msg << "\033[0m" << std::endl
#endif

namespace {
constexpr std::chrono::milliseconds kBridgePollInterval(10);

template <typename Derived>
std::vector<typename Derived::Scalar> ToStdVector(const Eigen::MatrixBase<Derived>& eigen_vector) {
    std::vector<typename Derived::Scalar> result(static_cast<std::size_t>(eigen_vector.size()));
    Eigen::Index idx = 0;
    for (auto& value : result) {
        value = eigen_vector(idx++);
    }
    return result;
}

std::vector<std::string> default_jnt_names = {
    "fl_leg_1", "fl_leg_2", "fl_leg_3",
    "fr_leg_1", "fr_leg_2", "fr_leg_3",
    "hl_leg_1", "hl_leg_2", "hl_leg_3",
    "hr_leg_1", "hr_leg_2", "hr_leg_3"
};

std::vector<std::string> default_hj0_joint_names = {
    "FL_HIP_JOINT", "FL_THIGH_JOINT", "FL_CALF_JOINT",
    "FR_HIP_JOINT", "FR_THIGH_JOINT", "FR_CALF_JOINT",
    "RL_HIP_JOINT", "RL_THIGH_JOINT", "RL_CALF_JOINT",
    "RR_HIP_JOINT", "RR_THIGH_JOINT", "RR_CALF_JOINT"
};

std::vector<std::string> default_hj0_motor_names = {
    "FL_HIP", "FL_THIGH", "FL_CALF",
    "FR_HIP", "FR_THIGH", "FR_CALF",
    "RL_HIP", "RL_THIGH", "RL_CALF",
    "RR_HIP", "RR_THIGH", "RR_CALF"
};

}  // namespace

EHR_Mujoco_Interface::EHR_Mujoco_Interface(const MjInterfaceConfig& config)
    : xml_path_(config.xml_path) {
    joint_names_seq_ = config.joint_names.empty() ? default_hj0_joint_names : config.joint_names;
    motor_names_seq_ = config.motor_names.empty() ? default_hj0_motor_names : config.motor_names;
    MJ_INFO("/*********************************************************************");
    MJ_INFO("/* EHR Mujoco Interface created (standalone, no ROS2)");
    MJ_INFO("/* XML Path: " << xml_path_);
    MJ_INFO("/*********************************************************************");
}

EHR_Mujoco_Interface::EHR_Mujoco_Interface(std::string xml_path)
    : EHR_Mujoco_Interface(MjInterfaceConfig{std::move(xml_path), {}, {}}) {}

EHR_Mujoco_Interface::~EHR_Mujoco_Interface() {
    MJ_INFO("~EHR_Mujoco_Interface called.");
    stop_sim();
    stop_state_monitoring();
}

void EHR_Mujoco_Interface::set_bridge(const std::shared_ptr<MJ_BRIDGE::MJ_Bridge>& bridge) {
    {
        std::lock_guard<std::mutex> lock(bridge_mutex_);
        mj_bridge_ = bridge;
    }

    if (bridge) {
        // PD at sim rate (2000 Hz): callback runs before applyAction each bridgeStep.
        bridge->setPreStepCallback([this]() {
            auto b = get_bridge();
            if (b) ApplyPendingRobotCmd(b);
        });
        ApplyPendingRobotCmd(bridge);
        start_state_monitoring();
    } else {
        stop_state_monitoring();
    }
}

std::shared_ptr<MJ_BRIDGE::MJ_Bridge> EHR_Mujoco_Interface::get_bridge() const {
    std::lock_guard<std::mutex> lock(bridge_mutex_);
    return mj_bridge_;
}

bool EHR_Mujoco_Interface::is_running() const {
    return thread_started_.load();
}

void EHR_Mujoco_Interface::start_sim() {
    std::lock_guard<std::mutex> lifecycle_lock(lifecycle_mutex_);

    if (!validate_paths()) {
        return;
    }

    bool expected = false;
    if (!thread_started_.compare_exchange_strong(expected, true)) {
        MJ_WARN("Mujoco simulation thread already running.");
        return;
    }

    MJ_SIM::mujoco_run_flag = true;

    const std::string xml_path_copy = xml_path_;

    try {
        MJ_INFO("Starting Mujoco simulation thread...");
        mj_thread_ = std::thread([xml_path_copy]() {
            try {
                MJ_SIM::mj_loop(xml_path_copy);
            } catch (const std::exception& e) {
                MJ_ERROR("Exception in MuJoCo loop: " << e.what());
                MJ_SIM::mujoco_run_flag = false;
            } catch (...) {
                MJ_ERROR("Unknown exception in MuJoCo loop.");
                MJ_SIM::mujoco_run_flag = false;
            }
        });
    } catch (const std::system_error& e) {
        thread_started_.store(false);
        MJ_SIM::mujoco_run_flag = false;
        MJ_ERROR("Failed to launch MuJoCo thread: " << e.what());
        return;
    }

    MJ_INFO("Mujoco simulation thread started.");

    std::size_t spin_count = 0;
    while (thread_started_.load() && MJ_SIM::mujoco_run_flag.load() && !MJ_SIM::sim_bridge) {
        std::this_thread::sleep_for(kBridgePollInterval);
        ++spin_count;
        if (spin_count % 100 == 0) {
            MJ_INFO("Waiting for MJ bridge to initialize...");
        }
    }

    if (!thread_started_.load()) {
        return;
    }

    if (!MJ_SIM::sim_bridge) {
        MJ_WARN("MJ bridge was not initialized; stopping simulation.");
        MJ_SIM::mujoco_run_flag = false;
        if (mj_thread_.joinable()) {
            try {
                mj_thread_.join();
            } catch (const std::system_error& e) {
                MJ_ERROR("Failed to join MuJoCo thread after bridge timeout: " << e.what());
            }
        }
        thread_started_.store(false);
        set_bridge(nullptr);
        return;
    }

    set_bridge(MJ_SIM::sim_bridge);

    /* standalone: joint/motor names set in constructor */

    mj_bridge_->setJointOrder(joint_names_seq_);
    mj_bridge_->setMotorOrder(motor_names_seq_);

    MJ_INFO("MJ bridge initialized.");
}

void EHR_Mujoco_Interface::stop_sim() {
    std::thread local_thread;

    {
        std::lock_guard<std::mutex> lifecycle_lock(lifecycle_mutex_);

        if (!thread_started_.load()) {
            return;
        }

        MJ_INFO("Shutting down Mujoco simulation thread...");
        thread_started_.store(false);
        MJ_SIM::mujoco_run_flag = false;
        if (MJ_SIM::sim_ptr) {
          MJ_SIM::sim_ptr->exitrequest.store(1);
          MJ_SIM::sim_ptr->RequestClose();  // glfwSetWindowShouldClose so RenderLoop exits
        }

        local_thread = std::move(mj_thread_);
    }

    if (local_thread.joinable()) {
        std::atomic<bool> join_done{false};
        std::thread watchdog([&join_done]() {
            for (int i = 0; i < 50; ++i) {
                if (join_done.load()) return;
                std::this_thread::sleep_for(std::chrono::milliseconds(100));
            }
            if (!join_done.load()) {
                std::cerr << "[MJ_ERROR] MuJoCo thread did not exit within 5s; forcing exit.\n";
                std::exit(1);
            }
        });
        try {
            local_thread.join();
        } catch (const std::system_error& e) {
            MJ_ERROR("Failed to join MuJoCo thread: " << e.what());
        }
        join_done.store(true);
        if (watchdog.joinable()) watchdog.join();
    }

    set_bridge(nullptr);
    MJ_SIM::sim_bridge.reset();

    MJ_INFO("Mujoco simulation thread shut down.");
}

bool EHR_Mujoco_Interface::file_exists(const std::string& path) {
    if (path.empty()) {
        return false;
    }

    std::error_code ec;
    const bool exists = std::filesystem::exists(path, ec);
    if (ec) {
        MJ_WARN("Failed to access path '" << path << "': " << ec.message());
        return false;
    }

    return exists;
}

bool EHR_Mujoco_Interface::validate_paths() const {
    if (xml_path_.empty()) {
        MJ_ERROR("XML path is empty. Set parameter 'xml_file' before starting the simulation.");
        return false;
    }

    if (!file_exists(xml_path_)) {
        MJ_ERROR("XML file not found or inaccessible: " << xml_path_);
        return false;
    }

    return true;
}

void EHR_Mujoco_Interface::load_parameters_if_available() {
    /* no-op: no ROS2 params in standalone mode */
}

bool EHR_Mujoco_Interface::Init() {
    start_sim();
    return is_running();
}

bool EHR_Mujoco_Interface::setJointSequence(const std::vector<std::string>& joint_names) {
    std::lock_guard<std::mutex> lock(bridge_mutex_);
    joint_names_seq_ = joint_names;
    if (mj_bridge_) {
        bool result = mj_bridge_->setJointOrder(joint_names_seq_);
        return result;
    }
    std::cerr << "[EHR_Mujoco_Interface] MJ Bridge is not initialized; cannot set joint sequence." << std::endl;
    return false;
}

bool EHR_Mujoco_Interface::setMotorSequence(const std::vector<std::string>& motor_names) {
    std::lock_guard<std::mutex> lock(bridge_mutex_);
    motor_names_seq_ = motor_names;
    if (mj_bridge_) {
        bool result = mj_bridge_->setMotorOrder(motor_names_seq_);
        return result;
    }
    std::cerr << "[EHR_Mujoco_Interface] MJ Bridge is not initialized; cannot set motor sequence." << std::endl;
    return false;
}

void EHR_Mujoco_Interface::SubscribeRobotState(std::function<void(const RobotStatePtr)> callback) {
    if (!callback) {
        return;
    }
    std::lock_guard<std::mutex> lock(robot_state_callbacks_mutex_);
    robot_state_callbacks_.push_back(std::move(callback));
}

bool EHR_Mujoco_Interface::PublishRobotCmd(const RobotCmd& cmd) {
    RobotCmd stored_cmd = cmd;
    if (stored_cmd.timestamp <= 0) {
        stored_cmd.timestamp = static_cast<int64_t>(NowNanoseconds());
    }

    {
        std::lock_guard<std::mutex> lock(command_mutex_);
        last_robot_cmd_ = stored_cmd;
    }

    auto bridge = get_bridge();
    if (!bridge) {
        return false;
    }

    ApplyPendingRobotCmd(bridge);
    return true;
}

void EHR_Mujoco_Interface::SubscribeBMSState(std::function<void(const BmsStatePtr)> callback) {
    MJ_WARN("SubscribeBMSState called in simulation; not supported");
    (void)callback;
}

bool EHR_Mujoco_Interface::PublishBMSCmd(const BmsCmd& /*cmd*/) {
    MJ_WARN("PublishBMSCmd called in simulation; ignoring command");
    return false;
}

void EHR_Mujoco_Interface::SubscriberEndEffectorState(std::function<void(const EEStatePtr)> callback) {
    MJ_WARN("SubscriberEndEffectorState called in simulation; not supported");
    (void)callback;
}

bool EHR_Mujoco_Interface::PublishEndEffectorCmd(const EECmd& /*cmd*/) {
    MJ_WARN("PublishEndEffectorCmd called in simulation; ignoring command");
    return false;
}

void EHR_Mujoco_Interface::SubscriberJoystickState(std::function<void(const JoystickStatePtr)> callback) {
    if (!callback) return;
    std::lock_guard<std::mutex> lock(joystick_callbacks_mutex_);
    joystick_callbacks_.push_back(std::move(callback));
}

void EHR_Mujoco_Interface::InjectJoystickState(const JoystickStatePtr& state) {
    if (!state) return;
    std::vector<std::function<void(const JoystickStatePtr)>> callbacks_copy;
    {
        std::lock_guard<std::mutex> lock(joystick_callbacks_mutex_);
        callbacks_copy = joystick_callbacks_;
    }
    for (const auto& cb : callbacks_copy) {
        if (cb) cb(state);
    }
}

void EHR_Mujoco_Interface::SubscriberDiagnosticStatus(std::function<void(const DiagnosticStatusPtr)> callback) {
    MJ_WARN("SubscriberDiagnosticStatus called in simulation; not supported");
    (void)callback;
}

bool EHR_Mujoco_Interface::Estop() {
    auto bridge = get_bridge();
    if (bridge) {
        const Eigen::VectorXd zero = Eigen::VectorXd::Zero(bridge->getJointTorques().size());
        bridge->setJointTorques(zero);
    }

    {
        std::lock_guard<std::mutex> lock(command_mutex_);
        if (last_robot_cmd_) {
            auto& cmds = last_robot_cmd_->motor_cmds.tau;
            std::fill(cmds.begin(), cmds.end(), 0.0);
        }
    }

    stop_sim();
    return true;
}

void EHR_Mujoco_Interface::start_state_monitoring() {
    bool expected = false;
    if (!state_thread_running_.compare_exchange_strong(expected, true)) {
        return;
    }

    state_thread_ = std::thread(&EHR_Mujoco_Interface::state_monitoring_loop, this);
}

void EHR_Mujoco_Interface::stop_state_monitoring() {
    if (!state_thread_running_.exchange(false)) {
        return;
    }

    if (state_thread_.joinable()) {
        try {
            state_thread_.join();
        } catch (const std::system_error& e) {
            MJ_ERROR("Failed to join state monitoring thread: " << e.what());
        }
    }
}

void EHR_Mujoco_Interface::state_monitoring_loop() {
    auto next_wakeup = std::chrono::steady_clock::now();

    while (state_thread_running_.load(std::memory_order_relaxed)) {
        next_wakeup += state_publish_period_;

        auto bridge = get_bridge();
        if (bridge) {
            try {
                const auto robot_state = BuildRobotState(bridge);
                if (robot_state) {
                    RobotStateCallbacks callbacks_copy;
                    {
                        std::lock_guard<std::mutex> lock(robot_state_callbacks_mutex_);
                        callbacks_copy = robot_state_callbacks_;
                    }

                    for (const auto& cb : callbacks_copy)
                        if (cb) cb(robot_state);
                }
            } catch (const std::exception& e) {
                MJ_WARN("Failed to build robot state: " << e.what());
            }
        }

        std::this_thread::sleep_until(next_wakeup);
    }
}


RobotStatePtr EHR_Mujoco_Interface::BuildRobotState(const std::shared_ptr<MJ_BRIDGE::MJ_Bridge>& bridge) const {
    if (!bridge) {
        return nullptr;
    }

    auto robot_state = std::make_shared<RobotState>();
    robot_state->timestamp = static_cast<int64_t>(NowNanoseconds());

    const Eigen::VectorXd joint_positions = bridge->getJointPositions();
    const Eigen::VectorXd joint_velocities = bridge->getJointVelocities();
    const Eigen::VectorXd joint_torques = bridge->getJointTorques();
    const Eigen::Vector4d imu_quaternion = bridge->getIMUQuaternionVec(); // wxyz
    const Eigen::Vector3d imu_gyro = bridge->getIMUGyro();
    const Eigen::Vector3d imu_acc = bridge->getIMUAcc();

    robot_state->motor_states.q = ToStdVector(joint_positions);
    robot_state->motor_states.dq = ToStdVector(joint_velocities);
    robot_state->motor_states.tau = ToStdVector(joint_torques);

    const std::size_t actuator_count = robot_state->motor_states.tau.size();
    robot_state->motor_states.Kp.assign(actuator_count, 0.0);
    robot_state->motor_states.Kd.assign(actuator_count, 0.0);
    robot_state->motor_states.Ki.assign(actuator_count, 0.0);
    robot_state->motor_states.motor_T.assign(actuator_count, 0.0);
    robot_state->motor_states.mos_T.assign(actuator_count, 0.0);
    robot_state->motor_states.current.assign(actuator_count, 0.0);
    robot_state->motor_states.loss_num.assign(actuator_count, 0);
    robot_state->motor_states.status_code.assign(actuator_count, 0);
    robot_state->motor_states.encoder_state.assign(actuator_count, 0);
    robot_state->motor_states.reserve.assign(actuator_count, 0.0);

    robot_state->imu_state.resize(1);
    auto& imu_state = robot_state->imu_state.front();
    for (int i = 0; i < 4; ++i) {
        imu_state.quat[i] = imu_quaternion[i];     // wxyz
        imu_state.quat_est[i] = imu_quaternion[i];
    }

    const Eigen::Quaterniond quat(imu_quaternion[0], imu_quaternion[1], imu_quaternion[2], imu_quaternion[3]);
    const Eigen::Vector3d euler = quat.normalized().toRotationMatrix().eulerAngles(0, 1, 2);

    for (int i = 0; i < 3; ++i) {
        imu_state.euler[i] = euler[i];
        imu_state.acc[i] = imu_acc[i];
        imu_state.acc_est[i] = imu_acc[i];
        imu_state.gyro[i] = imu_gyro[i];
        imu_state.mag[i] = 0.0;
    }

    robot_state->force_states.clear();
    robot_state->torso_states.cfrc.clear();
    robot_state->torso_states.cfrc_state.clear();
    robot_state->reserve.clear();

    return robot_state;
}

void EHR_Mujoco_Interface::ApplyPendingRobotCmd(const std::shared_ptr<MJ_BRIDGE::MJ_Bridge>& bridge) {
    if (!bridge) {
        return;
    }

    std::optional<RobotCmd> cmd_copy;
    {
        std::lock_guard<std::mutex> lock(command_mutex_);
        if (!last_robot_cmd_) {
            return;
        }
        cmd_copy = last_robot_cmd_;
    }
    using vector_t = Eigen::VectorXd;
    // state
    vector_t p = bridge->getJointPositions();  // in jnt names order
    vector_t v = bridge->getJointVelocities();
    // todo: makesure motor_cmds is in the same order.
    Eigen::Map<const vector_t> kp   (cmd_copy->motor_cmds.Kp.data(),  cmd_copy->motor_cmds.Kp.size());
    Eigen::Map<const vector_t> kd   (cmd_copy->motor_cmds.Kd.data(),  cmd_copy->motor_cmds.Kd.size());
    Eigen::Map<const vector_t> p_des(cmd_copy->motor_cmds.q.data(),   cmd_copy->motor_cmds.q.size());
    Eigen::Map<const vector_t> v_des(cmd_copy->motor_cmds.dq.data(),  cmd_copy->motor_cmds.dq.size());
    Eigen::Map<const vector_t> tau  (cmd_copy->motor_cmds.tau.data(), cmd_copy->motor_cmds.tau.size());

    
    // PD gains and desired state: all must have same size (joint count, exclude floating base)
    if (kp.size() != kd.size() || kp.size() != p_des.size() || kd.size() != v_des.size()) {
        MJ_WARN("Received robot command with inconsistent Kp/Kd and desired position/velocity sizes; ignoring");
        return;
    }
    if(p.size() != p_des.size() || v.size() != v_des.size()) {
        MJ_WARN("Received robot command with desired position/velocity sizes that differ from current state; ignoring");
        return;
    }
    if(tau.size() != p_des.size()) {
        MJ_WARN("Received robot command with torque size that differs from desired position size; ignoring");
        return;
    }

    // PD: tau = Kp*(p_des - p) + Kd*(v_des - v) + tau_ff  [Nm]
    Eigen::VectorXd final_torque =
        kp.cwiseProduct(p_des - p) +
        kd.cwiseProduct(v_des - v) +
        tau;

    bridge->setJointTorques(final_torque);
}

uint64_t EHR_Mujoco_Interface::NowNanoseconds() const {
    auto now = std::chrono::steady_clock::now();
    return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
        now.time_since_epoch()).count());
}


