
#include "mj_bridge.h"

#include <algorithm>
#include <iostream>
#include <utility>

#ifdef MJ_BRIDGE_DEBUG
    #define BRIDGE_INFO(msg) std::cout << "[BRIDGE_INFO] " << msg << std::endl
    #define BRIDGE_WARN(msg) std::cout << "\033[33m[BRIDGE_WARN] " << msg << "\033[0m" << std::endl
    #define BRIDGE_ERROR(msg) std::cout << "\033[31m[BRIDGE_ERROR] " << msg << "\033[0m" << std::endl
#else
    #define BRIDGE_INFO(msg)
    #define BRIDGE_WARN(msg)
    #define BRIDGE_ERROR(msg) std::cout << "\033[31m[BRIDGE_ERROR] " << msg << "\033[0m" << std::endl
#endif

namespace MJ_BRIDGE {

namespace {
constexpr int kBaseQposSize = 7;
constexpr int kBaseQvelSize = 6;

bool EndsWith(const std::string& value, const std::string& suffix) {
    return value.size() >= suffix.size() &&
           value.compare(value.size() - suffix.size(), suffix.size(), suffix) == 0;
}
}  // namespace

MJ_Bridge::MJ_Bridge(mjModel* model, mjData* data) {
    setup(model, data);
    BRIDGE_INFO("MJ_Bridge created.");
}

MJ_Bridge::~MJ_Bridge() {
    BRIDGE_INFO("Destroying MJ_Bridge...");
    std::scoped_lock lock(data_mutex_, command_mutex_);
    model_ = nullptr;
    data_ = nullptr;
}

void MJ_Bridge::setup(mjModel* model, mjData* data) {
    bool initialized = false;

    {
        std::scoped_lock lock(data_mutex_, command_mutex_);

        model_ = model;
        data_ = data;

        MJ_Joint_Id_Map.clear();
        MJ_Motor_Id_Map.clear();
        Jnt_to_P_Sensor_map.clear();
        Jnt_to_V_Sensor_map.clear();
        Jnt_to_F_Sensor_map.clear();

        User_Joint_Names.clear();
        User_Motor_Names.clear();

        nJoints_ = 0;
        nActuators_ = 0;

        IMU_Quat_SensorID_ = -1;
        IMU_Gyro_SensorID_ = -1;
        IMU_Acc_SensorID_ = -1;
        IMU_Vel_SensorID_ = -1;

        joint_pos_vec_.resize(0);
        joint_vel_vec_.resize(0);
        joint_torque_vec_.resize(0);
        robot_cmd_.resize(0);

        if (!model_ || !data_) {
            BRIDGE_WARN("MJ_Bridge::setup called with null model or data.");
            return;
        }

        setupJointIndexMaps();

        imu_quat_ = quaternion_t::Identity();
        imu_quat_vec_ = vector4_t(1.0, 0.0, 0.0, 0.0);
        imu_gyro_vec_.setZero();
        imu_acc_vec_.setZero();

        initialized = true;
    }

    if (!initialized) {
        return;
    }

    findQuatSensor("orientation");
    findGyroSensor("angular-velocity");
    findAccSensor("linear-acceleration");
    findVelSensor("linear-velocity");

    Print_Model_Info();
}

void MJ_Bridge::Print_Model_Info() {
    std::lock_guard<std::mutex> lock(data_mutex_);

    if (!model_) {
        BRIDGE_ERROR("Null mjModel pointer in Print_Model_Info().");
        return;
    }

    BRIDGE_WARN("############## Model Info: ##############");
    BRIDGE_INFO("njnt: " << model_->njnt);
    BRIDGE_INFO("nq:   " << model_->nq);
    BRIDGE_INFO("nv:   " << model_->nv);
    BRIDGE_INFO("nu:   " << model_->nu);

    BRIDGE_INFO("[ROOT Joint]:");
    for (int i = 0; i < std::min(model_->njnt, FREE_JOINT_NUM); ++i) {
        const char* name_ptr = mj_id2name(model_, mjOBJ_JOINT, i);
        std::string joint_name = name_ptr ? std::string(name_ptr) : "<unnamed>";
        BRIDGE_INFO("  mj-ID: [" << i << "], name: " << joint_name
                    << ", qposadr: " << model_->jnt_qposadr[i]
                    << ", dofadr: " << model_->jnt_dofadr[i]);
    }

    BRIDGE_INFO("[Joints]:");
    for (int i = FREE_JOINT_NUM; i < model_->njnt; ++i) {
        const char* name_ptr = mj_id2name(model_, mjOBJ_JOINT, i);
        std::string joint_name = name_ptr ? std::string(name_ptr) : "<unnamed>";
        BRIDGE_INFO("  mj-ID: [" << i << "], name: " << joint_name
                    << ", qposadr: " << model_->jnt_qposadr[i]
                    << ", dofadr: " << model_->jnt_dofadr[i]);
    }

    BRIDGE_INFO("[Motors]:");
    for (int i = 0; i < model_->nu; ++i) {
        const char* name_ptr = mj_id2name(model_, mjOBJ_ACTUATOR, i);
        std::string actuator_name = name_ptr ? std::string(name_ptr) : "<unnamed>";
        BRIDGE_INFO("  mj-ID: [" << i << "], name: " << actuator_name);
    }

    scalar_t total_mass = 0.0;
    for (int i = 0; i < model_->nbody; ++i) {
        total_mass += model_->body_mass[i];
    }
    BRIDGE_INFO("Total mass: " << total_mass << " kg");
}

void MJ_Bridge::setupJointIndexMaps() {
    if (!model_) {
        BRIDGE_ERROR("Null mjModel pointer in setupJointIndexMaps().");
        return;
    }

    MJ_Joint_Id_Map.clear();
    MJ_Motor_Id_Map.clear();

    for (int i = 0; i < model_->njnt; ++i) {
        const char* name_ptr = mj_id2name(model_, mjOBJ_JOINT, i);
        std::string joint_name = name_ptr ? std::string(name_ptr) : "";
        if (joint_name.empty()) {
            BRIDGE_WARN("Unnamed joint found in Mujoco model at index " << i << ", skipping...");
            continue;
        }
        MJ_Joint_Id_Map[joint_name] = static_cast<size_t>(i);
        BRIDGE_INFO("Found joint[" << i << "]: " << joint_name);
    }

    for (int i = 0; i < model_->nu; ++i) {
        const char* name_ptr = mj_id2name(model_, mjOBJ_ACTUATOR, i);
        std::string actuator_name = name_ptr ? std::string(name_ptr) : "";
        if (actuator_name.empty()) {
            BRIDGE_WARN("Unnamed actuator found in Mujoco model at index " << i << ", skipping...");
            continue;
        }
        MJ_Motor_Id_Map[actuator_name] = static_cast<size_t>(i);
        BRIDGE_INFO("Found actuator[" << i << "]: " << actuator_name);
    }

    nJoints_ = model_->njnt > FREE_JOINT_NUM ? static_cast<size_t>(model_->njnt - FREE_JOINT_NUM) : 0;
    nActuators_ = static_cast<size_t>(model_->nu);

    const Eigen::Index joint_count = static_cast<Eigen::Index>(nJoints_);
    const Eigen::Index actuator_count = static_cast<Eigen::Index>(nActuators_);

    joint_pos_vec_ = vector_t::Zero(joint_count);
    joint_vel_vec_ = vector_t::Zero(joint_count);
    joint_torque_vec_ = vector_t::Zero(actuator_count);
    robot_cmd_ = vector_t::Zero(actuator_count);

    BRIDGE_INFO("Initialized " << nJoints_ << " joints.");
    BRIDGE_INFO("Initialized " << nActuators_ << " actuators.");

    for (int i = 0; i < model_->nsensor; ++i) {
        const char* name_ptr = mj_id2name(model_, mjOBJ_SENSOR, i);
        std::string sensor_name = name_ptr ? std::string(name_ptr) : ("sensor_" + std::to_string(i));

        if (EndsWith(sensor_name, "_p")) {
            std::string joint_name = sensor_name.substr(0, sensor_name.size() - 2);
            int joint_id = mj_name2id(model_, mjOBJ_JOINT, joint_name.c_str());
            if (joint_id != -1) {
                Jnt_to_P_Sensor_map[static_cast<size_t>(joint_id)] = static_cast<size_t>(i);
                BRIDGE_INFO("Found joint position sensor[" << i << "]: " << sensor_name);
            }
        } else if (EndsWith(sensor_name, "_v")) {
            std::string joint_name = sensor_name.substr(0, sensor_name.size() - 2);
            int joint_id = mj_name2id(model_, mjOBJ_JOINT, joint_name.c_str());
            if (joint_id != -1) {
                Jnt_to_V_Sensor_map[static_cast<size_t>(joint_id)] = static_cast<size_t>(i);
                BRIDGE_INFO("Found joint velocity sensor[" << i << "]: " << sensor_name);
            }
        } else if (EndsWith(sensor_name, "_f")) {
            std::string joint_name = sensor_name.substr(0, sensor_name.size() - 2);
            int joint_id = mj_name2id(model_, mjOBJ_JOINT, joint_name.c_str());
            if (joint_id != -1) {
                Jnt_to_F_Sensor_map[static_cast<size_t>(joint_id)] = static_cast<size_t>(i);
                BRIDGE_INFO("Found joint force sensor[" << i << "]: " << sensor_name);
            }
        }
    }
}

bool MJ_Bridge::setJointOrder(const std::vector<std::string>& joint_names) {
    if (joint_names.size() != nJoints_) {
        BRIDGE_ERROR("User joint names size mismatch while setting joint order.");
        return false;
    }

    std::lock_guard<std::mutex> lock(data_mutex_);

    if (!User_Joint_Names.empty()) {
        BRIDGE_WARN("User joint names already set. Overwriting...");
    }

    User_Joint_Names = joint_names;
    return true;
}

bool MJ_Bridge::setMotorOrder(const std::vector<std::string>& motor_names) {
    if (motor_names.size() != nActuators_) {
        BRIDGE_ERROR("User motor names size mismatch while setting motor order.");
        return false;
    }

    std::lock_guard<std::mutex> lock(command_mutex_);

    if (!User_Motor_Names.empty()) {
        BRIDGE_WARN("User motor names already set. Overwriting...");
    }

    User_Motor_Names = motor_names;
    return true;
}

void MJ_Bridge::findQuatSensor(const std::string& sensor_name) {
    std::lock_guard<std::mutex> lock(data_mutex_);
    if (!model_) {
        return;
    }

    int sensor_id = mj_name2id(model_, mjOBJ_SENSOR, sensor_name.c_str());
    if (sensor_id != -1) {
        IMU_Quat_SensorID_ = sensor_id;
        BRIDGE_INFO("Found IMU quaternion sensor ID: " << IMU_Quat_SensorID_);
    } else {
        BRIDGE_WARN("Quaternion sensor '" << sensor_name << "' not found.");
    }
}

void MJ_Bridge::findGyroSensor(const std::string& sensor_name) {
    std::lock_guard<std::mutex> lock(data_mutex_);
    if (!model_) {
        return;
    }

    int sensor_id = mj_name2id(model_, mjOBJ_SENSOR, sensor_name.c_str());
    if (sensor_id != -1) {
        IMU_Gyro_SensorID_ = sensor_id;
        BRIDGE_INFO("Found IMU gyro sensor ID: " << IMU_Gyro_SensorID_);
    } else {
        BRIDGE_WARN("Gyro sensor '" << sensor_name << "' not found.");
    }
}

void MJ_Bridge::findVelSensor(const std::string& sensor_name) {
    std::lock_guard<std::mutex> lock(data_mutex_);
    if (!model_) {
        return;
    }

    int sensor_id = mj_name2id(model_, mjOBJ_SENSOR, sensor_name.c_str());
    if (sensor_id != -1) {
        IMU_Vel_SensorID_ = sensor_id;
        BRIDGE_INFO("Found IMU velocity sensor ID: " << IMU_Vel_SensorID_);
    } else {
        BRIDGE_WARN("Velocity sensor '" << sensor_name << "' not found.");
    }
}

void MJ_Bridge::findAccSensor(const std::string& sensor_name) {
    std::lock_guard<std::mutex> lock(data_mutex_);
    if (!model_) {
        return;
    }

    int sensor_id = mj_name2id(model_, mjOBJ_SENSOR, sensor_name.c_str());
    if (sensor_id != -1) {
        IMU_Acc_SensorID_ = sensor_id;
        BRIDGE_INFO("Found IMU acceleration sensor ID: " << IMU_Acc_SensorID_);
    } else {
        BRIDGE_WARN("Linear acceleration sensor '" << sensor_name << "' not found.");
    }
}

vector_t MJ_Bridge::getJointPositions() const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    return joint_pos_vec_;
}

vector_t MJ_Bridge::getJointVelocities() const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    return joint_vel_vec_;
}

vector_t MJ_Bridge::getJointTorques() const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    return joint_torque_vec_;
}

quaternion_t MJ_Bridge::getIMUQuaternion() const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    return imu_quat_;
}

vector4_t MJ_Bridge::getIMUQuaternionVec() const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    return imu_quat_vec_;
}

vector3_t MJ_Bridge::getIMUGyro() const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    return imu_gyro_vec_;
}

vector3_t MJ_Bridge::getIMUAcc() const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    return imu_acc_vec_;
}

void MJ_Bridge::setJointTorques(const vector_t& joint_torques) {
    std::lock_guard<std::mutex> lock(command_mutex_);

    if (joint_torques.size() != robot_cmd_.size()) {
        BRIDGE_ERROR("Joint torque vector size mismatch. Expected " << robot_cmd_.size()
                     << ", got " << joint_torques.size() << ".");
        return;
    }

    robot_cmd_ = joint_torques;
}

void MJ_Bridge::reset() {
    std::scoped_lock lock(data_mutex_, command_mutex_);

    joint_pos_vec_.setZero();
    joint_vel_vec_.setZero();
    joint_torque_vec_.setZero();
    robot_cmd_.setZero();

    imu_quat_ = quaternion_t::Identity();
    imu_quat_vec_ = vector4_t(1.0, 0.0, 0.0, 0.0);
    imu_gyro_vec_.setZero();
    imu_acc_vec_.setZero();

    vector_t zero_pos = vector_t::Zero(static_cast<Eigen::Index>(nJoints_) + kBaseQposSize);
    vector_t zero_vel = vector_t::Zero(static_cast<Eigen::Index>(nJoints_) + kBaseQvelSize);
    zero_pos.head<kBaseQposSize>() << 0.0, 0.0, 0.62, 1.0, 0.0, 0.0, 0.0;  // match training init_state.pos z
    setSimState(zero_pos, zero_vel);
}

void MJ_Bridge::setPreStepCallback(std::function<void()> cb) {
    pre_step_callback_ = std::move(cb);
}

void MJ_Bridge::bridgeStep() {
    if (!model_ || !data_) {
        BRIDGE_ERROR("Null mjModel or mjData pointer in bridgeStep().");
        return;
    }

    if (pre_step_callback_) {
        pre_step_callback_();
    }
    applyAction();
    mj_step(model_, data_);
    updateState();
}

void MJ_Bridge::setSimState(const vector_t& pos, const vector_t& vel) {
    std::lock_guard<std::mutex> lock(data_mutex_);

    if (!model_ || !data_) {
        BRIDGE_ERROR("Null mjModel or mjData pointer in setSimState().");
        return;
    }

    const Eigen::Index expected_pos = static_cast<Eigen::Index>(nJoints_) + kBaseQposSize;
    const Eigen::Index expected_vel = static_cast<Eigen::Index>(nJoints_) + kBaseQvelSize;

    if (pos.size() != expected_pos || vel.size() != expected_vel) {
        BRIDGE_ERROR("Position or velocity vector size mismatch in setSimState().");
        return;
    }

    for (int i = 0; i < kBaseQposSize; ++i) {
        data_->qpos[i] = pos[i];
    }

    for (int i = 0; i < kBaseQvelSize; ++i) {
        data_->qvel[i] = vel[i];
    }

    for (size_t i = 0; i < nJoints_; ++i) {
        const Eigen::Index dst_index = static_cast<Eigen::Index>(i + kBaseQposSize);
        const Eigen::Index vel_index = static_cast<Eigen::Index>(i + kBaseQvelSize);

        size_t mj_joint_id = i + FREE_JOINT_NUM;
        if (!User_Joint_Names.empty()) {
            const std::string& joint_name = User_Joint_Names[i];
            auto it = MJ_Joint_Id_Map.find(joint_name);
            if (it == MJ_Joint_Id_Map.end()) {
                BRIDGE_WARN("Joint name '" << joint_name << "' not found while setting state.");
                continue;
            }
            mj_joint_id = it->second;
        }

        const int pos_adr = model_->jnt_qposadr[mj_joint_id];
        const int vel_adr = model_->jnt_dofadr[mj_joint_id];

        data_->qpos[pos_adr] = pos[dst_index];
        data_->qvel[vel_adr] = vel[vel_index];
    }

    mj_forward(model_, data_);
}

void MJ_Bridge::updateState() {
    std::lock_guard<std::mutex> lock(data_mutex_);

    if (!model_ || !data_) {
        BRIDGE_ERROR("Null mjModel or mjData pointer in updateState().");
        return;
    }

    for (size_t i = 0; i < nJoints_; ++i) {
        size_t mj_joint_id = i + FREE_JOINT_NUM;
        if (!User_Joint_Names.empty()) {
            const std::string& joint_name = User_Joint_Names[i];
            auto it = MJ_Joint_Id_Map.find(joint_name);
            if (it == MJ_Joint_Id_Map.end()) {
                BRIDGE_WARN("Joint name '" << joint_name << "' not found while updating state.");
                continue;
            }
            mj_joint_id = it->second;
        }

        double q = 0.0;
        double qdot = 0.0;

        const auto p_it = Jnt_to_P_Sensor_map.find(mj_joint_id);
        const auto v_it = Jnt_to_V_Sensor_map.find(mj_joint_id);

        if (p_it != Jnt_to_P_Sensor_map.end()) {
            const int adr = model_->sensor_adr[p_it->second];
            q = data_->sensordata[adr];
        } else {
            const int adr = model_->jnt_qposadr[mj_joint_id];
            q = data_->qpos[adr];
        }

        if (v_it != Jnt_to_V_Sensor_map.end()) {
            const int adr = model_->sensor_adr[v_it->second];
            qdot = data_->sensordata[adr];
        } else {
            const int adr = model_->jnt_dofadr[mj_joint_id];
            qdot = data_->qvel[adr];
        }

        joint_pos_vec_[static_cast<Eigen::Index>(i)] = q;
        joint_vel_vec_[static_cast<Eigen::Index>(i)] = qdot;
    }

    quaternion_t quat_l_to_w;
    if (IMU_Quat_SensorID_ != -1) {
        const int adr = model_->sensor_adr[IMU_Quat_SensorID_];
        quat_l_to_w = quaternion_t(data_->sensordata[adr],
                                   data_->sensordata[adr + 1],
                                   data_->sensordata[adr + 2],
                                   data_->sensordata[adr + 3]); // w x y z !!!
    } else {
        quat_l_to_w = quaternion_t(data_->qpos[3], data_->qpos[4], data_->qpos[5], data_->qpos[6]); // w x y z !!!
    }

    


    vector3_t base_angular_vel;
    if (IMU_Gyro_SensorID_ != -1) {
        const int adr = model_->sensor_adr[IMU_Gyro_SensorID_];
        base_angular_vel = vector3_t(data_->sensordata[adr],
                                     data_->sensordata[adr + 1],
                                     data_->sensordata[adr + 2]);
    } else {
        base_angular_vel = vector3_t(data_->qvel[3], data_->qvel[4], data_->qvel[5]);
    }

    vector3_t base_linear_vel;
    if (IMU_Vel_SensorID_ != -1) {
        const int adr = model_->sensor_adr[IMU_Vel_SensorID_];
        base_linear_vel = vector3_t(data_->sensordata[adr],
                                    data_->sensordata[adr + 1],
                                    data_->sensordata[adr + 2]);
    } else {
        base_linear_vel = quat_l_to_w.inverse() * vector3_t(data_->qvel[0], data_->qvel[1], data_->qvel[2]);
    }

    vector3_t base_linear_acc;
    if (IMU_Acc_SensorID_ != -1) {
        const int adr = model_->sensor_adr[IMU_Acc_SensorID_];
        base_linear_acc = vector3_t(data_->sensordata[adr],
                                    data_->sensordata[adr + 1],
                                    data_->sensordata[adr + 2]);
    } else {
        base_linear_acc = vector3_t(data_->qacc[0], data_->qacc[1], data_->qacc[2]);
    }

    imu_quat_ = quat_l_to_w.normalized();
    imu_quat_vec_ = vector4_t(imu_quat_.w(), imu_quat_.x(), imu_quat_.y(), imu_quat_.z());
    imu_gyro_vec_ = base_angular_vel;
    imu_acc_vec_ = base_linear_acc;
}

void MJ_Bridge::applyAction() {
    vector_t command;
    {
        std::lock_guard<std::mutex> lock(command_mutex_);
        command = robot_cmd_;
    }

    if (!model_ || !data_) {
        BRIDGE_ERROR("Null mjModel or mjData pointer in applyAction().");
        return;
    }

    if (command.size() != static_cast<Eigen::Index>(nActuators_)) {
        BRIDGE_WARN("Command vector size mismatch. Expected " << nActuators_
                    << ", got " << command.size() << ".");
        return;
    }

    for (size_t i = 0; i < nActuators_; ++i) {
        const Eigen::Index src_index = static_cast<Eigen::Index>(i);
        size_t mj_act_id = i;

        if (!User_Motor_Names.empty()) {
            const std::string& motor_name = User_Motor_Names[i];
            auto it = MJ_Motor_Id_Map.find(motor_name);
            if (it == MJ_Motor_Id_Map.end()) {
                BRIDGE_WARN("Motor name '" << motor_name << "' not found while applying action.");
                continue;
            }
            mj_act_id = it->second;
        }

        // MuJoCo: actuator force = ctrl * gear. We send torque (Nm), force gear=1 so ctrl = torque
        constexpr double kForceGear = 1.0;
        data_->ctrl[mj_act_id] = command[src_index] / kForceGear;
    }

    std::lock_guard<std::mutex> data_lock(data_mutex_);
    joint_torque_vec_ = command;
}

}  // namespace MJ_BRIDGE