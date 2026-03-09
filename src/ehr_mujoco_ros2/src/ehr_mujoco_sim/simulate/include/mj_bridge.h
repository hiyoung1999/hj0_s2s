
#ifndef MJ_BRIDGE_H_
#define MJ_BRIDGE_H_

#include <atomic>
#include <functional>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <mujoco/mujoco.h>

#define MJ_BRIDGE_DEBUG

#define FREE_JOINT_NUM 1  // floating base joint (hj0: 1 free + 12 leg joints)
// #define FREE_JOINT_NUM 4 // xyz slide + ball (for models with 4 base joints)

namespace MJ_BRIDGE {

using scalar_t = double;
using vector_t = Eigen::VectorXd;
using vector3_t = Eigen::Vector3d;
using vector4_t = Eigen::Vector4d;
using quaternion_t = Eigen::Quaterniond;

class MJ_Bridge {
public:
    MJ_Bridge(mjModel* model, mjData* data);
    ~MJ_Bridge();

    void setup(mjModel* model, mjData* data);  // 重置model_和data_指针。
    void Print_Model_Info();

    bool setJointOrder(const std::vector<std::string>& joint_names);  // 设置 机器人控制器 顺序的关节 name 列表。
    bool setMotorOrder(const std::vector<std::string>& motor_names);  // 设置

    void findQuatSensor(const std::string& sensor_name);
    void findGyroSensor(const std::string& sensor_name);
    void findAccSensor(const std::string& sensor_name);
    void findVelSensor(const std::string& sensor_name);

    vector_t getJointPositions() const;  // 按 机器人控制器 顺序返回关节位置向量。
    vector_t getJointVelocities() const;  // 按 机器人控制器 顺序返回关节速度向量。
    vector_t getJointTorques() const;  // 按 机器人控制器 顺序返回关节力向量。

    quaternion_t getIMUQuaternion() const;  // 返回 IMU 四元数。
    vector4_t getIMUQuaternionVec() const;  // 返回 IMU 四元数向量。
    vector3_t getIMUGyro() const;  // 返回 IMU 角速度。
    vector3_t getIMUAcc() const;   // 返回 IMU 线加速度。

    void setJointTorques(const vector_t& joint_torques);  // 按 机器人控制器 顺序设置关节力向量。

    void setPreStepCallback(std::function<void()> cb);  // Called before applyAction each bridgeStep (PD at sim rate).

    void reset();
    void bridgeStep();  // 单次仿真推进：写入控制量、调用 mj_step 并更新状态与指标。

private:
    void setupJointIndexMaps();
    void setSimState(const vector_t& pos, const vector_t& vel);
    void updateState();
    void applyAction();

    vector_t joint_pos_vec_;   // user order joint pos vector.
    vector_t joint_vel_vec_;   // user order joint vel vector.
    vector_t joint_torque_vec_;  // user order joint torque vector.
    quaternion_t imu_quat_;    // IMU 四元数。
    vector4_t imu_quat_vec_;   // IMU 四元数。
    vector3_t imu_gyro_vec_;   // IMU 角速度。
    vector3_t imu_acc_vec_;    // IMU 线加速度。

    vector_t robot_cmd_;  // user joint torque commands.

    std::function<void()> pre_step_callback_;  // PD at sim rate (e.g. 2000 Hz).

    // 按 MuJoCo 模型顺序
    std::unordered_map<std::string, size_t> MJ_Joint_Id_Map;   // 关节 name 对应的 mujoco joint 索引。
    std::unordered_map<std::string, size_t> MJ_Motor_Id_Map;   // 电机 name 对应的 mujoco actuator 索引。

    std::vector<std::string> User_Joint_Names;  // 机器人关节 name 列表，按 机器人控制器 顺序排列。
    std::vector<std::string> User_Motor_Names;  // 机器人电机 name 列表，按 机器人控制器 顺序排列。

    std::unordered_map<size_t, size_t> Jnt_to_P_Sensor_map;  // 关节 id 到 位置传感器ID的映射。
    std::unordered_map<size_t, size_t> Jnt_to_V_Sensor_map;  // 关节 id 到 速度传感器ID的映射。
    std::unordered_map<size_t, size_t> Jnt_to_F_Sensor_map;  // 关节 id 到 力传感器ID的映射。

    size_t nJoints_ = 0;
    size_t nActuators_ = 0;

    int IMU_Quat_SensorID_ = -1;
    int IMU_Gyro_SensorID_ = -1;
    int IMU_Acc_SensorID_ = -1;
    int IMU_Vel_SensorID_ = -1;

    mjModel* model_ = nullptr;
    mjData* data_ = nullptr;

    mutable std::mutex data_mutex_;
    mutable std::mutex command_mutex_;
};  // class MJ_Bridge

}  // namespace MJ_BRIDGE

#endif  // MJ_BRIDGE_H_
