#ifndef EHR_MUJOCO_INTERFACE_H_
#define EHR_MUJOCO_INTERFACE_H_

#include <atomic>
#include <chrono>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "mj_loop.h"
#include "DataTypes.h"

#define EHR_MJ_DEBUG

struct MjInterfaceConfig {
    std::string xml_path;
    std::vector<std::string> joint_names;  // empty = use hj0 defaults
    std::vector<std::string> motor_names;  // empty = use hj0 defaults
};

class EHR_Mujoco_Interface {
public:
    explicit EHR_Mujoco_Interface(const MjInterfaceConfig& config);
    explicit EHR_Mujoco_Interface(std::string xml_path);

    ~EHR_Mujoco_Interface();

    bool Init();

    void SubscribeRobotState(std::function<void(const RobotStatePtr)> callback);
    bool PublishRobotCmd(const RobotCmd& cmd);

    void SubscribeBMSState(std::function<void(const BmsStatePtr)> callback);
    bool PublishBMSCmd(const BmsCmd& cmd);
    void SubscriberEndEffectorState(std::function<void(const EEStatePtr)> callback);
    bool PublishEndEffectorCmd(const EECmd& cmd);

    void SubscriberJoystickState(std::function<void(const JoystickStatePtr)> callback);
    void SubscriberDiagnosticStatus(std::function<void(const DiagnosticStatusPtr)> callback);

    /** Inject joystick state (for standalone mode when data comes from JoyReader) */
    void InjectJoystickState(const JoystickStatePtr& state);

    bool Estop();

    void start_sim();
    void stop_sim();

    void set_bridge(const std::shared_ptr<MJ_BRIDGE::MJ_Bridge>& bridge);
    std::shared_ptr<MJ_BRIDGE::MJ_Bridge> get_bridge() const;

    bool setJointSequence(const std::vector<std::string>& joint_names);
    bool setMotorSequence(const std::vector<std::string>& motor_names);

    bool is_running() const;

    const std::string& xml_path() const { return xml_path_; }

    static bool file_exists(const std::string& path);

private:
    using RobotStateCallbacks = std::vector<std::function<void(const RobotStatePtr)>>;
    using BmsStateCallbacks = std::vector<std::function<void(const BmsStatePtr)>>;
    using EEStateCallbacks = std::vector<std::function<void(const EEStatePtr)>>;
    using JoystickStateCallbacks = std::vector<std::function<void(const JoystickStatePtr)>>;
    using DiagnosticCallbacks = std::vector<std::function<void(const DiagnosticStatusPtr)>>;

    bool validate_paths() const;
    void load_parameters_if_available();
    void start_state_monitoring();
    void stop_state_monitoring();
    void state_monitoring_loop();
    RobotStatePtr BuildRobotState(const std::shared_ptr<MJ_BRIDGE::MJ_Bridge>& bridge) const;
    void ApplyPendingRobotCmd(const std::shared_ptr<MJ_BRIDGE::MJ_Bridge>& bridge);
    uint64_t NowNanoseconds() const;

    std::string xml_path_;

    std::shared_ptr<MJ_BRIDGE::MJ_Bridge> mj_bridge_;

    std::vector<std::string> joint_names_seq_;
    std::vector<std::string> motor_names_seq_;


    mutable std::mutex bridge_mutex_;
    mutable std::mutex lifecycle_mutex_;

    mutable std::mutex robot_state_callbacks_mutex_;
    mutable std::mutex bms_callbacks_mutex_;
    mutable std::mutex ee_callbacks_mutex_;
    mutable std::mutex joystick_callbacks_mutex_;
    mutable std::mutex diagnostic_callbacks_mutex_;
    mutable std::mutex command_mutex_;

    RobotStateCallbacks robot_state_callbacks_;
    BmsStateCallbacks bms_callbacks_;
    EEStateCallbacks ee_callbacks_;
    JoystickStateCallbacks joystick_callbacks_;
    DiagnosticCallbacks diagnostic_callbacks_;

    std::optional<RobotCmd> last_robot_cmd_;

    std::atomic<bool> state_thread_running_{false};
    std::thread state_thread_;

    std::chrono::microseconds state_publish_period_{500};  // 500 µs = 0.5 ms

    std::atomic<bool> thread_started_{false};
    std::thread mj_thread_;
};

#endif  // EHR_MUJOCO_INTERFACE_H_

