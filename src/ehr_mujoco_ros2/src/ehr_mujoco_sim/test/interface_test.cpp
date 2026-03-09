#include "ehr_mujoco_interface.h"

#include <gtest/gtest.h>

#include <atomic>
#include <filesystem>
#include <fstream>

#include "mj_loop.h"

class EhrMujocoInterfaceTest : public ::testing::Test {
protected:
  void SetUp() override {
    MJ_SIM::sim_bridge.reset();
  }

  void TearDown() override {
    MJ_SIM::sim_bridge.reset();
  }
};

TEST_F(EhrMujocoInterfaceTest, ConstructsWithPath) {
  const std::string xml_path = "/tmp/test_model.xml";

  EHR_Mujoco_Interface interface(xml_path);

  EXPECT_EQ(interface.xml_path(), xml_path);
  EXPECT_FALSE(interface.is_running());
  EXPECT_EQ(interface.get_bridge(), nullptr);

  interface.stop_sim();
}

TEST_F(EhrMujocoInterfaceTest, ConstructsWithConfig) {
  MjInterfaceConfig config;
  config.xml_path = "/tmp/config_model.xml";
  config.joint_names = {};
  config.motor_names = {};

  EHR_Mujoco_Interface interface(config);

  EXPECT_EQ(interface.xml_path(), config.xml_path);
  EXPECT_FALSE(interface.is_running());

  interface.stop_sim();
}

TEST_F(EhrMujocoInterfaceTest, SubscribeRobotStateAcceptsCallback) {
  EHR_Mujoco_Interface interface("");
  std::atomic<int> callback_count{0};

  interface.SubscribeRobotState([&](const RobotStatePtr&) {
    ++callback_count;
  });

  EXPECT_EQ(callback_count.load(), 0);

  interface.stop_sim();
}

TEST_F(EhrMujocoInterfaceTest, PublishRobotCmdWithoutBridgeReturnsFalse) {
  EHR_Mujoco_Interface interface("");

  RobotCmd cmd;
  cmd.motor_cmds.tau = {0.1, -0.2, 0.3};

  EXPECT_FALSE(interface.PublishRobotCmd(cmd));

  interface.stop_sim();
}

TEST_F(EhrMujocoInterfaceTest, EstopSucceedsWithoutBridge) {
  EHR_Mujoco_Interface interface("");
  EXPECT_TRUE(interface.Estop());
  interface.stop_sim();
}

TEST_F(EhrMujocoInterfaceTest, HardwareSpecificApisAreNoOpsInSimulation) {
  EHR_Mujoco_Interface interface("");

  std::function<void(const BmsStatePtr)> bms_cb;
  std::function<void(const EEStatePtr)> ee_cb;
  std::function<void(const JoystickStatePtr)> joystick_cb;
  std::function<void(const DiagnosticStatusPtr)> diagnostic_cb;

  EXPECT_NO_THROW(interface.SubscribeBMSState(bms_cb));
  EXPECT_FALSE(interface.PublishBMSCmd(BmsCmd{}));
  EXPECT_NO_THROW(interface.SubscriberEndEffectorState(ee_cb));
  EXPECT_FALSE(interface.PublishEndEffectorCmd(EECmd{}));
  EXPECT_NO_THROW(interface.SubscriberJoystickState(joystick_cb));
  EXPECT_NO_THROW(interface.SubscriberDiagnosticStatus(diagnostic_cb));

  interface.stop_sim();
}

TEST_F(EhrMujocoInterfaceTest, InitFailsWhenXmlMissing) {
  EHR_Mujoco_Interface interface("");
  EXPECT_FALSE(interface.Init());
  interface.stop_sim();
}

TEST_F(EhrMujocoInterfaceTest, StartSimWithEmptyPathsDoesNotLaunchThread) {
  EHR_Mujoco_Interface interface("");

  interface.start_sim();

  EXPECT_FALSE(interface.is_running());
  EXPECT_EQ(interface.get_bridge(), nullptr);

  interface.stop_sim();
}

TEST_F(EhrMujocoInterfaceTest, StopSimIsIdempotent) {
  EHR_Mujoco_Interface interface("");

  interface.stop_sim();
  interface.stop_sim();

  SUCCEED();
}

TEST_F(EhrMujocoInterfaceTest, FileExistsUtilityDetectsMissingAndPresentFiles) {
  const std::string missing_path;
  EXPECT_FALSE(EHR_Mujoco_Interface::file_exists(missing_path));

  const auto temp_dir = std::filesystem::temp_directory_path();
  const auto temp_file = temp_dir / "ehr_mujoco_interface_test_tmp.txt";

  {
    std::ofstream out(temp_file);
    out << "test";
  }

  EXPECT_TRUE(EHR_Mujoco_Interface::file_exists(temp_file.string()));

  std::error_code ec;
  std::filesystem::remove(temp_file, ec);
}

TEST_F(EhrMujocoInterfaceTest, StartSimWithMissingFileDoesNotRun) {
  const std::string bogus_xml = "/tmp/ehr_mujoco_nonexistent.xml";

  EHR_Mujoco_Interface interface(bogus_xml);

  interface.start_sim();

  EXPECT_FALSE(interface.is_running());
  EXPECT_EQ(interface.get_bridge(), nullptr);

  interface.stop_sim();
}
