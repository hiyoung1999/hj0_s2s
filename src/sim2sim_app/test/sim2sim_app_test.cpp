/**
 * @file sim2sim_app_test.cpp
 * @brief Smoke/integration tests for sim2sim_app (config loading, component wiring).
 */
#include "sim2sim_hj0/quad_rl_config.h"
#include "sim2sim_hj0/sim_state_provider.h"
#include "ehr_mujoco_interface.h"

#include <gtest/gtest.h>
#include <filesystem>

namespace {

TEST(Sim2simAppTest, QuadRLConfigLoadFromYaml) {
  std::string config_path;
  for (const auto& try_path : {"config/rl_controller.yaml", "src/sim2sim_hj0/config/rl_controller.yaml",
                               "../src/sim2sim_hj0/config/rl_controller.yaml",
                               "../../src/sim2sim_hj0/config/rl_controller.yaml"}) {
    if (std::filesystem::exists(try_path)) {
      config_path = try_path;
      break;
    }
  }
  if (config_path.empty()) {
    GTEST_SKIP() << "rl_controller.yaml not found";
  }

  QuadRLConfig config;
  ASSERT_NO_THROW(config = QuadRLConfig::load_from_yaml(config_path));
  EXPECT_EQ(config.action_dim, 12);
}

TEST(Sim2simAppTest, SimStateProviderCreation) {
  auto provider = std::make_shared<SimStateProvider>();
  ASSERT_NE(provider, nullptr);
  auto v = provider->get_v_world();
  EXPECT_EQ(v.size(), 6);
}

TEST(Sim2simAppTest, EhrMujocoInterfaceConstructWithEmptyPath) {
  EHR_Mujoco_Interface interface("");
  EXPECT_FALSE(interface.is_running());
  interface.stop_sim();
}

TEST(Sim2simAppTest, EhrMujocoInterfaceFileExists) {
  EXPECT_FALSE(EHR_Mujoco_Interface::file_exists("/nonexistent/path/model.xml"));
}

}  // namespace

int main(int argc, char** argv) {
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
