/**
 * @file sim2sim_hj0_test.cpp
 * @brief Unit tests for sim2sim_hj0 package (SimStateProvider, QuadRLConfig, LPF).
 */
#include "sim2sim_hj0/sim_state_provider.h"
#include "sim2sim_hj0/quad_rl_config.h"
#include "sim2sim_hj0/lpf.h"

#include "DataTypes.h"

#include <gtest/gtest.h>
#include <cmath>
#include <filesystem>

namespace {

TEST(SimStateProviderTest, DefaultStateWhenNoUpdate) {
  SimStateProvider provider;
  auto v_world = provider.get_v_world();
  EXPECT_EQ(v_world.size(), 6);
  EXPECT_DOUBLE_EQ(v_world(0), 0.0);
  EXPECT_DOUBLE_EQ(v_world(3), 0.0);

  auto q2 = provider.get_q2();
  EXPECT_EQ(q2.size(), 6);

  auto v = provider.get_v();
  EXPECT_EQ(v.size(), 6);

  auto vel_cmd = provider.get_vel_cmd();
  EXPECT_DOUBLE_EQ(vel_cmd.aim_vx, 0.0);
  EXPECT_DOUBLE_EQ(vel_cmd.aim_vy, 0.0);
  EXPECT_DOUBLE_EQ(vel_cmd.aim_wz, 0.0);
}

TEST(SimStateProviderTest, UpdateVelCmd) {
  SimStateProvider provider;
  provider.update_vel_cmd(1.0, -0.5, 0.3);
  auto vel_cmd = provider.get_vel_cmd();
  EXPECT_DOUBLE_EQ(vel_cmd.aim_vx, 1.0);
  EXPECT_DOUBLE_EQ(vel_cmd.aim_vy, -0.5);
  EXPECT_DOUBLE_EQ(vel_cmd.aim_wz, 0.3);
}

TEST(SimStateProviderTest, UpdateStateWithRobotState) {
  SimStateProvider provider;
  auto state = std::make_shared<RobotState>();
  state->timestamp = 12345;
  state->imu_state.resize(1);
  state->imu_state[0].quat[0] = 1.0;
  state->imu_state[0].quat[1] = 0.0;
  state->imu_state[0].quat[2] = 0.0;
  state->imu_state[0].quat[3] = 0.0;
  state->imu_state[0].gyro[0] = 0.1;
  state->imu_state[0].gyro[1] = 0.2;
  state->imu_state[0].gyro[2] = 0.3;
  state->motor_states.q = {0.0, -0.9, 1.4, 0.0, -0.9, 1.4, 0.0, -0.9, 1.4, 0.0, -0.9, 1.4};
  state->motor_states.dq = {0.1, 0.2, 0.3, 0.1, 0.2, 0.3, 0.1, 0.2, 0.3, 0.1, 0.2, 0.3};

  provider.update_state(state);

  auto v_world = provider.get_v_world();
  EXPECT_NEAR(v_world(3), 0.1, 1e-9);
  EXPECT_NEAR(v_world(4), 0.2, 1e-9);
  EXPECT_NEAR(v_world(5), 0.3, 1e-9);

  auto q2 = provider.get_q2();
  EXPECT_EQ(q2.size(), 18);
  EXPECT_NEAR(q2(6), 0.0, 1e-9);
  EXPECT_NEAR(q2(7), -0.9, 1e-9);

  auto v = provider.get_v();
  EXPECT_EQ(v.size(), 18);
  EXPECT_NEAR(v(6), 0.1, 1e-9);
}

TEST(QuadRLConfigTest, LoadFromYaml) {
  std::string config_path;
  for (const auto& try_path : {"config/rl_controller.yaml", "src/sim2sim_hj0/config/rl_controller.yaml",
                               "../src/sim2sim_hj0/config/rl_controller.yaml"}) {
    if (std::filesystem::exists(try_path)) {
      config_path = try_path;
      break;
    }
  }
  if (config_path.empty()) {
    GTEST_SKIP() << "rl_controller.yaml not found (run from build or workspace root)";
  }

  QuadRLConfig config;
  ASSERT_NO_THROW(config = QuadRLConfig::load_from_yaml(config_path));

  EXPECT_EQ(config.obs_dim, 45);
  EXPECT_EQ(config.action_dim, 12);
  EXPECT_EQ(config.obs_his_length, 10);
  EXPECT_EQ(config.action_his_length, 10);
  EXPECT_EQ(config.default_jit_pos.size(), 12u);
  EXPECT_EQ(config.default_jit_kp.size(), 12u);
  EXPECT_EQ(config.default_jit_kd.size(), 12u);
  EXPECT_FALSE(config.obs_terms.empty());
  EXPECT_FALSE(config.action_terms.empty());
}

TEST(QuadRLConfigTest, LoadFromYamlThrowsOnMissingFile) {
  EXPECT_THROW(QuadRLConfig::load_from_yaml("/nonexistent/path/config.yaml"), std::exception);
}

TEST(VecLowPassFilterTest, FirstCallReturnsInput) {
  filter::Vec_LowPassFilter lpf(10.0, 1000.0);
  Eigen::VectorXd x(3);
  x << 1.0, 2.0, 3.0;
  Eigen::VectorXd y = lpf.filter(x);
  EXPECT_EQ(y.size(), 3);
  EXPECT_NEAR(y(0), 1.0, 1e-9);
  EXPECT_NEAR(y(1), 2.0, 1e-9);
  EXPECT_NEAR(y(2), 3.0, 1e-9);
}

TEST(VecLowPassFilterTest, SmoothsInput) {
  filter::Vec_LowPassFilter lpf(1.0, 100.0);
  Eigen::VectorXd x(2);
  x << 0.0, 0.0;
  lpf.filter(x);

  x << 1.0, 1.0;
  Eigen::VectorXd y = lpf.filter(x);
  EXPECT_LT(y(0), 1.0);
  EXPECT_GT(y(0), 0.0);
}

}  // namespace

int main(int argc, char** argv) {
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
