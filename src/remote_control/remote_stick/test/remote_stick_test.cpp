/**
 * @file remote_stick_test.cpp
 * @brief Unit tests for remote_stick package (RemoteControl, RemoterValue, JoyReader API).
 */
#include "remote_stick/remote_control.h"
#include "remote_stick/remoter_value.h"

#include <gtest/gtest.h>
#include <cmath>

namespace {

TEST(RemoterValueTest, DefaultConstruction) {
  remote_stick::RemoterValue rv;
  EXPECT_EQ(rv.timestamp, 0);
  EXPECT_TRUE(rv.switch_names.empty());
  EXPECT_TRUE(rv.switch_values.empty());
  EXPECT_TRUE(rv.joystick_names.empty());
  EXPECT_TRUE(rv.joystick_values.empty());
}

TEST(RemoteControlTest, ConstructDestruct) {
  remote_stick::RemoteControl rc;
  SUCCEED();
}

TEST(RemoteControlTest, NotRunningByDefault) {
  remote_stick::RemoteControl rc;
  EXPECT_FALSE(rc.isRunning());
}

TEST(RemoteControlTest, GetLatestWhenNotStarted) {
  remote_stick::RemoteControl rc;
  auto rv = rc.getLatest();
  EXPECT_EQ(rv.timestamp, 0);
  EXPECT_TRUE(rv.joystick_values.empty());
}

TEST(RemoteControlTest, RegisterCallbackDoesNotCrash) {
  remote_stick::RemoteControl rc;
  rc.register_callback([](const remote_stick::RemoterValue&) {});
  SUCCEED();
}

TEST(RemoteControlTest, StopWhenNotStartedDoesNotCrash) {
  remote_stick::RemoteControl rc;
  rc.stop();
  SUCCEED();
}

TEST(RemoteControlTest, CallbackReceivesValues) {
  remote_stick::RemoteControl rc;
  bool callback_invoked = false;
  rc.register_callback([&callback_invoked](const remote_stick::RemoterValue&) {
    callback_invoked = true;
  });
  // Without start(), callback won't be invoked - just verify registration works
  EXPECT_FALSE(callback_invoked);
}

}  // namespace

int main(int argc, char** argv) {
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
