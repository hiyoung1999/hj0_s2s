#include "remote_stick/remote_control.h"

#include <cmath>

namespace remote_stick {

namespace {

constexpr int GAP_CTL = 2000;

RemoterValue joyDataToRemoterValue(const JoyData& data) {
  RemoterValue out;
  out.timestamp = data.timestamp;

  // D-pad
  out.switch_names.push_back("UP");
  out.switch_values.push_back((std::fabs(data.yy) > GAP_CTL && data.yy < 0) ? 1 : 0);
  out.switch_names.push_back("DOWN");
  out.switch_values.push_back((std::fabs(data.yy) > GAP_CTL && data.yy > 0) ? 1 : 0);
  out.switch_names.push_back("LEFT");
  out.switch_values.push_back((std::fabs(data.xx) > GAP_CTL && data.xx < 0) ? 1 : 0);
  out.switch_names.push_back("RIGHT");
  out.switch_values.push_back((std::fabs(data.xx) > GAP_CTL && data.xx > 0) ? 1 : 0);

  // Buttons: A, B, X, Y, LB, RB, LT, RT, BACK, START
  const char* names[] = {"A", "B", "X", "Y", "LB", "RB", "LT", "RT", "BACK", "START"};
  const size_t indices[] = {0, 1, 2, 3, 4, 5, 11, 12, 7, 6};  // a,b,x,y,lb,rb,lt,rt,back,start
  for (size_t i = 0; i < 10; ++i) {
    out.switch_names.push_back(names[i]);
    out.switch_values.push_back(
        static_cast<size_t>(indices[i]) < data.buttons.size() ? data.buttons[indices[i]] : 0);
  }

  // Joysticks
  JoystickValue left, right;
  left.x = data.axes.size() > 0 ? data.axes[0] : 0.f;
  left.y = data.axes.size() > 1 ? data.axes[1] : 0.f;
  right.x = data.axes.size() > 2 ? data.axes[2] : 0.f;
  right.y = data.axes.size() > 3 ? data.axes[3] : 0.f;

  out.joystick_names.push_back("LEFT_STICK");
  out.joystick_values.push_back(left);
  out.joystick_names.push_back("RIGHT_STICK");
  out.joystick_values.push_back(right);

  return out;
}

}  // namespace

RemoteControl::RemoteControl() : reader_(std::make_unique<JoyReader>()) {
  reader_->register_callback([this](std::shared_ptr<JoyData> data) {
    if (data) onJoyData(*data);
  });
}

RemoteControl::~RemoteControl() {
  stop();
}

void RemoteControl::start(const char* dev) {
  if (running_.exchange(true)) return;
  reader_->start(dev);
}

void RemoteControl::stop() {
  if (!running_.exchange(false)) return;
  reader_->stop();
}

void RemoteControl::register_callback(std::function<void(const RemoterValue&)> cb) {
  callback_ = std::move(cb);
}

RemoterValue RemoteControl::getLatest() const {
  std::lock_guard<std::mutex> lock(latest_mutex_);
  return latest_;
}

void RemoteControl::onJoyData(const JoyData& data) {
  RemoterValue rv = joyDataToRemoterValue(data);
  {
    std::lock_guard<std::mutex> lock(latest_mutex_);
    latest_ = rv;
  }
  if (callback_) callback_(rv);
}

}  // namespace remote_stick
