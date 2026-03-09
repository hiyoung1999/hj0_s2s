#pragma once

#include <memory>
#include <string>

#include "mj_bridge.h"
#include "mj_simulate.h"

namespace MJ_SIM {

extern std::shared_ptr<MJ_BRIDGE::MJ_Bridge> sim_bridge;

void mj_loop(const std::string& xml_name);

}  // namespace MJ_SIM