#include "transport/zenoh_input.hpp"
#include <cstdlib>
#include <fstream>
#include <stdexcept>

namespace xgc2_ros_visualizer {
// Test-only ELF interposition at the SDK boundary. The node and RPC worker
// run normally; the probe owns exactly when this member's open may return.
std::unique_ptr<ZenohInput> ZenohInput::open(const std::string&, const std::string&,
                                             std::size_t, Callback) {
  const std::string pipe = std::getenv("VIS_TEST_OPEN_PIPE");
  std::ofstream(pipe + ".entered", std::ios::app).put('1');
  std::ifstream(pipe).get();
  throw std::runtime_error("released test open");
}
}
