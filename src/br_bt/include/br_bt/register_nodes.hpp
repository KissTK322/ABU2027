#ifndef BR_BT_REGISTER_NODES_HPP
#define BR_BT_REGISTER_NODES_HPP
// Registers all BR nodes with a BT.CPP v4 factory

#include <behaviortree_cpp/bt_factory.h>

#include <memory>
#include <string>
#include <vector>

#include "br_bt/backend.hpp"
#include "br_bt/context.hpp"

namespace br_bt {

// Register the custom nodes (names as in the XML)
void registerBrNodes(BT::BehaviorTreeFactory& factory, std::shared_ptr<IRobotBackend> backend, std::shared_ptr<BrContext> ctx);

// Names registered above (for tests)
const std::vector<std::string>& brNodeIds();
} // namespace br_bt

#endif
