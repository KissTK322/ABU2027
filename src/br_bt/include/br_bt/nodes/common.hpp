#ifndef BR_BT_COMMON_HPP
#define BR_BT_COMMON_HPP
// Helper for the node classes

#include <behaviortree_cpp/bt_factory.h>

#include <memory>
#include <string>
#include <utility>

#include "br_bt/backend.hpp"
#include "br_bt/context.hpp"

namespace br_bt {

// Base of every BR node, keeps the backend and the context (like node_instant_ in E12)
template <class Base>
class BrNode : public Base {
	public:
	BrNode(const std::string& name, const BT::NodeConfig& cfg, std::shared_ptr<IRobotBackend> be, std::shared_ptr<BrContext> ctx)
		: Base(name, cfg), brBackend(std::move(be)), brContext(std::move(ctx)){}

	protected:
	std::shared_ptr<IRobotBackend> brBackend;
	std::shared_ptr<BrContext> brContext;
};

using BrCondition = BrNode<BT::ConditionNode>;
using BrSync = BrNode<BT::SyncActionNode>;
using BrStateful = BrNode<BT::StatefulActionNode>;

// Read an input port, use def if it is not set
template <class T>
T portOr(const BT::TreeNode& n, const std::string& key, T def){
	auto r = n.getInput<T>(key);
	return r ? r.value() : def;
}
} // namespace br_bt

#endif
