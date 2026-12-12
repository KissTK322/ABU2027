#ifndef BR_BT_RIG_HPP
#define BR_BT_RIG_HPP
// Test rig: BrContext (real br_core config), MockBackend and the main tree

#include <gtest/gtest.h>

#include <memory>
#include <string>

#include "br_bt/register_nodes.hpp"
#include "br_core/scoring.hpp"
#include "mock_backend.hpp"

namespace brtest {

inline std::string treePath(){ return std::string(BR_BT_SOURCE_DIR) + "/trees/br_main.xml"; }

struct Rig {
	std::shared_ptr<br_bt::BrContext> ctx;
	std::shared_ptr<MockBackend> mock;
	BT::BehaviorTreeFactory factory;
	BT::Tree tree;

	explicit Rig(const std::string& strategy = "lookahead", br::Team team = br::Team::Blue, br_bt::BrParams params = {}, const std::string& max_tier = "L2"){
		ctx = br_bt::BrContext::fromConfigDir(BR_CORE_CONFIG_DIR, team, params, strategy, max_tier);
		br::WorldState truth = br::makeInitialWorld(ctx->spec, team);
		std::vector<MockBackend::Climb> climbs;
		for(br::Tier t : {br::Tier::L1, br::Tier::L2})
			for(const auto& c : ctx->router.grid(t).connectors())
				if(c.kind == "mech") climbs.push_back({t, c.to_tier, c.from_pose, c.to_pose});
		mock = std::make_shared<MockBackend>(truth, climbs, ctx->spec.poi("transfer").pose, ctx->spec.poi("central_pillar").pose);
		mock->rules = ctx->rules;
		br_bt::registerBrNodes(factory, mock, ctx);
		tree = factory.createTreeFromFile(treePath());
	}

	BT::NodeStatus step(double dt = 0.05){
		mock->advance(dt);
		return tree.tickOnce();
	}
	void run(double seconds, double dt = 0.05){
		const int n = int(seconds / dt + 0.5);
		for(int i = 0; i < n; ++i) step(dt);
	}
	// Press the start switch (zone 1 = start_B unless given)
	void press(int zone = 1, bool retry = false){
		mock->start = br_bt::StartInfo{true, ctx->world.team, uint8_t(zone), retry, mock->start.seq + 1};
	}
};
} // namespace brtest

#endif
