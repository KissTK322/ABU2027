// BR BT node registration
// Robot Club KMITL (RB27) BR team
#include "br_bt/register_nodes.hpp"

#include "br_bt/nodes/endgame.hpp"
#include "br_bt/nodes/mech.hpp"
#include "br_bt/nodes/motion.hpp"
#include "br_bt/nodes/planning.hpp"
#include "br_bt/nodes/start.hpp"

namespace br_bt {

// Helper, register one node class with its builder
template <class T>
static void brRegister(BT::BehaviorTreeFactory& f, const std::string& id, std::shared_ptr<IRobotBackend> be,
		std::shared_ptr<BrContext> ctx){
	BT::NodeBuilder builder = [be, ctx](const std::string& name, const BT::NodeConfig& config){
		return std::make_unique<T>(name, config, be, ctx);
	};
	f.registerBuilder<T>(id, builder);
}

void registerBrNodes(BT::BehaviorTreeFactory& f, std::shared_ptr<IRobotBackend> be, std::shared_ptr<BrContext> ctx){
	brRegister<WaitForStartAction>(f, "WaitForStart", be, ctx);
	brRegister<InitLocalizationAction>(f, "InitLocalization", be, ctx);
	brRegister<NotFrozenCondition>(f, "NotFrozen", be, ctx);
	brRegister<NoNewStartCondition>(f, "NoNewStart", be, ctx);
	brRegister<LocalizationOkCondition>(f, "LocalizationOk", be, ctx);
	brRegister<IsEndgameCondition>(f, "IsEndgame", be, ctx);
	brRegister<SelectNextTaskAction>(f, "SelectNextTask", be, ctx);
	brRegister<NavigateToPoiAction>(f, "NavigateToPoi", be, ctx);
	brRegister<SpotStillValidCondition>(f, "SpotStillValid", be, ctx);
	brRegister<TransferHasBlocksCondition>(f, "TransferHasBlocks", be, ctx);
	brRegister<WaitForTransferAction>(f, "WaitForTransfer", be, ctx);
	brRegister<MechOpAction>(f, "MechAction", be, ctx);
	brRegister<ActivateTierGridAction>(f, "ActivateTierGrid", be, ctx);
	brRegister<ConfirmTierAction>(f, "ConfirmTier", be, ctx);
	brRegister<CommitFailureAction>(f, "CommitFailure", be, ctx);
	brRegister<WaitTaskAction>(f, "WaitTask", be, ctx);
	brRegister<ReleaseAndRetreatAction>(f, "ReleaseAndRetreat", be, ctx);
	brRegister<HoldUntilBuzzerAction>(f, "HoldUntilBuzzer", be, ctx);
}

const std::vector<std::string>& brNodeIds(){
	static const std::vector<std::string> ids{
		"WaitForStart",  "InitLocalization", "NotFrozen",         "NoNewStart",        "LocalizationOk",
		"IsEndgame",     "SelectNextTask",   "NavigateToPoi",     "SpotStillValid",    "TransferHasBlocks",
		"WaitForTransfer", "MechAction",     "ActivateTierGrid",  "ConfirmTier",       "CommitFailure",
		"WaitTask",      "ReleaseAndRetreat", "HoldUntilBuzzer"};
	return ids;
}
} // namespace br_bt
