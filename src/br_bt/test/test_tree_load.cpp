// BR BT tree load tests
// Robot Club KMITL (RB27) BR team
#include <gtest/gtest.h>

#include <algorithm>

#include "rig.hpp"

using namespace brtest;

TEST(TreeLoad, MainTreeLoadsWithAllNodesRegistered){
	Rig rig;
	EXPECT_FALSE(rig.tree.subtrees.empty());
	// Every design node of D7.3 is registered.
	const auto registered = rig.factory.builders();
	for(const char* id : {"WaitForStart", "InitLocalization", "NotFrozen", "LocalizationOk", "IsEndgame", "SelectNextTask",
	                      "NavigateToPoi", "SpotStillValid", "TransferHasBlocks", "WaitForTransfer", "MechAction",
	                      "ActivateTierGrid", "ConfirmTier", "CommitFailure", "ReleaseAndRetreat", "HoldUntilBuzzer"})
		EXPECT_TRUE(registered.count(id)) << id;
	for(const auto& id : br_bt::brNodeIds()) EXPECT_TRUE(registered.count(id)) << id;
	// The subtrees of D7.4 exist.
	const auto& ids = rig.factory.registeredBehaviorTrees();
	for(const char* id : {"BR_Main", "WorkLoop", "EnterL1", "PickAtTransfer", "PlaceOnSpot", "ChangeTier", "MustikaRun"})
		EXPECT_NE(std::find(ids.begin(), ids.end(), id), ids.end()) << id;
}

TEST(TreeLoad, UnknownNodeFails){
	Rig rig; // factory with all BR nodes
	const std::string xml = R"(<root BTCPP_format="4" main_tree_to_execute="T">
		<BehaviorTree ID="T"><Sequence><NotFrozen/><FlyToTheMoon/></Sequence></BehaviorTree></root>)";
	EXPECT_THROW(rig.factory.createTreeFromText(xml), BT::RuntimeError);
}

TEST(TreeLoad, MissingBrNodeRegistrationFails){
	// A factory without the BR nodes cannot load the main tree.
	BT::BehaviorTreeFactory bare;
	EXPECT_THROW(bare.createTreeFromFile(treePath()), BT::RuntimeError);
}

TEST(TreeLoad, UnknownPortFails){
	Rig rig;
	const std::string xml = R"(<root BTCPP_format="4" main_tree_to_execute="T">
		<BehaviorTree ID="T"><NavigateToPoi poi="transfer" bogus_port="1"/></BehaviorTree></root>)";
	EXPECT_THROW(rig.factory.createTreeFromText(xml), BT::RuntimeError);
}

TEST(TreeLoad, BadXmlFileFails){
	Rig rig;
	EXPECT_THROW(rig.factory.createTreeFromFile("/nonexistent/br_main.xml"), std::exception);
}
