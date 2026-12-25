// Unit tests of the iRob navigation handshake, explicit clock (docs/design.md D6.3)
// Robot Club KMITL (RB27) BR team

#include <gtest/gtest.h>

#include "nav_handshake.hpp"

using br_autonomy::NavHandshake;
using br_bt::OpStatus;

namespace{
struct Rig{
	int n_path = 0, n_stop = 0;
	NavHandshake hs;
	Rig() : hs(NavHandshake::Io{[this](const std::vector<br::Pose2>&) { ++n_path; }, [this]() { ++n_stop; }}, {}){}
	std::vector<br::Pose2> wps{{0, 0, 0}, {1, 0, 0}};
};
} // namespace

TEST(NavHandshake, HappyPath){
	Rig r;
	r.hs.start(r.wps, 3.0, 0.0);
	EXPECT_EQ(r.n_path, 1);
	EXPECT_EQ(r.hs.status(), OpStatus::Running);
	r.hs.onStat("starting", 0.1);
	r.hs.onStat("done", 2.0);
	EXPECT_EQ(r.hs.status(), OpStatus::Succeeded);
}

// New iRob tracker (Dec 2026) says "running" instead of "starting"
TEST(NavHandshake, NewTrackerRunningWord){
	Rig r;
	r.hs.start(r.wps, 3.0, 0.0);
	r.hs.onStat("done", 0.01); // old goal, must be ignored
	EXPECT_EQ(r.hs.status(), OpStatus::Running);
	r.hs.onStat("running", 0.1);
	r.hs.onStat("done", 2.0);
	EXPECT_EQ(r.hs.status(), OpStatus::Succeeded);
}

TEST(NavHandshake, StaleDoneBeforeStartingDoesNotComplete){
	Rig r;
	r.hs.start(r.wps, 3.0, 0.0);
	r.hs.onStat("done", 0.01); // belongs to the previous goal
	EXPECT_EQ(r.hs.status(), OpStatus::Running);
	EXPECT_EQ(r.hs.staleIgnored(), 1);
	r.hs.onStat("starting", 0.05);
	EXPECT_EQ(r.hs.status(), OpStatus::Running);
	r.hs.onStat("done", 1.5);
	EXPECT_EQ(r.hs.status(), OpStatus::Succeeded);
}

TEST(NavHandshake, DoneWhileIdleIsIgnored){
	Rig r;
	r.hs.onStat("done", 0.0);
	EXPECT_EQ(r.hs.status(), OpStatus::Idle);
}

TEST(NavHandshake, ResendOnceThenFail){
	Rig r;
	r.hs.start(r.wps, 3.0, 0.0);
	r.hs.update(0.5);
	EXPECT_EQ(r.n_path, 1);
	r.hs.update(1.1);
	EXPECT_EQ(r.n_path, 2); // resent once
	EXPECT_EQ(r.hs.status(), OpStatus::Running);
	r.hs.update(2.0);
	EXPECT_EQ(r.hs.status(), OpStatus::Running);
	r.hs.update(2.2);
	EXPECT_EQ(r.hs.status(), OpStatus::Failed);
	EXPECT_EQ(r.n_path, 2);
}

TEST(NavHandshake, SelfCausedCancelIsIgnored){
	Rig r;
	r.hs.start(r.wps, 3.0, 0.0);
	r.hs.onStat("starting", 0.1);
	r.hs.start(r.wps, 3.0, 1.0); // new goal while busy: stop first
	EXPECT_EQ(r.n_stop, 1);
	EXPECT_EQ(r.n_path, 1); // path waits for the echo
	EXPECT_EQ(r.hs.status(), OpStatus::Running);
	r.hs.onStat("canceled", 1.05); // our own stop
	EXPECT_EQ(r.n_path, 2);
	r.hs.onStat("starting", 1.1);
	r.hs.onStat("canceled", 1.2); // a late echo inside the ignore window must not fail the goal
	EXPECT_EQ(r.hs.status(), OpStatus::Running);
	r.hs.onStat("done", 3.0);
	EXPECT_EQ(r.hs.status(), OpStatus::Succeeded);
}

TEST(NavHandshake, PathSentAfterSettleIfNoEcho){
	Rig r;
	r.hs.start(r.wps, 3.0, 0.0);
	r.hs.onStat("starting", 0.1);
	r.hs.start(r.wps, 3.0, 1.0);
	r.hs.update(1.2);
	EXPECT_EQ(r.n_path, 1);
	r.hs.update(1.4);
	EXPECT_EQ(r.n_path, 2);
}

TEST(NavHandshake, ForeignCancelFails){
	Rig r;
	r.hs.start(r.wps, 3.0, 0.0);
	r.hs.onStat("starting", 0.1);
	r.hs.onStat("canceled", 0.5);
	EXPECT_EQ(r.hs.status(), OpStatus::Failed);
}

TEST(NavHandshake, FailedFromTracker){
	Rig r;
	r.hs.start(r.wps, 3.0, 0.0);
	r.hs.onStat("starting", 0.1);
	r.hs.onStat("failed", 0.5);
	EXPECT_EQ(r.hs.status(), OpStatus::Failed);
}

TEST(NavHandshake, StuckTimeoutStopsAndFails){
	Rig r;
	r.hs.start(r.wps, 3.0, 0.0);
	r.hs.onStat("starting", 0.1);
	r.hs.update(8.0); // < 2*3+3 = 9
	EXPECT_EQ(r.hs.status(), OpStatus::Running);
	r.hs.update(9.2);
	EXPECT_EQ(r.hs.status(), OpStatus::Failed);
	EXPECT_EQ(r.n_stop, 1);
	r.hs.onStat("canceled", 9.3); // echo of the stop is harmless
	EXPECT_EQ(r.hs.status(), OpStatus::Failed);
}

TEST(NavHandshake, StopMotionIgnoresFollowingCancel){
	Rig r;
	r.hs.start(r.wps, 3.0, 0.0);
	r.hs.onStat("starting", 0.1);
	r.hs.stop(0.5);
	EXPECT_EQ(r.hs.status(), OpStatus::Idle);
	r.hs.start(r.wps, 3.0, 0.6); // new goal right after the stop
	r.hs.onStat("canceled", 0.65); // echo of the stop arrives while WaitStarting
	EXPECT_EQ(r.hs.status(), OpStatus::Running);
	r.hs.onStat("starting", 0.7);
	r.hs.onStat("done", 2.0);
	EXPECT_EQ(r.hs.status(), OpStatus::Succeeded);
}

// The robot hangs on something: fail early, the next path goes back first
TEST(NavHandshake, StallFailsAndTheNextPathGoesBack){
	std::vector<br::Pose2> sent;
	int n_stop = 0;
	NavHandshake hs(NavHandshake::Io{[&](const std::vector<br::Pose2>& w) { sent = w; }, [&]() { ++n_stop; }}, {});
	hs.start({{0, 0, 0}, {2, 0, 0}}, 20.0, 0.0);
	hs.onStat("starting", 0.1);
	double t = 0.1;
	for(; t < 1.1; t += 0.1) hs.update(t, {t * 0.5, 0, 0}); // drives to x 0.5
	for(; t < 3.0; t += 0.1) hs.update(t, {0.5, 0, 0});
	EXPECT_EQ(hs.status(), OpStatus::Running); // stands for 2 s, not yet
	for(; t < 4.0; t += 0.1) hs.update(t, {0.5, 0, 0});
	EXPECT_EQ(hs.status(), OpStatus::Failed);
	EXPECT_EQ(hs.stalls(), 1);
	EXPECT_EQ(n_stop, 1);
	hs.start({{0.5, 0, 0}, {2, 0, 0}}, 3.0, t);
	ASSERT_EQ(sent.size(), 3u);
	EXPECT_LT(sent[1].x, 0.26);
	EXPECT_GT(sent[1].x, 0.15);
	EXPECT_DOUBLE_EQ(sent[2].x, 2.0);
	// Only once
	hs.onStat("starting", t + 0.1);
	hs.onStat("done", t + 0.2);
	hs.start({{2, 0, 0}, {3, 0, 0}}, 3.0, t + 0.3);
	EXPECT_EQ(sent.size(), 2u);
}

// Turning on the spot is not standing
TEST(NavHandshake, TurningIsNotAStall){
	Rig r;
	r.hs.start(r.wps, 20.0, 0.0);
	r.hs.onStat("starting", 0.1);
	for(double t = 0.1; t < 8.0; t += 0.1) r.hs.update(t, {0, 0, 0.2 * t});
	EXPECT_EQ(r.hs.status(), OpStatus::Running);
}

// The tracker can stop just before the goal for ever: plan again, do not go back
TEST(NavHandshake, StallNearTheGoalDoesNotGoBack){
	std::vector<br::Pose2> sent;
	NavHandshake hs(NavHandshake::Io{[&](const std::vector<br::Pose2>& w) { sent = w; }, []() {}}, {});
	hs.start({{0, 0, 0}, {2, 0, 0}}, 20.0, 0.0);
	hs.onStat("starting", 0.1);
	double t = 0.1;
	for(; t < 2.0; t += 0.1) hs.update(t, {t, 0, 0});
	for(; t < 5.0; t += 0.1) hs.update(t, {1.9, 0, 0});
	EXPECT_EQ(hs.status(), OpStatus::Failed);
	hs.start({{1.9, 0, 0}, {2, 0, 0}}, 1.0, t);
	EXPECT_EQ(sent.size(), 2u);
}
