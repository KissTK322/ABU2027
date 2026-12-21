// Unit tests of the localization reset at a reference point, explicit clock
// Robot Club KMITL (RB27) BR team

#include <gtest/gtest.h>

#include "ref_reset.hpp"

using br_autonomy::RefReset;
using br_autonomy::RefResetInput;
using br_autonomy::RefResetParams;

namespace{
RefResetParams params(){
	RefResetParams p;
	p.enabled = true;
	p.min_points = 50;
	return p;
}

// Standing at the reference point, scan fresh with 80 points, estimate 0.3 m off
RefResetInput arrived(double t){
	RefResetInput in;
	in.t = t;
	in.at_reference = true;
	in.tf_ok = true;
	in.est = {3.2, -1.3, 0.0};
	in.est_z = 1.1;
	in.expected = {3.5, -1.3, 0.0};
	in.expected_z = 1.1;
	in.points = 80;
	in.cloud_t = t;
	return in;
}
} // namespace

TEST(RefReset, ResetsWhenStillStrongViewAndOff){
	RefReset r(params());
	EXPECT_FALSE(r.update(arrived(10.0)).reset); // not still yet
	auto d = r.update(arrived(11.2));
	EXPECT_TRUE(d.checked);
	EXPECT_TRUE(d.reset);
	EXPECT_EQ(r.resets(), 1);
}

TEST(RefReset, OneCheckPerArrival){
	RefReset r(params());
	r.update(arrived(10.0));
	EXPECT_TRUE(r.update(arrived(11.2)).reset);
	EXPECT_FALSE(r.update(arrived(11.4)).checked);
	EXPECT_FALSE(r.update(arrived(15.0)).checked);
	// leaves, comes back after the cooldown
	RefResetInput away = arrived(16.0);
	away.at_reference = false;
	r.update(away);
	EXPECT_TRUE(r.update(arrived(40.0)).reset); // it stood all the time
	EXPECT_EQ(r.resets(), 2);
}

TEST(RefReset, NoResetWhenClose){
	RefReset r(params());
	auto in = arrived(10.0);
	in.est.x = 3.45;
	r.update(in);
	in = arrived(11.2);
	in.est.x = 3.45;
	auto d = r.update(in);
	EXPECT_TRUE(d.checked);
	EXPECT_FALSE(d.reset);
}

TEST(RefReset, SuspectForcesReset){
	RefReset r(params());
	auto in = arrived(10.0);
	in.est.x = 3.5;
	r.update(in);
	in = arrived(11.2);
	in.est.x = 3.5;
	in.suspect = true;
	EXPECT_TRUE(r.update(in).reset);
}

TEST(RefReset, ZOffResets){
	RefReset r(params());
	auto in = arrived(10.0);
	in.est.x = 3.5;
	in.est_z = 0.9;
	r.update(in);
	in.t = 11.2;
	in.cloud_t = 11.2;
	EXPECT_TRUE(r.update(in).reset);
}

TEST(RefReset, WeakViewNeverResets){
	RefReset r(params());
	RefResetInput in = arrived(10.0);
	in.points = 10;
	for(double t = 10.0; t < 25.0; t += 0.5){
		in.t = t;
		in.cloud_t = t;
		EXPECT_FALSE(r.update(in).reset);
	}
	EXPECT_EQ(r.resets(), 0);
	EXPECT_EQ(r.checks(), 1); // the skip after arrive_wait_s counts as a check
}

TEST(RefReset, MovingNeverResets){
	RefReset r(params());
	for(double t = 10.0; t < 14.0; t += 0.2){
		auto in = arrived(t);
		in.est.x = 3.0 + 0.05 * (t - 10.0);
		EXPECT_FALSE(r.update(in).reset);
	}
}

TEST(RefReset, FarMeansLostNoBlindReset){
	RefReset r(params());
	auto in = arrived(10.0);
	in.est.x = 1.0;
	r.update(in);
	in = arrived(11.2);
	in.est.x = 1.0;
	auto d = r.update(in);
	EXPECT_TRUE(d.checked);
	EXPECT_FALSE(d.reset);
}

TEST(RefReset, StaleCloudBlocks){
	RefReset r(params());
	auto in = arrived(10.0);
	in.cloud_t = 5.0;
	r.update(in);
	in.t = 11.5;
	EXPECT_FALSE(r.update(in).checked);
}

TEST(RefReset, OffIsSilent){
	auto p = params();
	p.enabled = false;
	RefReset r(p);
	r.update(arrived(10.0));
	EXPECT_FALSE(r.update(arrived(12.0)).checked);
}

TEST(RefReset, YawAloneDoesNotReset){
	RefReset r(params());
	auto in = arrived(10.0);
	in.est.x = 3.5;
	in.est.yaw = 0.4;
	r.update(in);
	in.t = 11.2;
	in.cloud_t = 11.2;
	auto d = r.update(in);
	EXPECT_TRUE(d.checked);
	EXPECT_FALSE(d.reset);
}

TEST(RefReset, YawChecksWhenSet){
	auto p = params();
	p.yaw_rad = 0.09;
	RefReset r(p);
	auto in = arrived(10.0);
	in.est.x = 3.5;
	in.est.yaw = 0.4;
	r.update(in);
	in.t = 11.2;
	in.cloud_t = 11.2;
	EXPECT_TRUE(r.update(in).reset);
}
