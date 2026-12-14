// Unit tests of the mecanum limiter math

#include <gtest/gtest.h>
#include <cmath>

#include "../src/br_gz_mecanum_limits.hpp"

using namespace br_gz_mecanum;

TEST(MecanumLimits, AxisLimits){
	Limits l;
	Vel c = limitAxes({5.0, 0.0, 0.0}, l);
	EXPECT_DOUBLE_EQ(c.vx, 1.0);
	c = limitAxes({0.0, -0.5, 0.0}, l);
	EXPECT_DOUBLE_EQ(c.vy, -0.5);
	c = limitAxes({0.0, 3.0, 0.0}, l);
	EXPECT_DOUBLE_EQ(c.vy, 0.7);
	c = limitAxes({0.0, 0.0, -9.0}, l);
	// wmax 2.0 then the wheel sum 0.7 * 2.0 = 1.4 scales it to 1/0.7
	EXPECT_NEAR(c.wz, -1.0 / 0.7, 1e-9);
}

TEST(MecanumLimits, WheelSaturation){
	Limits l;
	Vel c = limitAxes({1.0, 0.7, 2.0}, l);
	double w = std::fabs(c.vx) + std::fabs(c.vy) + l.k_wheel * std::fabs(c.wz);
	EXPECT_NEAR(w, l.vmax_x, 1e-9);
	// same ratio as the clamped command
	EXPECT_NEAR(c.vy / c.vx, 0.7, 1e-9);
	// small command stays
	c = limitAxes({0.3, 0.1, 0.2}, l);
	EXPECT_DOUBLE_EQ(c.vx, 0.3);
	EXPECT_DOUBLE_EQ(c.vy, 0.1);
	EXPECT_DOUBLE_EQ(c.wz, 0.2);
}

TEST(MecanumLimits, Accel){
	Limits l;
	Vel p;
	Vel o = limitAccel(p, {1.0, 0.7, 2.0}, l, 0.1);
	EXPECT_NEAR(o.vx, 0.1, 1e-12);
	EXPECT_NEAR(o.vy, 0.1, 1e-12);
	EXPECT_NEAR(o.wz, 0.3, 1e-12);
	// reaches the target and does not overshoot
	for(int i = 0; i < 100; i++) o = limitAccel(o, {1.0, 0.7, 2.0}, l, 0.1);
	EXPECT_DOUBLE_EQ(o.vx, 1.0);
	EXPECT_DOUBLE_EQ(o.vy, 0.7);
	EXPECT_DOUBLE_EQ(o.wz, 2.0);
	// braking is limited too
	o = limitAccel(o, {0.0, 0.0, 0.0}, l, 0.1);
	EXPECT_NEAR(o.vx, 0.9, 1e-12);
}

TEST(MecanumLimits, Slip){
	Limits l;
	Vel o = applySlip({1.0, 0.5, 1.0}, l);
	EXPECT_DOUBLE_EQ(o.vx, 1.0);
	EXPECT_DOUBLE_EQ(o.vy, 0.45);
	EXPECT_DOUBLE_EQ(o.wz, 1.0);
}

int main(int argc, char **argv){
	testing::InitGoogleTest(&argc, argv);
	return RUN_ALL_TESTS();
}
