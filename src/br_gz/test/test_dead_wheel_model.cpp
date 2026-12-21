// Unit tests of the dead wheel model and the wheel odometry model

#include <gtest/gtest.h>
#include <cmath>

#include "../src/br_gz_dead_wheel_model.hpp"
#include "../src/br_gz_wheel_odom_model.hpp"

using namespace br_gz_dead_wheel;

namespace{

// Drive a body with constant (vx, vy, wz) for t seconds at 50 Hz through the
// wheels and the estimator
// The truth pose is integrated with the middle heading, like br_gz_dead_wheel_odom does
struct Drive{
	double tx = 0.0, ty = 0.0, tyaw = 0.0;
	Odometry odom;
	explicit Drive(const Config &c) : odom(c){}
};

void driveBody(Drive &r, Wheels &w, const Config &c, double vx, double vy, double wz, double t, double tilt = 0.0){
	const double dt = 0.02;
	int n = static_cast<int>(std::round(t / dt));
	for(int i = 0; i < n; i++){
		double dx = vx * dt, dy = vy * dt, dyaw = wz * dt;
		Counts k = w.step(dx, dy, dyaw, tilt);
		double sx, sy;
		r.odom.update(k.a, k.b, dyaw, sx, sy);
		double h = r.tyaw + 0.5 * dyaw;
		r.tx += std::cos(h) * dx - std::sin(h) * dy;
		r.ty += std::sin(h) * dx + std::cos(h) * dy;
		r.tyaw += dyaw;
	}
	(void)c;
}

}

TEST(DeadWheel, MetersPerCount){
	Config c;
	EXPECT_NEAR(metersPerCount(c), M_PI * 0.048 / 2048.0, 1e-12);
}

TEST(DeadWheel, StraightLine){
	Config c;
	Wheels w(c);
	Drive r(c);
	driveBody(r, w, c, 0.8, 0.0, 0.0, 5.0);
	EXPECT_NEAR(r.odom.x(), 4.0, 2.0 * metersPerCount(c));
	EXPECT_NEAR(r.odom.y(), 0.0, 2.0 * metersPerCount(c));
	EXPECT_NEAR(r.odom.yaw(), 0.0, 1e-12);
}

TEST(DeadWheel, SidewaysAndDiagonal){
	Config c;
	Wheels w(c);
	Drive r(c);
	driveBody(r, w, c, 0.5, -0.5, 0.0, 4.0);
	EXPECT_NEAR(r.odom.x(), 2.0, 2.0 * metersPerCount(c));
	EXPECT_NEAR(r.odom.y(), -2.0, 2.0 * metersPerCount(c));
}

TEST(DeadWheel, PureRotationStaysAtTheOrigin){
	// The wheels sit off the centre and read the rotation, the lever arm terms must
	// take it out
	Config c;
	c.ya = 0.25;
	c.xb = -0.30;
	Wheels w(c);
	Drive r(c);
	driveBody(r, w, c, 0.0, 0.0, 1.5, 4.0);
	EXPECT_NEAR(r.odom.yaw(), 6.0, 1e-9);
	EXPECT_NEAR(r.odom.x(), 0.0, 3.0 * metersPerCount(c));
	EXPECT_NEAR(r.odom.y(), 0.0, 3.0 * metersPerCount(c));
}

TEST(DeadWheel, LeverArmTerms){
	// One step of pure rotation: wheel A reads -dyaw * ya, wheel B reads dyaw * xb
	Config c;
	c.ya = 0.20;
	c.xb = -0.15;
	Wheels w(c);
	// 1 rad in one step: A = -0.20 m, B = -0.15 m
	Counts k = w.step(0.0, 0.0, 1.0, 0.0);
	EXPECT_NEAR(k.a * metersPerCount(c), -0.20, metersPerCount(c));
	EXPECT_NEAR(k.b * metersPerCount(c), -0.15, metersPerCount(c));
	// The estimator gives zero displacement for those counts
	Odometry o(c);
	double dx, dy;
	o.update(k.a, k.b, 1.0, dx, dy);
	EXPECT_NEAR(dx, 0.0, metersPerCount(c));
	EXPECT_NEAR(dy, 0.0, metersPerCount(c));
}

TEST(DeadWheel, CurveKeepsTheTruth){
	// A circle: vx 0.5 m/s, wz 0.5 rad/s, radius 1 m, one full turn
	Config c;
	Wheels w(c);
	Drive r(c);
	driveBody(r, w, c, 0.5, 0.0, 0.5, 2.0 * M_PI / 0.5);
	EXPECT_NEAR(r.odom.x(), r.tx, 0.01);
	EXPECT_NEAR(r.odom.y(), r.ty, 0.01);
	EXPECT_NEAR(r.odom.yaw(), r.tyaw, 1e-9);
}

TEST(DeadWheel, Quantisation){
	// A step of a tenth of a count gives no count, but nothing is lost over many steps
	Config c;
	Wheels w(c);
	double step = 0.1 * metersPerCount(c);
	Counts k = w.step(step, 0.0, 0.0, 0.0);
	EXPECT_EQ(k.a, 0);
	int sum = k.a;
	for(int i = 1; i < 1000; i++) sum += w.step(step, 0.0, 0.0, 0.0).a;
	EXPECT_NEAR(sum, 100, 1);
	// Counts are integers: one count is 73.6 um with the 48 mm wheel and 2048 counts
	EXPECT_NEAR(metersPerCount(c) * 1e6, 73.6, 0.1);
}

TEST(DeadWheel, ScaleError){
	Config c;
	c.scale_a = 1.02;
	Wheels w(c);
	Drive r(c);
	driveBody(r, w, c, 1.0, 0.0, 0.0, 5.0);
	EXPECT_NEAR(r.odom.x(), 5.0 * 1.02, 3.0 * metersPerCount(c));
}

TEST(DeadWheel, DroppedCountsOnTilt){
	Config c;
	c.drop_tilt_rate = 0.1;
	c.drop_fraction = 0.5;
	Wheels w(c);
	Drive r(c);
	driveBody(r, w, c, 1.0, 0.0, 0.0, 1.0, 0.05);
	EXPECT_NEAR(r.odom.x(), 1.0, 2.0 * metersPerCount(c));
	driveBody(r, w, c, 1.0, 0.0, 0.0, 1.0, 0.3);
	// The second metre is half lost
	EXPECT_NEAR(r.odom.x(), 1.5, 3.0 * metersPerCount(c));
	Counts k = w.step(0.02, 0.0, 0.0, 0.3);
	EXPECT_TRUE(k.dropped);
	k = w.step(0.02, 0.0, 0.0, 0.0);
	EXPECT_FALSE(k.dropped);
}

TEST(DeadWheel, NoiseIsRepeatableAndZeroMean){
	Config c;
	c.noise_step = 0.001;
	Wheels w1(c, 7), w2(c, 7);
	for(int i = 0; i < 20; i++){
		Counts a = w1.step(0.01, 0.0, 0.0, 0.0);
		Counts b = w2.step(0.01, 0.0, 0.0, 0.0);
		EXPECT_EQ(a.a, b.a);
	}
	Wheels w(c, 3);
	Odometry o(c);
	for(int i = 0; i < 5000; i++){
		Counts k = w.step(0.0, 0.0, 0.0, 0.0);
		double dx, dy;
		o.update(k.a, k.b, 0.0, dx, dy);
	}
	// A random walk of 5000 steps of 1 mm is about 7 cm, the mean must stay near zero
	EXPECT_LT(std::fabs(o.x()), 0.4);
}

TEST(Gyro, BiasAndPerfect){
	Gyro g;
	EXPECT_DOUBLE_EQ(g.read(0.7, 0.005), 0.7);
	Gyro b(0.01, 0.0, 0.0);
	EXPECT_NEAR(b.read(0.0, 0.005), 0.01, 1e-12);
	Gyro d(0.0, 0.001, 0.0, 5);
	for(int i = 0; i < 2000; i++) d.read(0.0, 0.005);
	EXPECT_NE(d.bias(), 0.0);
	EXPECT_LT(std::fabs(d.bias()), 0.02);
}

// ---- wheel odometry model of br_gz_wheel_odom ----
namespace wo = br_gz_wheel_odom;

TEST(WheelOdom, KinematicsRoundTrip){
	wo::Vel v;
	v.vx = 0.4; v.vy = -0.3; v.wz = 0.8;
	wo::WheelSpeeds w = wo::inverseKinematics(v, 0.70);
	wo::Vel b = wo::forwardKinematics(w, 0.70);
	EXPECT_NEAR(b.vx, v.vx, 1e-12);
	EXPECT_NEAR(b.vy, v.vy, 1e-12);
	EXPECT_NEAR(b.wz, v.wz, 1e-12);
}

TEST(WheelOdom, StraightLineWithScale){
	wo::Config c;
	for(int i = 0; i < 4; i++) c.scale[i] = 1.02;
	wo::Model m(c);
	for(int i = 0; i < 250; i++){
		wo::Vel cmd;
		cmd.vx = 1.0;
		m.step(cmd, 0.02);
	}
	EXPECT_NEAR(m.x(), 5.0 * 1.02, 1e-9);
	EXPECT_NEAR(m.y(), 0.0, 1e-9);
	EXPECT_NEAR(m.yaw(), 0.0, 1e-9);
}

TEST(WheelOdom, SidewaysIsTheCommand){
	// The model reads the command, not the slipped body motion: vy 0.5 gives 0.5 m/s
	wo::Config c;
	wo::Model m(c);
	for(int i = 0; i < 100; i++){
		wo::Vel cmd;
		cmd.vy = 0.5;
		m.step(cmd, 0.02);
	}
	EXPECT_NEAR(m.y(), 1.0, 1e-9);
	// The body with slip_vy 0.9 would have moved 0.9 m
	EXPECT_GT(m.y(), 0.9 * 1.0);
}

TEST(WheelOdom, PureRotation){
	wo::Config c;
	wo::Model m(c);
	for(int i = 0; i < 100; i++){
		wo::Vel cmd;
		cmd.wz = 1.0;
		m.step(cmd, 0.02);
	}
	EXPECT_NEAR(m.yaw(), 2.0, 1e-9);
	EXPECT_NEAR(m.x(), 0.0, 1e-9);
	EXPECT_NEAR(m.y(), 0.0, 1e-9);
}

TEST(WheelOdom, UnequalWheelsDriftTheHeading){
	wo::Config c;
	c.scale[0] = 1.00;
	c.scale[1] = 1.04;
	c.scale[2] = 1.00;
	c.scale[3] = 1.04;
	wo::Model m(c);
	for(int i = 0; i < 250; i++){
		wo::Vel cmd;
		cmd.vx = 1.0;
		m.step(cmd, 0.02);
	}
	EXPECT_GT(m.yaw(), 0.01);
}

TEST(WheelOdom, AccelerationSlipOnlyWhileAccelerating){
	wo::Config c;
	c.acc_slip = 0.05;
	wo::Model m(c);
	// first step has no acceleration (nothing before it)
	wo::Vel cmd;
	cmd.vx = 1.0;
	wo::Vel r = m.step(cmd, 0.02);
	EXPECT_NEAR(r.vx, 1.0, 1e-12);
	// 1 m/s^2 speed up: reading is 0.05 * 1 above the command
	cmd.vx = 1.02;
	r = m.step(cmd, 0.02);
	EXPECT_NEAR(r.vx, 1.02 + 0.05 * 1.0, 1e-9);
	// braking: reads more forward motion as well (the wheels spin ahead of the body)
	cmd.vx = 1.0;
	r = m.step(cmd, 0.02);
	EXPECT_NEAR(r.vx, 1.0 + 0.05 * 1.0, 1e-9);
	// constant speed: no extra
	r = m.step(cmd, 0.02);
	EXPECT_NEAR(r.vx, 1.0, 1e-9);
}

TEST(WheelOdom, NoiseRepeatableWithSeed){
	wo::Config c;
	c.noise_wheel = 0.02;
	wo::Model a(c, 4), b(c, 4);
	wo::Vel cmd;
	cmd.vx = 0.5;
	for(int i = 0; i < 50; i++){
		wo::Vel ra = a.step(cmd, 0.02);
		wo::Vel rb = b.step(cmd, 0.02);
		EXPECT_DOUBLE_EQ(ra.vx, rb.vx);
	}
	EXPECT_NE(a.x(), 50 * 0.5 * 0.02);
}
