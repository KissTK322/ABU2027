// BR deskew core tests, synthetic scans of a room
// Robot Club KMITL (RB27) BR team

#include <chrono>
#include <cmath>
#include <cstdio>

#include <gtest/gtest.h>

#include "synth_scan.hpp"

using namespace synth;

namespace{

struct tCase{
	const char *name;
	double vx, vy, w;
};

br::tMount mountIdentity(){
	return br::tMount();
}

// Yaw 90 deg and a pitch of 20 deg, 0.1 0.05 0.4 m from the base
br::tMount mountTilted(){
	br::tMount m;
	const double y = M_PI / 2.0;
	const double p = 20.0 * M_PI / 180.0;
	const double cy = std::cos(y), sy = std::sin(y), cp = std::cos(p), sp = std::sin(p);
	// Rz(y) * Ry(p)
	const double r[9] = {
		cy * cp, -sy, cy * sp,
		sy * cp, cy, sy * sp,
		-sp, 0.0, cp
	};
	for(int i = 0; i < 9; i++)
		m.r[i] = r[i];
	m.t[0] = 0.1; m.t[1] = 0.05; m.t[2] = 0.4;
	return m;
}

tMotion motionOf(const tCase &c){
	tMotion m;
	m.pose_end.x = 1.0;
	m.pose_end.y = 0.5;
	m.pose_end.th = 0.3;
	m.vx = c.vx;
	m.vy = c.vy;
	m.w = c.w;
	return m;
}

// Raw and deskewed error of one scan, the raw one is the same scan without motion
void runCase(const tCase &c, int mode, const br::tMount &mnt, const tScanCfg &scfg, double &raw, double &fix){
	tRoom room;
	tMotion mot = motionOf(c);
	std::vector<uint8_t> in = makeScan(room, mot, mnt, scfg);
	const size_t n = in.size() / 24;
	br::OdomBuffer odom;
	fillOdom(odom, mot, -1.0, 0.05, 50.0, 100.0);
	br::Deskewer d;
	br::tDeskewCfg cfg;
	cfg.mode = mode;
	std::vector<uint8_t> out(in.size());
	const int st = d.run(in.data(), out.data(), n, layout(), 100.0, odom, cfg, mnt);
	ASSERT_EQ(st, br::DESKEW_OK);
	fix = maxWallError(room, mot, out.data(), n, 24);

	// Same cloud, only the mount (no motion correction)
	br::OdomBuffer none(1);
	std::vector<uint8_t> out2(in.size());
	d.run(in.data(), out2.data(), n, layout(), 100.0, none, cfg, mnt);
	raw = maxWallError(room, mot, out2.data(), n, 24);
}

const tCase kCases[] = {
	{"1.0 m/s forward", 1.0, 0.0, 0.0},
	{"1.5 m/s forward", 1.5, 0.0, 0.0},
	{"1.5 m/s sideways", 0.0, 1.5, 0.0},
	{"1.5 m/s diagonal", 1.06, 1.06, 0.0},
	{"rotating 1 rad/s", 0.0, 0.0, 1.0},
	{"rotating 2 rad/s", 0.0, 0.0, -2.0},
	{"1.0 m/s and 1 rad/s", 1.0, 0.0, 1.0},
	{"1.5 m/s and -1.5 rad/s", 1.5, 0.3, -1.5}
};

}

TEST(DeskewCore, WallStraightInterpolate){
	for(const tCase &c : kCases){
		double raw = 0.0, fix = 0.0;
		runCase(c, 0, mountIdentity(), tScanCfg(), raw, fix);
		std::printf("%-26s raw %.3f m  deskew %.4f m\n", c.name, raw, fix);
		EXPECT_GT(raw, 0.05) << c.name;
		EXPECT_LT(fix, 0.01) << c.name;
	}
}

TEST(DeskewCore, WallStraightVelocity){
	for(const tCase &c : kCases){
		double raw = 0.0, fix = 0.0;
		runCase(c, 1, mountIdentity(), tScanCfg(), raw, fix);
		EXPECT_LT(fix, 0.01) << c.name;
	}
}

TEST(DeskewCore, TiltedMountAndOtherDirection){
	tScanCfg s;
	s.dir = -1.0;
	s.az0 = 4.0;
	for(const tCase &c : kCases){
		double raw = 0.0, fix = 0.0;
		runCase(c, 0, mountTilted(), s, raw, fix);
		EXPECT_LT(fix, 0.01) << c.name;
	}
}

// No points in the first and last packets, only the lower rings
// Same holes at both ends are exact, a different size shifts the time a little
TEST(DeskewCore, HolesInTheScan){
	tScanCfg s;
	s.skip_first = 30;
	s.skip_last = 30;
	s.drop_rings = 7;
	for(const tCase &c : kCases){
		double raw = 0.0, fix = 0.0;
		runCase(c, 0, mountIdentity(), s, raw, fix);
		EXPECT_LT(fix, 0.01) << c.name;
	}
	s.skip_first = 25;
	s.skip_last = 40;
	for(const tCase &c : kCases){
		double raw = 0.0, fix = 0.0;
		runCase(c, 0, mountIdentity(), s, raw, fix);
		EXPECT_LT(fix, 0.03) << c.name;
	}
}

// Time slot of every point against the real capture time
TEST(DeskewCore, PointTimes){
	tRoom room;
	tMotion mot = motionOf(kCases[1]);
	br::tMount mnt = mountIdentity();
	tScanCfg s;
	std::vector<uint8_t> in = makeScan(room, mot, mnt, s);
	const size_t n = in.size() / 24;
	br::OdomBuffer odom;
	fillOdom(odom, mot, -1.0, 0.05, 50.0, 100.0);
	br::Deskewer d;
	std::vector<uint8_t> out(in.size());
	br::tDeskewCfg cfg;
	d.run(in.data(), out.data(), n, layout(), 100.0, odom, cfg, mnt);
	EXPECT_EQ(d.slots().size(), n);
	// 16 points per packet, the same packet number for all
	double worst = 0.0;
	for(size_t i = 0; i < n; i++){
		const int k = static_cast<int>(i / 16);
		const double age = 0.2 * (599 - k) / 600.0;
		worst = std::fmax(worst, std::fabs(d.slots()[i] * 0.2 / DESKEW_BINS - age));
	}
	std::printf("time slot error max %.5f s\n", worst);
	EXPECT_LT(worst, 0.001);
}

TEST(DeskewCore, NoOdometryOnlyMount){
	tRoom room;
	tMotion mot = motionOf(kCases[0]);
	br::tMount mnt = mountTilted();
	std::vector<uint8_t> in = makeScan(room, mot, mnt, tScanCfg());
	const size_t n = in.size() / 24;
	br::OdomBuffer none(1);
	br::Deskewer d;
	std::vector<uint8_t> out(in.size());
	br::tDeskewCfg cfg;
	EXPECT_EQ(d.run(in.data(), out.data(), n, layout(), 100.0, none, cfg, mnt), br::DESKEW_NO_ODOM);
	// first point, by hand
	float x, y, z, ox, oy, oz;
	std::memcpy(&x, in.data(), 4); std::memcpy(&y, in.data() + 4, 4); std::memcpy(&z, in.data() + 8, 4);
	std::memcpy(&ox, out.data(), 4); std::memcpy(&oy, out.data() + 4, 4); std::memcpy(&oz, out.data() + 8, 4);
	EXPECT_NEAR(ox, mnt.r[0] * x + mnt.r[1] * y + mnt.r[2] * z + mnt.t[0], 1e-4);
	EXPECT_NEAR(oy, mnt.r[3] * x + mnt.r[4] * y + mnt.r[5] * z + mnt.t[1], 1e-4);
	EXPECT_NEAR(oz, mnt.r[6] * x + mnt.r[7] * y + mnt.r[8] * z + mnt.t[2], 1e-4);
}

TEST(DeskewCore, NanPointsStay){
	tRoom room;
	tMotion mot = motionOf(kCases[0]);
	br::tMount mnt = mountIdentity();
	std::vector<uint8_t> in = makeScan(room, mot, mnt, tScanCfg());
	const size_t n = in.size() / 24;
	const float nan = NAN;
	for(size_t i = 100; i < n; i += 97)
		std::memcpy(in.data() + i * 24, &nan, 4);
	br::OdomBuffer odom;
	fillOdom(odom, mot, -1.0, 0.05, 50.0, 100.0);
	br::Deskewer d;
	std::vector<uint8_t> out(in.size());
	EXPECT_EQ(d.run(in.data(), out.data(), n, layout(), 100.0, odom, br::tDeskewCfg(), mnt), br::DESKEW_OK);
	EXPECT_EQ(d.slots()[100], -1);
	float x;
	std::memcpy(&x, out.data() + 100 * 24, 4);
	EXPECT_TRUE(std::isnan(x));
}

TEST(DeskewCore, CpuPerScan){
	tRoom room;
	tMotion mot = motionOf(kCases[6]);
	br::tMount mnt = mountTilted();
	std::vector<uint8_t> in = makeScan(room, mot, mnt, tScanCfg());
	const size_t n = in.size() / 24;
	br::OdomBuffer odom;
	fillOdom(odom, mot, -1.0, 0.05, 100.0, 100.0);
	br::Deskewer d;
	std::vector<uint8_t> out(in.size());
	br::tDeskewCfg cfg;
	const int runs = 500;
	const auto t0 = std::chrono::steady_clock::now();
	for(int i = 0; i < runs; i++)
		d.run(in.data(), out.data(), n, layout(), 100.0, odom, cfg, mnt);
	const auto t1 = std::chrono::steady_clock::now();
	const double us = std::chrono::duration<double, std::micro>(t1 - t0).count() / runs;
	std::printf("deskew %zu points: %.0f us per scan, %.3f %% of one core at 5 Hz\n", n, us, us * 5.0 / 1e4);
	EXPECT_LT(us * 5.0 / 1e4, 3.0);
}

// Points in a small sector only (sim lidar): the start azimuth gives the time
TEST(DeskewCore, SectorOnlyStartAzimuthSet){
	tScanCfg s;
	s.skip_first = 400;
	s.skip_last = 120;
	tRoom room;
	for(const tCase &c : kCases){
		tMotion mot = motionOf(c);
		br::tMount mnt = mountIdentity();
		std::vector<uint8_t> in = makeScan(room, mot, mnt, s);
		const size_t n = in.size() / 24;
		br::OdomBuffer odom;
		fillOdom(odom, mot, -1.0, 0.05, 50.0, 100.0);
		br::Deskewer d;
		br::tDeskewCfg cfg;
		std::vector<uint8_t> out(in.size());
		// Without the start azimuth there is no time
		EXPECT_EQ(d.run(in.data(), out.data(), n, layout(), 100.0, odom, cfg, mnt), br::DESKEW_SHORT);
		// Packet 0 azimuth of the generator, atan2(y, -x) of its points
		cfg.start_azimuth = s.az0;
		EXPECT_EQ(d.run(in.data(), out.data(), n, layout(), 100.0, odom, cfg, mnt), br::DESKEW_OK);
		EXPECT_LT(maxWallError(room, mot, out.data(), n, 24), 0.01) << c.name;
	}
}

// A full scan first, then scans with a sector only: the start azimuth is learned
TEST(DeskewCore, SectorOnlyStartAzimuthLearned){
	tRoom room;
	br::Deskewer d;
	tScanCfg full;
	tScanCfg part;
	part.skip_first = 150;
	part.skip_last = 300;
	part.dir = -1.0;
	full.dir = -1.0;
	for(const tCase &c : kCases){
		tMotion mot = motionOf(c);
		br::tMount mnt = mountIdentity();
		br::OdomBuffer odom;
		fillOdom(odom, mot, -1.0, 0.05, 50.0, 100.0);
		br::tDeskewCfg cfg;
		std::vector<uint8_t> in = makeScan(room, mot, mnt, full);
		std::vector<uint8_t> out(in.size());
		EXPECT_EQ(d.run(in.data(), out.data(), in.size() / 24, layout(), 100.0, odom, cfg, mnt), br::DESKEW_OK);
		in = makeScan(room, mot, mnt, part);
		out.resize(in.size());
		EXPECT_EQ(d.run(in.data(), out.data(), in.size() / 24, layout(), 100.0, odom, cfg, mnt), br::DESKEW_OK);
		EXPECT_LT(maxWallError(room, mot, out.data(), in.size() / 24, 24), 0.01) << c.name;
	}
}
