// BR web app tests: health parsers on fixture files
// Robot Club KMITL (RB27) BR team

#include <fstream>
#include <sstream>

#include <gtest/gtest.h>

// our headers
#include "br_web/web_health.hpp"

static std::string fixture(const std::string &name){
	std::ifstream f(std::string(BR_WEB_FIXTURE_DIR) + "/" + name);
	std::stringstream ss;
	ss << f.rdbuf();
	return ss.str();
}

TEST(WebHealth, CpuPercentFromTwoSamples){
	tWebCpuTimes a, b;
	ASSERT_TRUE(web_parseCpuStat(fixture("proc/stat"), a));
	ASSERT_TRUE(web_parseCpuStat(fixture("proc/stat2"), b));
	EXPECT_EQ(a.u64Total, 22790u);
	EXPECT_EQ(a.u64Idle, 16770u);
	EXPECT_NEAR(web_cpuPercent(a, b), 100.0 * 200.0 / 420.0, 1e-6);
	// no new ticks: 0, not a division by zero
	EXPECT_DOUBLE_EQ(web_cpuPercent(b, b), 0.0);
}

TEST(WebHealth, CpuStatBadText){
	tWebCpuTimes t;
	EXPECT_FALSE(web_parseCpuStat("", t));
	EXPECT_FALSE(web_parseCpuStat("intr 1 2 3", t));
	EXPECT_FALSE(web_parseCpuStat("cpu 1 2", t));
}

TEST(WebHealth, MemInfo){
	double used = 0.0;
	ASSERT_TRUE(web_parseMemInfo(fixture("proc/meminfo"), used));
	EXPECT_NEAR(used, 75.0, 1e-9);
	EXPECT_FALSE(web_parseMemInfo("MemTotal: 100 kB\n", used));
}

TEST(WebHealth, LoadAvg){
	double load[3] = {0, 0, 0};
	ASSERT_TRUE(web_parseLoadAvg(fixture("proc/loadavg"), load));
	EXPECT_DOUBLE_EQ(load[0], 0.52);
	EXPECT_DOUBLE_EQ(load[1], 0.31);
	EXPECT_DOUBLE_EQ(load[2], 0.20);
	EXPECT_FALSE(web_parseLoadAvg("", load));
}

TEST(WebHealth, SelfTicksWithSpaceInName){
	unsigned long long ticks = 0;
	ASSERT_TRUE(web_parseSelfTicks(fixture("proc/self_stat"), ticks));
	EXPECT_EQ(ticks, 150u);
	EXPECT_FALSE(web_parseSelfTicks("garbage", ticks));
}

TEST(WebHealth, MaxThermalZone){
	EXPECT_NEAR(web_readMaxTemp(std::string(BR_WEB_FIXTURE_DIR) + "/sys/class/thermal"), 61.5, 1e-9);
	EXPECT_DOUBLE_EQ(web_readMaxTemp(std::string(BR_WEB_FIXTURE_DIR) + "/does_not_exist"), -1.0);
}

TEST(WebHealth, SnapshotFromFixtureRoot){
	double now = 10.0;
	WebHealth health(BR_WEB_FIXTURE_DIR, [&now](){ return now; });
	tWebHealth h = health.web_snapshot();
	EXPECT_NEAR(h.f64TempC, 61.5, 1e-9);
	EXPECT_NEAR(h.f64MemPercent, 75.0, 1e-9);
	EXPECT_DOUBLE_EQ(h.f64Load[0], 0.52);
	// within 0.5 s the same numbers come back
	now += 0.2;
	EXPECT_DOUBLE_EQ(health.web_snapshot().f64TempC, h.f64TempC);
	now += 1.0;
	tWebHealth h2 = health.web_snapshot();
	EXPECT_GE(h2.f64WebCpuPercent, 0.0);
}
