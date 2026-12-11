// Transfer Area perception tests, synthetic point clouds
// Robot Club KMITL (RB27) BR team

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <cstring>
#include <random>

#include "sensor_msgs/msg/point_cloud2.hpp"
#include "transfer_perception.hpp"

using br_autonomy::Rigid3;
using br_autonomy::TransferCore;
using br_autonomy::TransferParams;

namespace{
struct Cloud{
	std::vector<float> xyz; // xyz interleaved, step 12
	void add(float x, float y, float z){xyz.push_back(x); xyz.push_back(y); xyz.push_back(z);}
	size_t n() const {return xyz.size() / 3;}
	const uint8_t * data() const {return reinterpret_cast<const uint8_t *>(xyz.data());}
};

// cube surface points (top + 4 sides), centre (cx,cy), side s, resting on z0
void addCube(Cloud & c, float cx, float cy, float s, float z0, float step, float zshift = 0){
	for(float u = -s / 2; u <= s / 2 + 1e-4f; u += step){
		for(float v = -s / 2; v <= s / 2 + 1e-4f; v += step){
			c.add(cx + u, cy + v, z0 + zshift + s);                 // top
		}
		for(float h = 0.03f; h <= s; h += step){
			c.add(cx + u, cy - s / 2, z0 + zshift + h); c.add(cx + u, cy + s / 2, z0 + zshift + h);
			c.add(cx - s / 2, cy + u, z0 + zshift + h); c.add(cx + s / 2, cy + u, z0 + zshift + h);
		}
	}
}
void addSphere(Cloud & c, float cx, float cy, float r, float zc){
	for(float th = 0; th < 3.1416f; th += 0.12f){
		for(float ph = 0; ph < 6.283f; ph += 0.12f){
			const float z = zc + r * std::cos(th);
			if(th > 1.7f){
				continue;
			}                     // lower hemisphere hidden
			c.add(cx + r * std::sin(th) * std::cos(ph), cy + r * std::sin(th) * std::sin(ph), z);
		}
	}
}
Rigid3 identity(){return Rigid3{};}
} // namespace

TEST(TransferPerception, EarthSkyAndNoise)
{
	Cloud c;
	addCube(c, 3.3f, -1.5f, 0.35f, 0.6f, 0.03f);
	addCube(c, 3.7f, -1.1f, 0.20f, 0.6f, 0.03f);
	std::mt19937 g(1);
	std::uniform_real_distribution<float> ux(-6, 6), uy(-6, 6), uz(0, 1.2);
	for(int i = 0; i < 3000; ++i){
		float x = ux(g), y = uy(g);
		if(x > 2.9f && x < 4.1f && y > -1.9f && y < -0.7f){
			continue;
		}                                                            // outside box (+margin)
		c.add(x, y, uz(g));
	}
	// low points inside the box below the crop height (floor returns) and above it
	for(float x = 3.0f; x < 4.0f; x += 0.05f){
		c.add(x, -1.3f, 0.6f); c.add(x, -1.3f, 1.6f);
	}
	TransferCore core{TransferParams{}};
	const auto r = core.process(c.data(), c.n(), 12, 0, 4, 8, identity());
	EXPECT_EQ(r.n_earth, 1);
	EXPECT_EQ(r.n_sky, 1);
	EXPECT_EQ(r.n_mustika, 0);
	EXPECT_EQ(r.n_unknown, 0);
}

TEST(TransferPerception, RedMirrorAndTransform)
{
	Cloud c; // cloud frame offset by (+1,+2,+0.1) from map
	addCube(c, -3.3f - 1.f, -1.5f - 2.f, 0.35f, 0.6f - 0.1f, 0.03f);
	Rigid3 T;
	T.t[0] = 1; T.t[1] = 2; T.t[2] = 0.1f;
	TransferParams p; p.red = true;
	TransferCore core{p};
	const auto r = core.process(c.data(), c.n(), 12, 0, 4, 8, T);
	EXPECT_EQ(r.n_earth, 1);
	EXPECT_EQ(r.n_sky, 0);
	TransferCore blue{TransferParams{}};
	EXPECT_EQ(blue.process(c.data(), c.n(), 12, 0, 4, 8, T).n_earth, 0);
}

TEST(TransferPerception, MustikaHeldAndOnFloor)
{
	Cloud c;
	addSphere(c, 3.5f, -1.3f, 0.105f, 0.6f + 0.35f); // held, high
	TransferCore core{TransferParams{}};
	auto r = core.process(c.data(), c.n(), 12, 0, 4, 8, identity());
	EXPECT_EQ(r.n_mustika, 1);
	EXPECT_EQ(r.n_sky, 0);
	Cloud d;
	addSphere(d, 3.5f, -1.3f, 0.105f, 0.6f + 0.105f); // on floor
	r = core.process(d.data(), d.n(), 12, 0, 4, 8, identity());
	EXPECT_EQ(r.n_mustika, 1);
	EXPECT_EQ(r.n_sky, 0);
}

TEST(TransferPerception, Timing9600Points)
{
	Cloud c;
	addCube(c, 3.3f, -1.5f, 0.35f, 0.6f, 0.03f);
	addCube(c, 3.7f, -1.1f, 0.20f, 0.6f, 0.03f);
	std::mt19937 g(2);
	std::uniform_real_distribution<float> ux(2.5f, 4.5f), uy(-2.2f, -0.4f), uz(0.0f, 1.2f);
	while(c.n() < 9600){
		c.add(ux(g), uy(g), uz(g));
	}
	c.xyz.resize(9600 * 3);
	TransferCore core{TransferParams{}};
	core.process(c.data(), c.n(), 12, 0, 4, 8, identity()); // warm-up
	double best = 1e9;
	for(int i = 0; i < 20; ++i){
		const auto t0 = std::chrono::steady_clock::now();
		core.process(c.data(), c.n(), 12, 0, 4, 8, identity());
		const auto t1 = std::chrono::steady_clock::now();
		best = std::min(best, std::chrono::duration<double, std::milli>(t1 - t0).count());
	}
	std::printf("process(9600 pts) best of 20 = %.4f ms\n", best);
#ifdef NDEBUG
	EXPECT_LT(best, 1.0);
#endif
}

int main(int argc, char ** argv){
	testing::InitGoogleTest(&argc, argv);
	return RUN_ALL_TESTS();
}
