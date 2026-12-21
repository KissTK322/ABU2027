// BR gz dead wheel odometry, no ROS here (unit tested, can move to ROS 2 Humble)
// Two unpowered omni tracking wheels in base_link: wheel A measures along x at
// (xa, ya), wheel B measures along y at (xb, yb). The heading comes from the gyro z.
// Wheel reading of a body moving with (vx, vy, wz):
// v_a = vx - wz * ya, v_b = vy + wz * xb
// Robot Club KMITL (RB27) BR team

#ifndef BR_GZ_DEAD_WHEEL_MODEL_HPP
#define BR_GZ_DEAD_WHEEL_MODEL_HPP

#include <cmath>
#include <random>

namespace br_gz_dead_wheel{

struct Config{
	// Wheel A (along x) and wheel B (along y) positions in base_link in m
	double xa = 0.0, ya = 0.10;
	double xb = -0.10, yb = 0.0;
	double wheel_diameter = 0.048;		// m
	int counts_per_rev = 2048;
	// Diameter error of the real wheels (1.01 = reads 1 % too much), the estimator
	// does not know it
	double scale_a = 1.0, scale_b = 1.0;
	// Noise on the wheel travel of one step, standard deviation in m, 0 is off
	double noise_step = 0.0;
	// Tilt rate (rad/s) above which the wheels lose counts (ramp edge, tier change),
	// and the part lost
	double drop_tilt_rate = 0.10;
	double drop_fraction = 0.6;
};

inline double metersPerCount(const Config &c){
	return M_PI * c.wheel_diameter / static_cast<double>(c.counts_per_rev);
}

struct Counts{
	int a = 0;
	int b = 0;
	bool dropped = false;
};

// True body motion to encoder counts
class Wheels{

	public:

	explicit Wheels(const Config &c = Config(), unsigned seed = 1) : cfg(c), gen(seed){}

	// Body step in the middle body frame (speed times dt): dx, dy in m, dyaw in rad,
	// tilt_rate = roll / pitch rate in rad/s
	Counts step(double dx, double dy, double dyaw, double tilt_rate){
		double da = dx - dyaw * cfg.ya;
		double db = dy + dyaw * cfg.xb;
		Counts c;
		if(std::fabs(tilt_rate) > cfg.drop_tilt_rate){
			c.dropped = true;
			da *= 1.0 - cfg.drop_fraction;
			db *= 1.0 - cfg.drop_fraction;
		}
		std::normal_distribution<double> n(0.0, 1.0);
		travelA += da * cfg.scale_a;
		travelB += db * cfg.scale_b;
		if(cfg.noise_step > 0.0){
			travelA += cfg.noise_step * n(gen);
			travelB += cfg.noise_step * n(gen);
		}
		// The encoder counts whole counts, the rest stays in the travel
		long ta = static_cast<long>(std::floor(travelA / metersPerCount(cfg)));
		long tb = static_cast<long>(std::floor(travelB / metersPerCount(cfg)));
		c.a = static_cast<int>(ta - countA);
		c.b = static_cast<int>(tb - countB);
		countA = ta;
		countB = tb;
		return c;
	}

	private:

	Config cfg;
	std::mt19937 gen;
	double travelA = 0.0, travelB = 0.0;
	long countA = 0, countB = 0;
};

// Gyro z: true rate + bias (random walk) + noise
class Gyro{

	public:

	// bias in rad/s, bias_walk in rad/s per sqrt(s), noise in rad/s
	Gyro(double bias = 0.0, double bias_walk = 0.0, double noise = 0.0, unsigned seed = 2) :
		b(bias), walk(bias_walk), sigma(noise), gen(seed){}

	double read(double wz, double dt){
		std::normal_distribution<double> n(0.0, 1.0);
		if(walk > 0.0 && dt > 0.0) b += walk * std::sqrt(dt) * n(gen);
		return wz + b + (sigma > 0.0 ? sigma * n(gen) : 0.0);
	}

	double bias() const { return b; }

	private:

	double b, walk, sigma;
	std::mt19937 gen;
};

// Counts and gyro heading change to a planar pose
class Odometry{

	public:

	explicit Odometry(const Config &c = Config()) : cfg(c){}

	void reset(double x, double y, double yaw){
		px = x;
		py = y;
		pyaw = yaw;
	}

	// Body step (dx, dy) and heading change from the counts, the gyro gives dyaw
	void update(int ca, int cb, double dyaw, double &dx, double &dy){
		double da = ca * metersPerCount(cfg);
		double db = cb * metersPerCount(cfg);
		// Take the lever arm terms out: vx = v_a + wz * ya, vy = v_b - wz * xb
		dx = da + dyaw * cfg.ya;
		dy = db - dyaw * cfg.xb;
		double h = pyaw + 0.5 * dyaw;
		px += std::cos(h) * dx - std::sin(h) * dy;
		py += std::sin(h) * dx + std::cos(h) * dy;
		pyaw += dyaw;
	}

	double x() const { return px; }
	double y() const { return py; }
	double yaw() const { return pyaw; }

	private:

	Config cfg;
	double px = 0.0, py = 0.0, pyaw = 0.0;
};

}

#endif // BR_GZ_DEAD_WHEEL_MODEL_HPP
