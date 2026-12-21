// BR gz mecanum wheel odometry model, no ROS here (unit tested)
// Wheel speeds come from the commanded body velocity (after the limiter, before
// the slip), with a wheel radius scale error per wheel, extra slip on
// acceleration and Gaussian noise. The result is integrated to a planar pose.
// Plain C++ so it can move to ROS 2 Humble.
// Robot Club KMITL (RB27) BR team

#ifndef BR_GZ_WHEEL_ODOM_MODEL_HPP
#define BR_GZ_WHEEL_ODOM_MODEL_HPP

#include <cmath>
#include <random>

namespace br_gz_wheel_odom{

struct Vel{
	double vx = 0.0;
	double vy = 0.0;
	double wz = 0.0;
};

struct Config{
	// Lx + Ly of the wheel positions in m, same as k_wheel of the limiter
	double k_wheel = 0.70;
	// Wheel radius error of each wheel (1.02 = the real radius is 2 % too big, it
	// reads 2 % too much)
	double scale[4] = {1.0, 1.0, 1.0, 1.0};
	// Extra wheel speed on acceleration, in s: the wheels spin ahead of the body
	// while it speeds up or brakes
	double acc_slip = 0.0;
	// Noise on every wheel speed, standard deviation in m/s per step, 0 is off
	double noise_wheel = 0.0;
};

// Wheel speeds, order front left, front right, rear left, rear right (rollers in
// X shape)
struct WheelSpeeds{
	double w[4] = {0.0, 0.0, 0.0, 0.0};
};

inline WheelSpeeds inverseKinematics(const Vel &v, double k){
	WheelSpeeds r;
	r.w[0] = v.vx - v.vy - k * v.wz;
	r.w[1] = v.vx + v.vy + k * v.wz;
	r.w[2] = v.vx + v.vy - k * v.wz;
	r.w[3] = v.vx - v.vy + k * v.wz;
	return r;
}

inline Vel forwardKinematics(const WheelSpeeds &w, double k){
	Vel v;
	v.vx = (w.w[0] + w.w[1] + w.w[2] + w.w[3]) / 4.0;
	v.vy = (-w.w[0] + w.w[1] + w.w[2] - w.w[3]) / 4.0;
	v.wz = (-w.w[0] + w.w[1] - w.w[2] + w.w[3]) / (4.0 * k);
	return v;
}

inline double sign(double v){
	return v > 0.0 ? 1.0 : (v < 0.0 ? -1.0 : 0.0);
}

class Model{

	public:

	explicit Model(const Config &c = Config(), unsigned seed = 1) : cfg(c), gen(seed){}

	void reset(double x, double y, double yaw){
		px = x;
		py = y;
		pyaw = yaw;
		bHave = false;
	}

	// One step with the commanded body velocity, returns what the wheels report (body frame)
	Vel step(const Vel &cmd, double dt){
		Vel a;
		if(bHave && dt > 0.0){
			a.vx = (cmd.vx - last.vx) / dt;
			a.vy = (cmd.vy - last.vy) / dt;
			a.wz = (cmd.wz - last.wz) / dt;
		}
		bHave = true;
		last = cmd;
		// The wheels read more than the body does while it speeds up or brakes
		Vel s = cmd;
		s.vx += cfg.acc_slip * std::fabs(a.vx) * dirOf(cmd.vx, a.vx);
		s.vy += cfg.acc_slip * std::fabs(a.vy) * dirOf(cmd.vy, a.vy);
		s.wz += cfg.acc_slip * std::fabs(a.wz) * dirOf(cmd.wz, a.wz);
		WheelSpeeds w = inverseKinematics(s, cfg.k_wheel);
		std::normal_distribution<double> n(0.0, 1.0);
		for(int i = 0; i < 4; i++){
			w.w[i] *= cfg.scale[i];
			if(cfg.noise_wheel > 0.0) w.w[i] += cfg.noise_wheel * n(gen);
		}
		Vel m = forwardKinematics(w, cfg.k_wheel);
		// Integrate with the middle heading of the step
		if(dt > 0.0){
			double h = pyaw + 0.5 * m.wz * dt;
			px += (std::cos(h) * m.vx - std::sin(h) * m.vy) * dt;
			py += (std::sin(h) * m.vx + std::cos(h) * m.vy) * dt;
			pyaw += m.wz * dt;
		}
		return m;
	}

	double x() const { return px; }
	double y() const { return py; }
	double yaw() const { return pyaw; }

	private:

	// Direction of the travel, the acceleration direction when still
	static double dirOf(double v, double a){
		return std::fabs(v) > 1e-3 ? sign(v) : sign(a);
	}

	Config cfg;
	std::mt19937 gen;
	Vel last;
	bool bHave = false;
	double px = 0.0, py = 0.0, pyaw = 0.0;
};

}

#endif // BR_GZ_WHEEL_ODOM_MODEL_HPP
