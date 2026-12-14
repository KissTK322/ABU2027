// BR gz mecanum limiter math, no ROS here (unit tested)
// Robot Club KMITL (RB27) BR team

#ifndef BR_GZ_MECANUM_LIMITS_HPP
#define BR_GZ_MECANUM_LIMITS_HPP

#include <algorithm>
#include <cmath>

namespace br_gz_mecanum{

struct Vel{
	double vx = 0.0;
	double vy = 0.0;
	double wz = 0.0;
};

struct Limits{
	double vmax_x = 1.0;
	double vmax_y = 0.7;
	double wmax = 2.0;
	double k_wheel = 0.70;
	double ax_max = 1.0;
	double ay_max = 1.0;
	double aw_max = 3.0;
	double slip_vy = 0.9;
};

inline double clampAbs(double v, double l){
	return std::max(-l, std::min(l, v));
}

// Per axis limits, then the 4 wheel saturation: scale all three
inline Vel limitAxes(Vel c, const Limits &l){
	c.vx = clampAbs(c.vx, l.vmax_x);
	c.vy = clampAbs(c.vy, l.vmax_y);
	c.wz = clampAbs(c.wz, l.wmax);
	double w = std::fabs(c.vx) + std::fabs(c.vy) + l.k_wheel * std::fabs(c.wz);
	if(w > l.vmax_x && w > 0.0){
		double s = l.vmax_x / w;
		c.vx *= s;
		c.vy *= s;
		c.wz *= s;
	}
	return c;
}

// Move prev toward target, at most a * dt per axis
inline double rampAxis(double prev, double target, double a, double dt){
	double d = a * dt;
	return prev + std::max(-d, std::min(d, target - prev));
}

inline Vel limitAccel(const Vel &prev, const Vel &target, const Limits &l, double dt){
	Vel o;
	o.vx = rampAxis(prev.vx, target.vx, l.ax_max, dt);
	o.vy = rampAxis(prev.vy, target.vy, l.ay_max, dt);
	o.wz = rampAxis(prev.wz, target.wz, l.aw_max, dt);
	return o;
}

// Sideways slip of the rollers
inline Vel applySlip(Vel c, const Limits &l){
	c.vy *= l.slip_vy;
	return c;
}

}

#endif // BR_GZ_MECANUM_LIMITS_HPP
