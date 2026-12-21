// BR localization reset at a reference point
// Robot Club KMITL (RB27) BR team

#include "ref_reset.hpp"

#include <cmath>
#include <cstdio>

namespace br_autonomy{

static double wrapPi(double a){
	while(a > M_PI) a -= 2.0 * M_PI;
	while(a < -M_PI) a += 2.0 * M_PI;
	return a;
}

RefResetDecision RefReset::update(const RefResetInput& in){
	RefResetDecision d;
	if(!p_.enabled) return d;

	// Standing time from the estimated pose
	if(!have_anchor_ || std::hypot(in.est.x - anchor_.x, in.est.y - anchor_.y) > p_.still_move_m){
		anchor_ = in.est;
		have_anchor_ = true;
		still_since_ = in.t;
	}

	if(!in.at_reference){
		armed_ = false;
		return d;
	}
	if(!armed_){ // first tick at this arrival
		armed_ = true;
		t_arrive_ = in.t;
	}
	// armed_ stays true after the check: one arrival is one check, cleared when it leaves
	if(armed_ && t_arrive_ < 0) return d;

	const bool still = in.t - still_since_ >= p_.still_s;
	const bool cloud = in.t - in.cloud_t <= p_.cloud_age_s && in.points >= p_.min_points;
	char buf[320];
	if(!in.tf_ok || !still || !cloud){
		if(in.t - t_arrive_ > p_.arrive_wait_s){
			std::snprintf(
				buf, sizeof buf, "skipped: no good evidence after %.1f s (tf %d, still %d, points %d of %d)",
				in.t - t_arrive_, int(in.tf_ok), int(still), in.points, p_.min_points
			);
			d.checked = true;
			d.why = buf;
			++checks_;
			t_arrive_ = -1; // done with this arrival
		}
		return d;
	}

	const double dxy = std::hypot(in.est.x - in.expected.x, in.est.y - in.expected.y);
	const double dz = std::fabs(in.est_z - in.expected_z);
	const double dyaw = std::fabs(wrapPi(in.est.yaw - in.expected.yaw));
	const bool bad = in.suspect || dxy > p_.xy_m || dz > p_.z_m || (p_.yaw_rad > 0.0 && dyaw > p_.yaw_rad);
	d.checked = true;
	++checks_;
	t_arrive_ = -1;
	std::snprintf(
		buf, sizeof buf,
		"est (%.2f, %.2f, z %.2f, yaw %.2f) expected (%.2f, %.2f, z %.2f, yaw %.2f) residual xy %.3f z %.3f yaw %.3f suspect %d points %d",
		in.est.x, in.est.y, in.est_z, in.est.yaw, in.expected.x, in.expected.y, in.expected_z, in.expected.yaw,
		dxy, dz, dyaw, int(in.suspect), in.points
	);
	d.why = buf;
	if(!bad){
		d.why = "ok, no reset: " + d.why;
		return d;
	}
	if(dxy > p_.max_xy_m){
		d.why = "no reset, too far from the expected pose (lost?): " + d.why;
		return d;
	}
	if(in.t - last_reset_ < p_.cooldown_s){
		d.why = "no reset, cooldown: " + d.why;
		return d;
	}
	last_reset_ = in.t;
	++resets_;
	d.reset = true;
	d.why = "reset: " + d.why;
	return d;
}
} // namespace br_autonomy
