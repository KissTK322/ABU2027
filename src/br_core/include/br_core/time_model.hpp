#ifndef BR_CORE_TIME_MODEL_HPP
#define BR_CORE_TIME_MODEL_HPP
// motion and handling time estimates (D3.4 point 6, D8.4). No ROS.

#include <string>
#include <vector>

#include "br_core/types.hpp"

namespace br {

struct TimeModel {
	// motion (config/time_model.yaml, section `motion`)
	double v_max_ground = 1.5, v_max_L1 = 1.2, v_max_L2 = 0.6; // m/s
	double v_ramp = 0.8;                                       // m/s, ramp traverse
	double a_max = 1.0;                                        // m/s^2
	double turn_s = 0.3;                                       // per corner > turn_threshold_deg
	double turn_threshold_deg = 30.0;
	double settle_s = 0.5; // tracker goal-settle time, once per drive leg
	// mechanism durations in seconds (section `mech`)
	double stairs_climb_s = 8.0;
	double pick_one_s = 2.5, pick_two_s = 4.0;
	double place_earth_layer0_s = 3.0, place_earth_layer1_s = 3.5, place_sky_s = 4.0, l2_extra_s = 1.0;
	double climb_up_s = 6.0, climb_down_s = 4.0;
	double mustika_handover_s = 3.0, enshrine_s = 5.0;
	// failure probabilities (section `failure_probability`)
	double p_fail_pick = 0.03, p_fail_place_earth = 0.05, p_fail_place_sky = 0.08, p_fail_climb = 0.05;
	// Throwing Robot follow_br model (section `tr`)
	double tr_first_delivery_s = 18.0, tr_earth_trip_s = 14.0, tr_sky_trip_s = 16.0;

	static TimeModel defaults(){ return TimeModel{}; }
	// Throws std::runtime_error (with the key path) on a schema error or an unreadable file.
	// Missing keys keep their defaults.
	static TimeModel load(const std::string& path);

	double vMax(Tier t) const { return t == Tier::Ground ? v_max_ground : t == Tier::L1 ? v_max_L1 : v_max_L2; }

	// Time to drive a straight segment of length d from rest to rest (D3.4 point 6):
	// d / v + v / a if d > v^2 / a, else 2 * sqrt(d / a).
	double straightTime(double d, double v) const;
	// Sum of straightTime over the polyline + turn_s per corner over turn_threshold_deg,
	// + settle_s once if `settle`. Fewer than 2 poses = 0 s (settle only).
	double pathTime(const std::vector<Pose2>& poses, double v, bool settle = true) const;

	// ---- the one drive cost function (router edges, router legs and PoiTimeTable use it)
// The base runs one trapezoid profile along the polyline and only slows at real corners:
// legTime = straightTime(L, v) + corners * turn_s. pathTime above restarts at every
// waypoint (~2x too slow on cell paths)
	double legTime(double length_m, int corners, double v) const { return length_m <= 1e-9 ? 0.0 : straightTime(length_m,
		v) + corners * turn_s; }
	// Polyline length in metres.
	static double polylineLength(const std::vector<Pose2>& poses);
	// Number of interior vertices whose direction change exceeds turn_threshold_deg.
	int countCorners(const std::vector<Pose2>& poses) const;
	// legTime of a polyline (no settle). Fewer than 2 poses or zero length: 0 s.
	double driveTime(const std::vector<Pose2>& poses, double v) const { return legTime(polylineLength(poses), countCorners(poses), v); }

	double pickTime(int n_blocks) const { return n_blocks >= 2 ? pick_two_s : pick_one_s; }
	// `layer`: 0, 1 (Earth) or 2 (Sky, the top layer). L2 adds l2_extra_s.
	double placeTime(BlockType b, int layer, Tier tier) const;
	double pFailPlace(BlockType b) const { return b == BlockType::Sky ? p_fail_place_sky : p_fail_place_earth; }
};
} // namespace br

#endif
