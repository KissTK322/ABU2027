// BR core motion and handling time model
// Robot Club KMITL (RB27) BR team
#include "br_core/time_model.hpp"

#include <cmath>
#include <stdexcept>

#include <yaml-cpp/yaml.h>

namespace br {

double TimeModel::straightTime(double d, double v) const {
	if(d <= 0.0) return 0.0;
	if(d > v * v / a_max) return d / v + v / a_max;
	return 2.0 * std::sqrt(d / a_max);
}

double TimeModel::pathTime(const std::vector<Pose2>& p, double v, bool settle) const {
	double t = 0.0;
	const double cos_thr = std::cos(turn_threshold_deg * kPi / 180.0);
	for(size_t k = 1; k < p.size(); ++k){
		const double dx = p[k].x - p[k - 1].x, dy = p[k].y - p[k - 1].y;
		const double d = std::hypot(dx, dy);
		t += straightTime(d, v);
		if(k >= 2 && d > 1e-9){
			const double px = p[k - 1].x - p[k - 2].x, py = p[k - 1].y - p[k - 2].y;
			const double pd = std::hypot(px, py);
			if(pd > 1e-9 && (dx * px + dy * py) / (d * pd) < cos_thr) t += turn_s;
		}
	}
	return settle ? t + settle_s : t;
}

double TimeModel::polylineLength(const std::vector<Pose2>& p){
	double l = 0.0;
	for(size_t k = 1; k < p.size(); ++k) l += std::hypot(p[k].x - p[k - 1].x, p[k].y - p[k - 1].y);
	return l;
}

int TimeModel::countCorners(const std::vector<Pose2>& p) const {
	const double cos_thr = std::cos(turn_threshold_deg * kPi / 180.0);
	int n = 0;
	double px = 0.0, py = 0.0, pd = 0.0; // previous non-degenerate segment
	for(size_t k = 1; k < p.size(); ++k){
		const double dx = p[k].x - p[k - 1].x, dy = p[k].y - p[k - 1].y;
		const double d = std::hypot(dx, dy);
		if(d <= 1e-9) continue;
		if(pd > 0.0 && (dx * px + dy * py) / (d * pd) < cos_thr) ++n;
		px = dx;
		py = dy;
		pd = d;
	}
	return n;
}

double TimeModel::placeTime(BlockType b, int layer, Tier tier) const {
	double t = b == BlockType::Sky ? place_sky_s : (layer <= 0 ? place_earth_layer0_s : place_earth_layer1_s);
	if(tier == Tier::L2) t += l2_extra_s;
	return t;
}

namespace {
void getd(const YAML::Node& sec, const char* section, const char* key, double& out){
	const YAML::Node n = sec[key];
	if(!n.IsDefined()) return;
	try{
		out = n.as<double>();
	}catch(const YAML::Exception&){
		throw std::runtime_error(std::string("time model: time_model.") + section + "." + key + ": expected a number");
	}
}
} // namespace

TimeModel TimeModel::load(const std::string& path){
	YAML::Node root;
	try{
		root = YAML::LoadFile(path);
	}catch(const YAML::Exception& e){
		throw std::runtime_error("time model '" + path + "': " + e.what());
	}
	const YAML::Node n = root["time_model"];
	if(!n.IsDefined() || !n.IsMap()) throw std::runtime_error("time model '" + path + "': missing key time_model");
	TimeModel m;
	const YAML::Node motion = n["motion"], mech = n["mech"], fail = n["failure_probability"], tr = n["tr"];
	if(motion.IsDefined()){
		getd(motion, "motion", "v_max_ground", m.v_max_ground);
		getd(motion, "motion", "v_max_L1", m.v_max_L1);
		getd(motion, "motion", "v_max_L2", m.v_max_L2);
		getd(motion, "motion", "v_ramp", m.v_ramp);
		getd(motion, "motion", "a_max", m.a_max);
		getd(motion, "motion", "turn_s", m.turn_s);
		getd(motion, "motion", "turn_threshold_deg", m.turn_threshold_deg);
		getd(motion, "motion", "settle_s", m.settle_s);
	}
	if(mech.IsDefined()){
		getd(mech, "mech", "stairs_climb", m.stairs_climb_s);
		getd(mech, "mech", "pick_one", m.pick_one_s);
		getd(mech, "mech", "pick_two", m.pick_two_s);
		getd(mech, "mech", "place_earth_layer0", m.place_earth_layer0_s);
		getd(mech, "mech", "place_earth_layer1", m.place_earth_layer1_s);
		getd(mech, "mech", "place_sky", m.place_sky_s);
		getd(mech, "mech", "l2_extra", m.l2_extra_s);
		getd(mech, "mech", "climb_up", m.climb_up_s);
		getd(mech, "mech", "climb_down", m.climb_down_s);
		getd(mech, "mech", "mustika_handover", m.mustika_handover_s);
		getd(mech, "mech", "enshrine", m.enshrine_s);
	}
	if(fail.IsDefined()){
		getd(fail, "failure_probability", "pick", m.p_fail_pick);
		getd(fail, "failure_probability", "place_earth", m.p_fail_place_earth);
		getd(fail, "failure_probability", "place_sky", m.p_fail_place_sky);
		getd(fail, "failure_probability", "climb", m.p_fail_climb);
	}
	if(tr.IsDefined()){
		getd(tr, "tr", "first_delivery", m.tr_first_delivery_s);
		getd(tr, "tr", "earth_trip", m.tr_earth_trip_s);
		getd(tr, "tr", "sky_trip", m.tr_sky_trip_s);
	}
	if(m.a_max <= 0.0 || m.v_max_ground <= 0.0 || m.v_max_L1 <= 0.0 || m.v_max_L2 <= 0.0 || m.v_ramp <= 0.0)
		throw std::runtime_error("time model: speeds and a_max must be > 0");
	return m;
}
} // namespace br
