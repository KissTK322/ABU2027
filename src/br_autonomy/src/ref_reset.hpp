// BR localization reset at a reference point (end of the ramp, Transfer Area)
// Robot Club KMITL (RB27) BR team
#ifndef BR_AUTONOMY_REF_RESET_HPP
#define BR_AUTONOMY_REF_RESET_HPP

#include <string>

#include "br_core/types.hpp"

namespace br_autonomy{

struct RefResetParams{
	bool enabled = false;      // sim on, real robot off until tested
	double xy_m = 0.12;        // reset when the xy distance to the expected pose is above this
	double z_m = 0.12;         // or the z distance
	double yaw_rad = 0.0;      // or the yaw distance, 0 = off, the robot stands off the path yaw
	double max_xy_m = 1.0;     // above this the robot is lost, a reset to the expected pose would be blind
	double still_s = 1.0;      // the robot must stand this long
	double still_move_m = 0.02; // moves less than this count as standing
	int min_points = 100;      // lidar points in the last scan: the view must be strong
	double cloud_age_s = 1.0;  // the scan must be newer than this
	double arrive_wait_s = 8.0; // give up the check this long after the arrival
	double cooldown_s = 20.0;  // between two resets
};

struct RefResetInput{
	double t = 0;
	bool at_reference = false; // the BT drive to a reference point succeeded and the tier is the one of the point
	bool tf_ok = false;
	bool suspect = false;      // localization_suspect of the BT context
	br::Pose2 est{};           // estimated pose
	double est_z = 0;
	br::Pose2 expected{};      // pose the tracker was sent to
	double expected_z = 0;
	int points = 0;            // points of the last scan
	double cloud_t = -1e9;     // when it arrived
};

struct RefResetDecision{
	bool checked = false;      // a check was made this call
	bool reset = false;        // call reinitLocalization(expected, expected_z)
	std::string why;           // text for the log
};

// One check per arrival. No ROS, the node feeds it every tick
class RefReset{
	public:
	explicit RefReset(RefResetParams p) : p_(p){}
	RefResetDecision update(const RefResetInput& in);
	int resets() const { return resets_; }
	int checks() const { return checks_; }
	const RefResetParams& params() const { return p_; }

	private:
	RefResetParams p_;
	bool armed_ = false;
	double t_arrive_ = 0, still_since_ = 0, last_reset_ = -1e9;
	br::Pose2 anchor_{};
	bool have_anchor_ = false;
	int resets_ = 0, checks_ = 0;
};
} // namespace br_autonomy

#endif
