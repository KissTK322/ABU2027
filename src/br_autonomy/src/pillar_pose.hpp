// BR pose from the Central Pillar (lidar) and the turn rate (IMU)
// Robot Club KMITL (RB27) BR team
// The pillar is the only fixed thing the lidar sees from everywhere on L1. It gives x
// and y when the yaw is known. The yaw comes from the gyro and the start pose
#ifndef BR_AUTONOMY_PILLAR_POSE_HPP
#define BR_AUTONOMY_PILLAR_POSE_HPP

#include <cmath>
#include <deque>
#include <optional>
#include <utility>
#include <vector>

#include "br_core/types.hpp"

namespace br_autonomy{

// Yaw from the gyro. The rate it shows while the robot stands is the bias, taken off
class GyroYaw{
	public:
	void set(double f64Yaw){
		f64Yaw_ = f64Yaw;
		bSet_ = true;
		old_.clear();
	}
	void add(double t, double wz, bool bStand);
	// false: no start yaw yet, no message for a while, or a hole in the messages since set()
	bool ok(double now) const { return bSet_ && f64T_ > 0 && now - f64T_ < kGap; }
	double yaw() const { return f64Yaw_; }
	double yawAt(double t) const; // up to 1 s back
	double rate() const { return f64Rate_; } // rad/s, no sign
	double bias() const { return f64Bias_; }

	private:
	static constexpr double kGap = 0.5;       // s
	static constexpr double kStandRate = 0.05; // rad/s, more than this is a turn and not a bias
	static constexpr double kStandWait = 0.5; // s, the robot still shakes after it stopped
	static constexpr double kBiasTau = 3.0;   // s
	double f64Yaw_ = 0, f64Bias_ = 0, f64T_ = -1, f64Stand_ = 0, f64BiasTime_ = 0;
	double f64Rate_ = 0;
	bool bSet_ = false;
	std::deque<std::pair<double, double>> old_; // time and yaw
};

struct PillarParams{
	double x = 0.0, y = 0.0, r = 0.135; // from the field spec
	double search_m = 0.7;    // points this near to the pillar with the estimated pose
	int min_points = 8;
	double max_rms = 0.03;    // m, more than this is not a round pillar
};

struct PointXY{ double x, y; };

class PillarPose{
	public:
	explicit PillarPose(const PillarParams& p = PillarParams()) : p_(p){}
	// Points in the base frame, the estimated pose is only used to find the pillar in them
	std::optional<br::Pose2> pose(const std::vector<PointXY>& pts, const br::Pose2& est, double f64Yaw) const;
	// Centre of the pillar in the base frame
	std::optional<PointXY> find(const std::vector<PointXY>& pts, const br::Pose2& est) const;

	private:
	std::optional<PointXY> fit(const std::vector<PointXY>& q, PointXY o) const;
	PillarParams p_;
};

// Correction of a pose in the field frame, follows the measured poses slowly
class PoseFix{
	public:
	explicit PoseFix(double f64Gain = 0.3) : f64Gain_(f64Gain){}
	void clear(){ c_ = br::Pose2{}; }
	// est has the correction inside. false: too far away, something is wrong, not used
	bool add(const br::Pose2& est, const br::Pose2& measured);
	br::Pose2 apply(const br::Pose2& p) const;
	double yaw() const { return c_.yaw; }
	double offset(const br::Pose2& est) const; // m, how much it moves this pose

	private:
	static constexpr double kMaxXy = 1.0;   // m
	static constexpr double kMaxYaw = 0.35; // rad
	double f64Gain_;
	br::Pose2 c_{};
};
} // namespace br_autonomy

#endif
