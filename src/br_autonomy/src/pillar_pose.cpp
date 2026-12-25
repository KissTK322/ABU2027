// BR pose from the Central Pillar (lidar) and the turn rate (IMU)
// Robot Club KMITL (RB27) BR team

#include "pillar_pose.hpp"

#include <algorithm>
#include <cmath>

namespace br_autonomy{

void GyroYaw::add(double t, double wz, bool bStand){
	const double dt = f64T_ > 0 ? t - f64T_ : 0.0;
	if(dt < 0) return; // old message
	f64T_ = t;
	if(dt > kGap){ // the turn in the hole is not known
		bSet_ = false;
		f64Stand_ = 0;
		return;
	}
	f64Stand_ = bStand && std::fabs(wz) < kStandRate ? f64Stand_ + dt : 0.0;
	if(f64Stand_ > kStandWait){
		// Mean of all standing time first, later a slow filter (the bias moves with the heat)
		f64BiasTime_ = std::min(f64BiasTime_ + dt, kBiasTau);
		f64Bias_ += dt / std::max(f64BiasTime_, dt) * (wz - f64Bias_);
	}
	f64Yaw_ += (wz - f64Bias_) * dt;
	f64Rate_ = std::fabs(wz - f64Bias_);
	old_.emplace_back(t, f64Yaw_);
	while(t - old_.front().first > 1.0) old_.pop_front();
}

double GyroYaw::yawAt(double t) const{
	if(old_.empty() || t >= old_.back().first) return f64Yaw_;
	const auto it = std::lower_bound(old_.begin(), old_.end(), std::make_pair(t, -1e9));
	return it->second;
}

std::optional<PointXY> PillarPose::find(const std::vector<PointXY>& pts, const br::Pose2& est) const{
	const double c = std::cos(est.yaw), s = std::sin(est.yaw);
	std::vector<PointXY> q;
	for(const auto& a : pts){
		const double fx = est.x + c * a.x - s * a.y, fy = est.y + s * a.x + c * a.y;
		if(std::hypot(fx - p_.x, fy - p_.y) < p_.search_m) q.push_back(a);
	}
	if(int(q.size()) < p_.min_points) return std::nullopt;

	// Start behind the middle of the points, the lidar sees only the front side
	auto median = [&](double PointXY::* m) {
					  std::vector<double> v;
					  for(const auto& a : q) v.push_back(a.*m);
					  std::nth_element(v.begin(), v.begin() + long(v.size() / 2), v.end());
					  return v[v.size() / 2];
				  };
	PointXY o{median(&PointXY::x), median(&PointXY::y)};
	const double d0 = std::hypot(o.x, o.y);
	if(d0 < 2.0 * p_.r) return std::nullopt;
	return fit(q, {o.x + o.x / d0 * 0.7 * p_.r, o.y + o.y / d0 * 0.7 * p_.r});
}

std::optional<PointXY> PillarPose::fit(const std::vector<PointXY>& q, PointXY o) const{
	// Circle with a known radius, least squares, points far from it fall out step by step
	int n = 0;
	double e2 = 0;
	for(int it = 0; it < 12; ++it){
		const double band = std::max(0.05, 0.3 - 0.05 * it);
		double axx = 0, axy = 0, ayy = 0, bx = 0, by = 0;
		n = 0;
		e2 = 0;
		for(const auto& a : q){
			const double dx = a.x - o.x, dy = a.y - o.y, l = std::hypot(dx, dy);
			const double e = l - p_.r;
			if(l < 1e-6 || std::fabs(e) > band) continue;
			const double ux = dx / l, uy = dy / l;
			axx += ux * ux;
			axy += ux * uy;
			ayy += uy * uy;
			bx += ux * e;
			by += uy * e;
			e2 += e * e;
			++n;
		}
		const double det = axx * ayy - axy * axy;
		if(n < p_.min_points || det < 1e-3 * n * n) return std::nullopt;
		o.x += (ayy * bx - axy * by) / det;
		o.y += (axx * by - axy * bx) / det;
	}
	if(std::sqrt(e2 / n) > p_.max_rms) return std::nullopt;

	// The front of the pillar must be in the fit. Without this only the two edges can fit a
	// circle 0.13 m in front of the real one. Points inside the circle are a sign of it
	int inside = 0, behind = 0;
	const double d = std::hypot(o.x, o.y);
	for(const auto& a : q){
		const double dx = a.x - o.x, dy = a.y - o.y;
		if(std::hypot(dx, dy) < p_.r - 0.05) ++inside;
		else if(std::hypot(dx, dy) < p_.r + 0.05 && dx * o.x + dy * o.y > 0.3 * p_.r * d) ++behind;
	}
	if(inside > n / 5 || behind > n / 5) return std::nullopt;
	return o;
}

std::optional<br::Pose2> PillarPose::pose(const std::vector<PointXY>& pts, const br::Pose2& est, double f64Yaw) const{
	const auto o = find(pts, est);
	if(!o) return std::nullopt;
	const double c = std::cos(f64Yaw), s = std::sin(f64Yaw);
	return br::Pose2{p_.x - (c * o->x - s * o->y), p_.y - (s * o->x + c * o->y), std::remainder(f64Yaw, 2.0 * M_PI)};
}

br::Pose2 PoseFix::apply(const br::Pose2& p) const{
	const double c = std::cos(c_.yaw), s = std::sin(c_.yaw);
	return {c * p.x - s * p.y + c_.x, s * p.x + c * p.y + c_.y, p.yaw + c_.yaw};
}

double PoseFix::offset(const br::Pose2& est) const{
	// est is after the correction, go back to the pose before it
	const double c = std::cos(c_.yaw), s = std::sin(c_.yaw), x = est.x - c_.x, y = est.y - c_.y;
	return std::hypot(est.x - (c * x + s * y), est.y - (-s * x + c * y));
}

bool PoseFix::add(const br::Pose2& est, const br::Pose2& measured){
	const double turn = std::remainder(measured.yaw - est.yaw, 2.0 * M_PI);
	if(std::hypot(measured.x - est.x, measured.y - est.y) > kMaxXy || std::fabs(turn) > kMaxYaw) return false;
	// Step that brings est to measured, a part of it goes on top of the old correction
	const double a = f64Gain_ * turn, c = std::cos(a), s = std::sin(a);
	const double gx = est.x + f64Gain_ * (measured.x - est.x), gy = est.y + f64Gain_ * (measured.y - est.y);
	const double tx = gx - (c * est.x - s * est.y), ty = gy - (s * est.x + c * est.y);
	c_ = {c * c_.x - s * c_.y + tx, s * c_.x + c * c_.y + ty, c_.yaw + a};
	return true;
}
} // namespace br_autonomy
