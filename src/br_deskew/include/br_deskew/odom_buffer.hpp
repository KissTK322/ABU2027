#ifndef BR_DESKEW_ODOM_BUFFER_HPP
#define BR_DESKEW_ODOM_BUFFER_HPP

// BR planar pose math and a ring buffer of odometry samples
// Robot Club KMITL (RB27) BR team

#include <cmath>
#include <cstddef>
#include <vector>

namespace br{

struct tPose2{
	double x = 0.0;
	double y = 0.0;
	double th = 0.0;
};

// One odometry sample, the twist is in the base frame
struct tOdomSample{
	double t = 0.0;
	tPose2 pose;
	double vx = 0.0;
	double vy = 0.0;
	double w = 0.0;
};

inline double wrapAngle(double a){
	return a - 2.0 * M_PI * std::floor((a + M_PI) / (2.0 * M_PI));
}

// a * b
inline tPose2 poseMul(const tPose2 &a, const tPose2 &b){
	const double c = std::cos(a.th);
	const double s = std::sin(a.th);
	tPose2 r;
	r.x = a.x + c * b.x - s * b.y;
	r.y = a.y + s * b.x + c * b.y;
	r.th = a.th + b.th;
	return r;
}

// a^-1 * b, the pose b seen from the pose a
inline tPose2 poseRel(const tPose2 &a, const tPose2 &b){
	const double c = std::cos(a.th);
	const double s = std::sin(a.th);
	const double dx = b.x - a.x;
	const double dy = b.y - a.y;
	tPose2 r;
	r.x = c * dx + s * dy;
	r.y = -s * dx + c * dy;
	r.th = wrapAngle(b.th - a.th);
	return r;
}

// Motion of a constant body twist after dt seconds
inline tPose2 poseExp(double vx, double vy, double w, double dt){
	tPose2 r;
	const double psi = w * dt;
	r.th = psi;
	if(std::fabs(psi) < 1e-6){
		r.x = vx * dt;
		r.y = vy * dt;
	}else{
		const double s = std::sin(psi);
		const double c1 = 1.0 - std::cos(psi);
		r.x = (vx * s - vy * c1) / w;
		r.y = (vx * c1 + vy * s) / w;
	}
	return r;
}

// Odometry samples of the last seconds, the memory is allocated once
class OdomBuffer{

	public:

	OdomBuffer(size_t cap = 2048) : buf(cap){}

	void clear(){
		head = 0;
		cnt = 0;
	}

	size_t size() const{
		return cnt;
	}

	bool empty() const{
		return cnt == 0;
	}

	const tOdomSample &at(size_t i) const{
		return buf[(head + i) % buf.size()];
	}

	double oldestTime() const{
		return at(0).t;
	}

	double newestTime() const{
		return at(cnt - 1).t;
	}

	// Samples older than keep_sec are dropped, a clock jump back clears all
	void add(const tOdomSample &s, double keep_sec){
		if(cnt > 0){
			if(s.t < newestTime() - 1.0)
				clear();
			else if(s.t <= newestTime())
				return;
		}
		while(cnt > 0 && at(0).t < s.t - keep_sec){
			head = (head + 1) % buf.size();
			cnt--;
		}
		if(cnt == buf.size()){
			head = (head + 1) % buf.size();
			cnt--;
		}
		buf[(head + cnt) % buf.size()] = s;
		cnt++;
	}

	// Pose at time t, inside the buffer it is interpolated, outside
	// it goes on with the twist of the edge sample for at most max_extra sec
	bool poseAt(double t, tPose2 &out, double max_extra) const{
		if(cnt == 0)
			return false;
		const tOdomSample &first = at(0);
		const tOdomSample &last = at(cnt - 1);
		if(t >= last.t){
			if(t - last.t > max_extra)
				return false;
			out = poseMul(last.pose, poseExp(last.vx, last.vy, last.w, t - last.t));
			return true;
		}
		if(t <= first.t){
			if(first.t - t > max_extra)
				return false;
			out = poseMul(first.pose, poseExp(first.vx, first.vy, first.w, t - first.t));
			return true;
		}
		size_t lo = 0;
		size_t hi = cnt - 1;
		while(hi - lo > 1){
			const size_t mid = (lo + hi) / 2;
			if(at(mid).t <= t)
				lo = mid;
			else
				hi = mid;
		}
		const tOdomSample &a = at(lo);
		const tOdomSample &b = at(hi);
		const double k = (t - a.t) / (b.t - a.t);
		out.x = a.pose.x + k * (b.pose.x - a.pose.x);
		out.y = a.pose.y + k * (b.pose.y - a.pose.y);
		out.th = a.pose.th + k * wrapAngle(b.pose.th - a.pose.th);
		return true;
	}

	// Body twist at time t, interpolated, edge samples outside
	bool twistAt(double t, double &vx, double &vy, double &w, double max_extra) const{
		if(cnt == 0)
			return false;
		const tOdomSample &first = at(0);
		const tOdomSample &last = at(cnt - 1);
		if(t - last.t > max_extra || first.t - t > max_extra)
			return false;
		if(t >= last.t || cnt == 1){
			vx = last.vx; vy = last.vy; w = last.w;
			return true;
		}
		if(t <= first.t){
			vx = first.vx; vy = first.vy; w = first.w;
			return true;
		}
		size_t lo = 0;
		size_t hi = cnt - 1;
		while(hi - lo > 1){
			const size_t mid = (lo + hi) / 2;
			if(at(mid).t <= t)
				lo = mid;
			else
				hi = mid;
		}
		const tOdomSample &a = at(lo);
		const tOdomSample &b = at(hi);
		const double k = (t - a.t) / (b.t - a.t);
		vx = a.vx + k * (b.vx - a.vx);
		vy = a.vy + k * (b.vy - a.vy);
		w = a.w + k * (b.w - a.w);
		return true;
	}

	private:

	std::vector<tOdomSample> buf;
	size_t head = 0;
	size_t cnt = 0;
};

}

#endif
