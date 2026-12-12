#ifndef BR_BT_TIER_GUARD_HPP
#define BR_BT_TIER_GUARD_HPP
// z sanity check of the believed tier (docs D5.4), only a flag, never a tier. No ROS

#include <cmath>

namespace br_bt {

class TierGuard {
	public:
	// dz = measured tier z minus the floor z of the believed tier (m)
	// The flag is set when |dz| stays above margin for more than window_s
	bool update(double dz, double now, double margin, double window_s){
		if(std::fabs(dz) <= margin){
			since_ = -1;
			suspect_ = false;
		}else{
			if(since_ < 0) since_ = now;
			if(now - since_ > window_s) suspect_ = true;
		}
		return suspect_;
	}
	// A tier event or a lost TF restarts the window
	void reset(){
		since_ = -1;
		suspect_ = false;
	}
	bool suspect() const { return suspect_; }

	private:
	double since_ = -1;
	bool suspect_ = false;
};
} // namespace br_bt

#endif
