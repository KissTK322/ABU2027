#ifndef BR_FAKE_HW_FAKE_ZONE_HPP
#define BR_FAKE_HW_FAKE_ZONE_HPP

#include <cmath>
#include <string>
#include <vector>

// Start zones written for Blue (zone 0 start_A, 1 start_B, 2 L1_retry)
struct tFakeZone{
	double x;
	double y;
	double yaw;
	int tier;
};

inline bool fake_isRed(const std::string& team){
	return team == "red";
}

// Red is the mirror image: (x, y, yaw) -> (-x, y, pi - yaw)
inline tFakeZone fake_zonePose(const std::string& team, int zone){
	static const tFakeZone blue[3] = {
		{4.35, -5.15, M_PI / 2.0, 0},
		{5.15, -5.15, M_PI / 2.0, 0},
		{1.85, 2.62, -M_PI / 2.0, 1}
	};
	tFakeZone z = blue[(zone < 0 || zone > 2) ? 1 : zone];
	if(fake_isRed(team)){
		z.x = -z.x;
		z.yaw = M_PI - z.yaw;
	}
	return z;
}

// Transfer Area box (Blue x 3..4, y -1.8..-0.8): ramp ends here, tier 1 from then on
inline std::vector<double> fake_transferBox(const std::string& team){
	if(fake_isRed(team))
		return {1.0, -4.0, -1.8, -3.0, -0.8};
	return {1.0, 3.0, -1.8, 4.0, -0.8};
}

#endif // BR_FAKE_HW_FAKE_ZONE_HPP
