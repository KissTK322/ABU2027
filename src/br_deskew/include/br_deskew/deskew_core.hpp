#ifndef BR_DESKEW_DESKEW_CORE_HPP
#define BR_DESKEW_DESKEW_CORE_HPP

// BR lidar deskew math, no ROS
// Robot Club KMITL (RB27) BR team

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "br_deskew/odom_buffer.hpp"

#define DESKEW_BINS		600		// time slots per scan, 0.33 ms each at 5 Hz

namespace br{

// How the points sit in the cloud bytes, offset -1 = no such field
struct tCloudLayout{
	size_t step = 0;
	int ox = 0;
	int oy = 4;
	int oz = 8;
	int oring = -1;
	int ring_size = 2;
};

// Lidar frame -> output frame, rotation row by row
struct tMount{
	double r[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
	double t[3] = {0, 0, 0};
};

struct tDeskewCfg{
	double period = 0.2;	// s per revolution
	int packets = 600;		// packets per revolution
	int mode = 0;			// 0 interpolated odometry, 1 constant velocity
	double max_extra = 0.3;	// s, odometry extrapolation
	double min_span = 0.5;	// revolutions the points must cover
	double start_azimuth = 1000.0;	// rad of packet 0 in the lidar frame (atan2(y, -x)), 1000 = learn
};

enum{
	DESKEW_OK = 0,
	DESKEW_NO_ODOM = 1,		// no odometry for the scan, only the mount transform
	DESKEW_SHORT = 2		// too few points for the azimuth, only the mount transform
};

class Deskewer{

	public:

	Deskewer(size_t max_points = 16384);

	// in -> out (same size), every point goes to the output frame at t_end
	int run(
		const uint8_t *in, uint8_t *out, size_t n, const tCloudLayout &lay,
		double t_end, const OdomBuffer &odom, const tDeskewCfg &cfg, const tMount &mnt
	);

	// Time slot of each point of the last run (0 = scan end), -1 for nan points
	const std::vector<int16_t> &slots() const{
		return slot;
	}

	private:

	std::vector<float> phase;
	std::vector<int16_t> slot;
	std::vector<std::array<double, 12>> table;
	double learnPhi0 = 0.0;
	double learnDir = 0.0;
	bool haveLearn = false;
};

}

#endif
