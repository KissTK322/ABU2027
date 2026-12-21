#ifndef BR_DESKEW_SYNTH_SCAN_HPP
#define BR_DESKEW_SYNTH_SCAN_HPP

// Synthetic WLR-722Z scans in a rectangular room, like the E12 driver makes them
// Robot Club KMITL (RB27) BR team

#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>

#include "br_deskew/deskew_core.hpp"
#include "br_deskew/odom_buffer.hpp"

namespace synth{

struct tRoom{
	double xmin = -2.0;
	double xmax = 6.0;
	double ymin = -3.0;
	double ymax = 4.0;
};

// Constant body twist, pose_end is the pose at the scan end (t = 0)
struct tMotion{
	br::tPose2 pose_end;
	double vx = 0.0;
	double vy = 0.0;
	double w = 0.0;

	br::tPose2 at(double t) const{
		return br::poseMul(pose_end, br::poseExp(vx, vy, w, t));
	}
};

static const double kHoriz[16] = {
	-2.469, 1.499, -2.562, 1.59, -2.565, 1.677, -2.64, 1.664,
	-2.788, 1.629, -3.055, 1.496, -3.462, 1.32, -3.805, 1.251
};

struct tScanCfg{
	double az0 = 0.65;			// azimuth of the first packet (rad)
	double dir = 1.0;			// +1 azimuth grows with the packets
	int skip_first = 0;			// packets without points at the start
	int skip_last = 0;			// packets without points at the end
	int drop_rings = 0;			// rings above this are dropped (0 = keep all)
	double period = 0.2;
};

// Layout of the points: x y z intensity (float), ring (uint16), 4 bytes padding
inline br::tCloudLayout layout(){
	br::tCloudLayout l;
	l.step = 24;
	l.ox = 0;
	l.oy = 4;
	l.oz = 8;
	l.oring = 16;
	l.ring_size = 2;
	return l;
}

// First wall hit of a ray in the xy plane, the length along the unit direction
inline double hitRoom(const tRoom &r, double ox, double oy, double dx, double dy){
	double best = 1e9;
	// d is a unit vector, so the length is the xy distance divided by hlen
	if(dx > 1e-9){
		const double s = (r.xmax - ox) / dx;
		if(s > 0 && s < best) best = s;
	}else if(dx < -1e-9){
		const double s = (r.xmin - ox) / dx;
		if(s > 0 && s < best) best = s;
	}
	if(dy > 1e-9){
		const double s = (r.ymax - oy) / dy;
		if(s > 0 && s < best) best = s;
	}else if(dy < -1e-9){
		const double s = (r.ymin - oy) / dy;
		if(s > 0 && s < best) best = s;
	}
	return best;
}

// One scan as the driver gives it (lidar frame, packet order, no time)
inline std::vector<uint8_t> makeScan(
	const tRoom &room, const tMotion &mot, const br::tMount &mnt, const tScanCfg &cfg
){
	const int packets = 600;
	const double deg = M_PI / 180.0;
	std::vector<uint8_t> data;
	data.reserve(9600 * 24);
	for(int k = 0; k < packets; k++){
		if(k < cfg.skip_first || k >= packets - cfg.skip_last)
			continue;
		const double t = -cfg.period * (packets - 1 - k) / packets;
		const br::tPose2 p = mot.at(t);
		const double c = std::cos(p.th);
		const double s = std::sin(p.th);
		const double az = cfg.az0 + cfg.dir * k * 0.6 * deg;
		for(int ring = 0; ring < 16; ring++){
			if(cfg.drop_rings > 0 && ring >= cfg.drop_rings)
				continue;
			const double v = (-0.267 + ring * 2.7345) * deg;
			const double phi = az + kHoriz[ring] * deg;
			const double dl[3] = {-std::cos(phi) * std::cos(v), std::sin(phi) * std::cos(v), std::sin(v)};
			const double ol[3] = {-0.02067 * std::cos(az), 0.02067 * std::sin(az), 7.95e-3};
			double db[3], ob[3];
			for(int j = 0; j < 3; j++){
				db[j] = mnt.r[3 * j] * dl[0] + mnt.r[3 * j + 1] * dl[1] + mnt.r[3 * j + 2] * dl[2];
				ob[j] = mnt.r[3 * j] * ol[0] + mnt.r[3 * j + 1] * ol[1] + mnt.r[3 * j + 2] * ol[2] + mnt.t[j];
			}
			const double wox = p.x + c * ob[0] - s * ob[1];
			const double woy = p.y + s * ob[0] + c * ob[1];
			const double wdx = c * db[0] - s * db[1];
			const double wdy = s * db[0] + c * db[1];
			const double len = hitRoom(room, wox, woy, wdx, wdy);
			if(len > 30.0)
				continue;
			float pt[4] = {
				static_cast<float>(ol[0] + len * dl[0]),
				static_cast<float>(ol[1] + len * dl[1]),
				static_cast<float>(ol[2] + len * dl[2]),
				0.5f
			};
			uint8_t rec[24] = {0};
			std::memcpy(rec, pt, 16);
			const uint16_t r16 = static_cast<uint16_t>(ring);
			std::memcpy(rec + 16, &r16, 2);
			data.insert(data.end(), rec, rec + 24);
		}
	}
	return data;
}

// What the gz lidar gives: all rays cast at the scan end, 600 columns x 16 rows,
// row after row, azimuth -pi to pi, x forward, lidar frame = base rotated by the tilt
inline std::vector<uint8_t> makeGzScan(const tRoom &room, const br::tPose2 &p, double tilt){
	const double c = std::cos(p.th);
	const double s = std::sin(p.th);
	const double ct = std::cos(tilt);
	const double st = std::sin(tilt);
	std::vector<uint8_t> data;
	data.reserve(9600 * 16);
	for(int v = 0; v < 16; v++){
		const double el = -0.00466 + v * (0.70239 + 0.00466) / 15.0;
		for(int h = 0; h < 600; h++){
			const double az = -M_PI + h * 2.0 * M_PI / 599.0;
			const double dl[3] = {std::cos(el) * std::cos(az), std::cos(el) * std::sin(az), std::sin(el)};
			// base = Ry(tilt) lidar
			const double db[3] = {ct * dl[0] + st * dl[2], dl[1], -st * dl[0] + ct * dl[2]};
			const double wdx = c * db[0] - s * db[1];
			const double wdy = s * db[0] + c * db[1];
			const double len = hitRoom(room, p.x, p.y, wdx, wdy);
			float pt[4] = {
				static_cast<float>(len * dl[0]), static_cast<float>(len * dl[1]),
				static_cast<float>(len * dl[2]), 0.5f
			};
			uint8_t rec[16];
			std::memcpy(rec, pt, 16);
			data.insert(data.end(), rec, rec + 16);
		}
	}
	return data;
}

// Odometry samples of the motion, rate Hz, from t0 to t1 (scan end = 0)
inline void fillOdom(br::OdomBuffer &buf, const tMotion &mot, double t0, double t1, double rate, double t_abs){
	for(double t = t0; t <= t1 + 1e-9; t += 1.0 / rate){
		br::tOdomSample s;
		s.t = t_abs + t;
		s.pose = mot.at(t);
		s.vx = mot.vx;
		s.vy = mot.vy;
		s.w = mot.w;
		buf.add(s, 2.0);
	}
}

// Distance of a point (base frame at the scan end) to the nearest wall
inline double wallError(const tRoom &room, const tMotion &mot, double x, double y){
	const br::tPose2 &p = mot.pose_end;
	const double wx = p.x + std::cos(p.th) * x - std::sin(p.th) * y;
	const double wy = p.y + std::sin(p.th) * x + std::cos(p.th) * y;
	double e = std::fabs(wx - room.xmin);
	e = std::fmin(e, std::fabs(wx - room.xmax));
	e = std::fmin(e, std::fabs(wy - room.ymin));
	e = std::fmin(e, std::fabs(wy - room.ymax));
	return e;
}

// Largest wall error of the points of a cloud
inline double maxWallError(
	const tRoom &room, const tMotion &mot, const uint8_t *data, size_t n, size_t step
){
	double m = 0.0;
	for(size_t i = 0; i < n; i++){
		float x, y;
		std::memcpy(&x, data + i * step, 4);
		std::memcpy(&y, data + i * step + 4, 4);
		m = std::fmax(m, wallError(room, mot, x, y));
	}
	return m;
}

}

#endif
