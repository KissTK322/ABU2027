// BR lidar deskew math, no ROS
// Robot Club KMITL (RB27) BR team

#include <cmath>
#include <cstring>

#include "br_deskew/deskew_core.hpp"

// Horizontal offset of each ring, same table as the E12 driver (wlr_ros2.cpp)
static const double f64HorizontalOffset[16] = {
	-2.469, 1.499, -2.562, 1.59, -2.565, 1.677, -2.64, 1.664,
	-2.788, 1.629, -3.055, 1.496, -3.462, 1.32, -3.805, 1.251
};

namespace br{

Deskewer::Deskewer(size_t max_points){
	phase.reserve(max_points);
	slot.reserve(max_points);
	table.resize(DESKEW_BINS + 1);
}

static void fillTable(
	std::array<double, 12> &m, const tMount &mnt, const tPose2 &rel
){
	const double c = std::cos(rel.th);
	const double s = std::sin(rel.th);
	for(int j = 0; j < 3; j++){
		m[j]     = c * mnt.r[j] - s * mnt.r[3 + j];
		m[4 + j] = s * mnt.r[j] + c * mnt.r[3 + j];
		m[8 + j] = mnt.r[6 + j];
	}
	m[3] = c * mnt.t[0] - s * mnt.t[1] + rel.x;
	m[7] = s * mnt.t[0] + c * mnt.t[1] + rel.y;
	m[11] = mnt.t[2];
}

int Deskewer::run(
	const uint8_t *in, uint8_t *out, size_t n, const tCloudLayout &lay,
	double t_end, const OdomBuffer &odom, const tDeskewCfg &cfg, const tMount &mnt
){
	if(n == 0)
		return DESKEW_OK;
	std::memcpy(out, in, n * lay.step);
	phase.resize(n);
	slot.resize(n);
	const double two_pi = 2.0 * M_PI;

	// 1. Azimuth of every point, and which way it turns along the cloud
	long first = -1;
	long last = -1;
	double prev = 0.0;
	double turn = 0.0;
	for(size_t i = 0; i < n; i++){
		float x, y, z;
		std::memcpy(&x, in + i * lay.step + lay.ox, sizeof(float));
		std::memcpy(&y, in + i * lay.step + lay.oy, sizeof(float));
		std::memcpy(&z, in + i * lay.step + lay.oz, sizeof(float));
		if(!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)){
			phase[i] = NAN;
			continue;
		}
		double phi = std::atan2(static_cast<double>(y), -static_cast<double>(x));
		if(lay.oring >= 0){
			unsigned ring = 0;
			if(lay.ring_size == 2){
				uint16_t r16;
				std::memcpy(&r16, in + i * lay.step + lay.oring, 2);
				ring = r16;
			}else{
				uint32_t r32;
				std::memcpy(&r32, in + i * lay.step + lay.oring, 4);
				ring = r32;
			}
			if(ring < 16)
				phi -= f64HorizontalOffset[ring] * (M_PI / 180.0);
		}
		phi = wrapAngle(phi);
		if(first < 0){
			first = static_cast<long>(i);
		}else{
			const double d = wrapAngle(phi - prev);
			if(std::fabs(d) < 0.5)
				turn += d;
		}
		prev = phi;
		last = static_cast<long>(i);
		phase[i] = static_cast<float>(phi);
	}
	const double dir = (turn >= 0.0) ? 1.0 : -1.0;

	// 2. Unwrap forward (small steps back are noise), the span is the part of the turn seen
	double span = 0.0;
	double phi_first = 0.0;
	double u_last = 0.0;
	if(first >= 0){
		phi_first = phase[first];
		double u = 0.0;
		double p = phi_first;
		for(long i = first; i <= last; i++){
			if(std::isnan(phase[i]))
				continue;
			double d = dir * wrapAngle(phase[i] - p);
			if(d < -0.35)
				d += two_pi;
			p = phase[i];
			u += d;
			phase[i] = static_cast<float>(u);
		}
		u_last = u;
		span = std::fabs(u) / two_pi;
	}
	const double full = static_cast<double>(cfg.packets - 1) / cfg.packets;
	// Part of the turn the packets do not cover is split to both ends
	const double gap = (span < full) ? (full - span) * 0.5 : 0.0;

	// 3. The azimuth of the first packet: set, or learned from a scan that covers a turn
	double phi0 = cfg.start_azimuth;
	bool known = (phi0 > -10.0 && phi0 < 10.0);
	if(!known && first >= 0 && span >= 0.9){
		learnPhi0 = wrapAngle(phi_first - dir * gap * two_pi);
		learnDir = dir;
		haveLearn = true;
	}
	if(!known && haveLearn && learnDir == dir){
		phi0 = learnPhi0;
		known = true;
	}

	// 4. One transform per time slot
	int status = DESKEW_OK;
	if(first < 0 || (!known && span < cfg.min_span))
		status = DESKEW_SHORT;
	tPose2 pe;
	double tvx = 0.0, tvy = 0.0, tw = 0.0;
	if(status == DESKEW_OK){
		bool ok = odom.poseAt(t_end, pe, cfg.max_extra);
		if(cfg.mode == 1)
			ok = ok && odom.twistAt(t_end, tvx, tvy, tw, cfg.max_extra);
		if(!ok)
			status = DESKEW_NO_ODOM;
	}
	if(status == DESKEW_OK){
		for(int b = 0; b <= DESKEW_BINS; b++){
			const double dt = -cfg.period * b / DESKEW_BINS;
			tPose2 rel;
			if(cfg.mode == 1){
				rel = poseExp(tvx, tvy, tw, dt);
			}else{
				tPose2 pt;
				if(!odom.poseAt(t_end + dt, pt, cfg.max_extra))
					pt = pe;
				rel = poseRel(pe, pt);
			}
			fillTable(table[b], mnt, rel);
		}
	}else{
		tPose2 id;
		fillTable(table[0], mnt, id);
	}

	// 5. Move the points, slot 0 = the last packet
	const double base = dir * wrapAngle(phi_first - phi0);
	for(size_t i = 0; i < n; i++){
		if(std::isnan(phase[i])){
			slot[i] = -1;
			continue;
		}
		int b = 0;
		if(status == DESKEW_OK){
			double f;
			if(known && span < 0.9){
				// Sparse scan: turn since the first packet, from the azimuth only
				double a = std::fmod(base + phase[i], two_pi);
				a = (a < 0.0) ? a + two_pi : a;
				// A little before the first packet is noise, not the end of the turn
				if(a > two_pi - 0.03)
					a = 0.0;
				f = full - a / two_pi;
			}else{
				f = (u_last - phase[i]) / two_pi + gap;
			}
			f = (f < 0.0) ? 0.0 : (f > full ? full : f);
			b = static_cast<int>(f * DESKEW_BINS + 0.5);
		}
		slot[i] = static_cast<int16_t>(b);
		const std::array<double, 12> &m = table[b];
		float xf, yf, zf;
		std::memcpy(&xf, in + i * lay.step + lay.ox, sizeof(float));
		std::memcpy(&yf, in + i * lay.step + lay.oy, sizeof(float));
		std::memcpy(&zf, in + i * lay.step + lay.oz, sizeof(float));
		const double x = xf;
		const double y = yf;
		const double z = zf;
		xf = static_cast<float>(m[0] * x + m[1] * y + m[2] * z + m[3]);
		yf = static_cast<float>(m[4] * x + m[5] * y + m[6] * z + m[7]);
		zf = static_cast<float>(m[8] * x + m[9] * y + m[10] * z + m[11]);
		std::memcpy(out + i * lay.step + lay.ox, &xf, sizeof(float));
		std::memcpy(out + i * lay.step + lay.oy, &yf, sizeof(float));
		std::memcpy(out + i * lay.step + lay.oz, &zf, sizeof(float));
	}
	return status;
}

}
