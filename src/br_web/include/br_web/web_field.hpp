#ifndef BR_WEB_FIELD_HPP
#define BR_WEB_FIELD_HPP

// Static field data of the Match page: the three tier grids built once with br_core
// Robot Club KMITL (RB27) BR team

#include <string>

// br_core
#include "br_core/field_spec.hpp"
#include "br_core/grid.hpp"

class WebField{
	public:
		// configDir = br_core/config, team = "blue" | "red". Throws std::runtime_error on bad
		// files
		WebField(const std::string &configDir, const std::string &team);

		// JSON: {"tiers":[{tier,name,z,res,ox,oy,nx,ny,cells}],"pois":[...],"spots":[...]}
		// (plus "spot_size")
		const std::string &web_json() const;
		double web_tierZ(int tier) const;
		const br::Grid &web_grid(int tier) const;
		// Pose of a POI (start_A, start_B, L1_retry ...), false if unknown
		bool web_poiPose(const std::string &id, double &x, double &y, double &yaw) const;

	private:
		br::FieldSpec spec;
		br::GridParams params;
		br::Grid grids[3];
		std::string sJson;
};

#endif
