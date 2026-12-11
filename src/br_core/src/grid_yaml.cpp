// BR core grid YAML I/O, PGM export, GridParams loader (D3.3)
// Robot Club KMITL (RB27) BR team
#include <charconv>
#include <cmath>
#include <fstream>
#include <sstream>
#include <stdexcept>

#include <yaml-cpp/yaml.h>

#include "br_core/grid.hpp"

namespace br {

namespace {

[[noreturn]] void fail(const std::string& path, const std::string& msg){
	throw std::runtime_error("grid yaml: " + path + ": " + msg);
}

// Shortest decimal text that reads back as the same double (round trip is exact).
std::string num(double v){
	if(v == 0.0) return "0.0"; // also folds -0.0
	char buf[40];
	auto r = std::to_chars(buf, buf + sizeof buf, v);
	std::string s(buf, r.ptr);
	if(s.find_first_of(".eEn") == std::string::npos) s += ".0";
	return s;
}

std::string pose3(const Pose2& p){ return "[" + num(p.x) + ", " + num(p.y) + ", " + num(p.yaw) + "]"; }
std::string cell2(CellIdx c){ return "[" + std::to_string(c.i) + ", " + std::to_string(c.j) + "]"; }

const YAML::Node req(const YAML::Node& n, const std::string& path, const char* key){
	const YAML::Node c = n[key];
	if(!c.IsDefined() || c.IsNull()) fail(path + "." + key, "missing key");
	return c;
}

double asD(const YAML::Node& n, const std::string& path){
	try{
		return n.as<double>();
	}catch(const YAML::Exception&){
		fail(path, "expected a number");
	}
}
int asI(const YAML::Node& n, const std::string& path){
	try{
		return n.as<int>();
	}catch(const YAML::Exception&){
		fail(path, "expected an integer");
	}
}
std::string asS(const YAML::Node& n, const std::string& path){
	try{
		return n.as<std::string>();
	}catch(const YAML::Exception&){
		fail(path, "expected a string");
	}
}
Pose2 asPose(const YAML::Node& n, const std::string& path){
	if(!n.IsSequence() || n.size() != 3) fail(path, "expected [x, y, yaw]");
	return {asD(n[0], path + "[0]"), asD(n[1], path + "[1]"), asD(n[2], path + "[2]")};
}
CellIdx asCell(const YAML::Node& n, const std::string& path){
	if(!n.IsSequence() || n.size() != 2) fail(path, "expected [i, j]");
	return {asI(n[0], path + "[0]"), asI(n[1], path + "[1]")};
}
} // namespace

// -----------------------------------------------------------------------------
std::string gridToYaml(const Grid& g){
	std::ostringstream o;
	o << "grid:\n";
	o << "  version: 1\n";
	o << "  team: " << toString(g.team()) << "\n";
	o << "  tier: " << toString(g.tier()) << "\n";
	o << "  z: " << num(g.z()) << "\n";
	o << "  frame_id: map\n";
	o << "  resolution: " << num(g.resolution()) << "\n";
	o << "  origin: [" << num(g.origin().x) << ", " << num(g.origin().y) << "]\n";
	o << "  size: [" << g.nx() << ", " << g.ny() << "]\n";
	o << "  robot_radius: " << num(g.robotRadius()) << "\n";
	o << "  safety_margin: " << num(g.safetyMargin()) << "\n";
	o << "  spot_size: " << num(g.spotSize()) << "\n";
	o << "  field_spec_sha1: \"" << g.fieldSha1() << "\"\n";
	o << "  encoding: rows\n";
	o << "  rows:\n";
	for(const auto& r : g.baseRows()) o << "    - \"" << r << "\"\n";
	if(!g.blockedSpots().empty()){
		o << "  blocked_spots: [";
		for(size_t k = 0; k < g.blockedSpots().size(); ++k) o << (k ? ", " : "") << g.blockedSpots()[k];
		o << "]\n";
	}
	o << "  pois:\n";
	for(const auto& p : g.pois()){
		o << "    - {id: " << p.id << ", type: " << p.type << ", pose: " << pose3(p.pose) << ", cell: " << cell2(p.cell);
		if(p.shared) o << ", shared: true";
		if(!p.accessible) o << ", accessible: false";
		if(!p.approach.empty()){
			o << ",\n       approach: [";
			for(size_t k = 0; k < p.approach.size(); ++k){
				const auto& a = p.approach[k];
				o << (k ? ", " : "") << "{pose: " << pose3(a.pose) << ", cell: " << cell2(a.cell) << ", valid: " << (a.valid ? "true" : "false") << "}";
			}
			o << "]";
		}
		o << "}\n";
	}
	o << "  connectors:\n";
	for(const auto& c : g.connectors()){
		o << "    - {id: " << c.id << ", kind: " << c.kind;
		if(!c.action.empty()) o << ", action: " << c.action;
		o << ", from_cell: " << cell2(c.from_cell) << ", from_pose: " << pose3(c.from_pose) << ", to_tier: " << toString(c.to_tier)
		  << ", to_pose: " << pose3(c.to_pose) << ", cost_s: " << num(c.cost_s) << "}\n";
	}
	return o.str();
}

Grid gridFromYaml(const std::string& text){
	YAML::Node root;
	try{
		root = YAML::Load(text);
	}catch(const YAML::Exception& e){
		fail("<root>", e.what());
	}
	const YAML::Node n = root["grid"];
	if(!n.IsDefined() || !n.IsMap()) fail("grid", "missing top-level map");
	Grid::Parts p;
	try{
		p.team = parseTeam(asS(req(n, "grid", "team"), "grid.team"));
		p.tier = parseTier(asS(req(n, "grid", "tier"), "grid.tier"));
	}catch(const std::runtime_error& e){
		if(std::string(e.what()).rfind("grid yaml:", 0) == 0) throw;
		fail("grid", e.what());
	}
	p.z = asD(req(n, "grid", "z"), "grid.z");
	p.resolution = asD(req(n, "grid", "resolution"), "grid.resolution");
	const YAML::Node o = req(n, "grid", "origin");
	if(!o.IsSequence() || o.size() != 2) fail("grid.origin", "expected [x, y]");
	p.origin = {asD(o[0], "grid.origin[0]"), asD(o[1], "grid.origin[1]")};
	const YAML::Node sz = req(n, "grid", "size");
	if(!sz.IsSequence() || sz.size() != 2) fail("grid.size", "expected [nx, ny]");
	p.nx = asI(sz[0], "grid.size[0]");
	p.ny = asI(sz[1], "grid.size[1]");
	p.robot_radius = asD(req(n, "grid", "robot_radius"), "grid.robot_radius");
	p.safety_margin = asD(req(n, "grid", "safety_margin"), "grid.safety_margin");
	p.spot_size = n["spot_size"].IsDefined() ? asD(n["spot_size"], "grid.spot_size") : 0.5;
	p.field_spec_sha1 = n["field_spec_sha1"].IsDefined() ? asS(n["field_spec_sha1"], "grid.field_spec_sha1") : "";
	const YAML::Node rows = req(n, "grid", "rows");
	if(!rows.IsSequence()) fail("grid.rows", "expected a list of strings");
	for(size_t k = 0; k < rows.size(); ++k) p.rows.push_back(asS(rows[k], "grid.rows[" + std::to_string(k) + "]"));
	if(n["blocked_spots"].IsDefined())
		for(size_t k = 0; k < n["blocked_spots"].size(); ++k) p.blocked_spots.push_back(asS(n["blocked_spots"][k],
			"grid.blocked_spots[" + std::to_string(k) + "]"));
	if(n["pois"].IsDefined()){
		for(size_t k = 0; k < n["pois"].size(); ++k){
			const std::string pp = "grid.pois[" + std::to_string(k) + "]";
			const YAML::Node e = n["pois"][k];
			GridPoi gp;
			gp.id = asS(req(e, pp, "id"), pp + ".id");
			gp.type = asS(req(e, pp, "type"), pp + ".type");
			gp.pose = asPose(req(e, pp, "pose"), pp + ".pose");
			gp.cell = asCell(req(e, pp, "cell"), pp + ".cell");
			gp.shared = e["shared"].IsDefined() && e["shared"].as<bool>();
			gp.accessible = !e["accessible"].IsDefined() || e["accessible"].as<bool>();
			if(e["approach"].IsDefined())
				for(size_t m = 0; m < e["approach"].size(); ++m){
					const std::string ap = pp + ".approach[" + std::to_string(m) + "]";
					const YAML::Node a = e["approach"][m];
					GridApproach ga;
					ga.pose = asPose(req(a, ap, "pose"), ap + ".pose");
					ga.cell = asCell(req(a, ap, "cell"), ap + ".cell");
					ga.valid = !a["valid"].IsDefined() || a["valid"].as<bool>();
					gp.approach.push_back(ga);
				}
			p.pois.push_back(std::move(gp));
		}
	}
	if(n["connectors"].IsDefined()){
		for(size_t k = 0; k < n["connectors"].size(); ++k){
			const std::string cp = "grid.connectors[" + std::to_string(k) + "]";
			const YAML::Node e = n["connectors"][k];
			GridConnector gc;
			gc.id = asS(req(e, cp, "id"), cp + ".id");
			gc.kind = asS(req(e, cp, "kind"), cp + ".kind");
			gc.action = e["action"].IsDefined() ? asS(e["action"], cp + ".action") : "";
			gc.from_cell = asCell(req(e, cp, "from_cell"), cp + ".from_cell");
			gc.from_pose = asPose(req(e, cp, "from_pose"), cp + ".from_pose");
			try{
				gc.to_tier = parseTier(asS(req(e, cp, "to_tier"), cp + ".to_tier"));
			}catch(const std::runtime_error& ex){
				if(std::string(ex.what()).rfind("grid yaml:", 0) == 0) throw;
				fail(cp + ".to_tier", ex.what());
			}
			gc.to_pose = asPose(req(e, cp, "to_pose"), cp + ".to_pose");
			gc.cost_s = asD(req(e, cp, "cost_s"), cp + ".cost_s");
			p.connectors.push_back(std::move(gc));
		}
	}
	try{
		return Grid::fromParts(std::move(p));
	}catch(const std::runtime_error& e){
		fail("grid.rows", e.what());
	}
}

void saveGridYaml(const Grid& g, const std::string& path){
	std::ofstream f(path);
	if(!f) throw std::runtime_error("cannot write '" + path + "'");
	f << gridToYaml(g);
}

Grid loadGridYaml(const std::string& path){
	std::ifstream f(path);
	if(!f) throw std::runtime_error("cannot read grid yaml '" + path + "'");
	std::stringstream ss;
	ss << f.rdbuf();
	return gridFromYaml(ss.str());
}

void saveGridPgm(const Grid& g, const std::string& pgm_path){
	{
		std::ofstream f(pgm_path, std::ios::binary);
		if(!f) throw std::runtime_error("cannot write '" + pgm_path + "'");
		f << "P5\n" << g.nx() << " " << g.ny() << "\n255\n";
		for(int j = g.ny() - 1; j >= 0; --j) // image row 0 = highest y
			for(int i = 0; i < g.nx(); ++i) f.put(static_cast<char>(g.traversable(i, j) ? 254 : 0));
	}
	std::string yaml_path = pgm_path;
	const size_t dot = yaml_path.rfind('.');
	if(dot != std::string::npos && dot > yaml_path.rfind('/') + 1) yaml_path = yaml_path.substr(0, dot);
	yaml_path += ".yaml";
	std::string image = pgm_path;
	const size_t slash = image.rfind('/');
	if(slash != std::string::npos) image = image.substr(slash + 1);
	std::ofstream y(yaml_path);
	if(!y) throw std::runtime_error("cannot write '" + yaml_path + "'");
	y << "image: " << image << "\nresolution: " << num(g.resolution()) << "\norigin: [" << num(g.origin().x) << ", " << num(g.origin().y)
	  << ", 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n";
}

// -----------------------------------------------------------------------------
GridParams GridParams::load(const std::string& path){
	YAML::Node root;
	try{
		root = YAML::LoadFile(path);
	}catch(const YAML::Exception& e){
		throw std::runtime_error("grid params '" + path + "': " + e.what());
	}
	const YAML::Node n = root["grid_params"];
	if(!n.IsDefined() || !n.IsMap()) throw std::runtime_error("grid params '" + path + "': missing key grid_params");
	GridParams p = GridParams::defaults();
	auto getd = [&](const char* key, double& out) {
					if(!n[key].IsDefined()) return;
					try{
						out = n[key].as<double>();
					}catch(const YAML::Exception&){
						throw std::runtime_error(std::string("grid params: grid_params.") + key + ": expected a number");
					}
				};
	getd("resolution", p.resolution);
	getd("robot_radius", p.robot_radius);
	getd("safety_margin", p.safety_margin);
	if(p.resolution <= 0.0) throw std::runtime_error("grid params: grid_params.resolution: must be > 0");
	if(n["tiers"].IsDefined()){
		const char* names[3] = {"ground", "L1", "L2"};
		for(int t = 0; t < 3; ++t){
			const YAML::Node e = n["tiers"][names[t]];
			if(!e.IsDefined()) continue;
			const std::string path_ = std::string("grid_params.tiers.") + names[t];
			if(!e["origin"].IsDefined() || e["origin"].size() != 2) throw std::runtime_error("grid params: " + path_ + ".origin: expected [x, y]");
			if(!e["size"].IsDefined() || e["size"].size() != 2) throw std::runtime_error("grid params: " + path_ + ".size: expected [nx, ny]");
			p.tiers[static_cast<size_t>(t)] = {{e["origin"][0].as<double>(), e["origin"][1].as<double>()}, e["size"][0].as<int>(),
				e["size"][1].as<int>()};
		}
	}
	return p;
}
} // namespace br
