// BR core field spec loader
// Robot Club KMITL (RB27) BR team
#include "br_core/field_spec.hpp"

#include <yaml-cpp/yaml.h>

#include <cstdint>
#include <fstream>
#include <sstream>
#include <stdexcept>

namespace br {

// -----------------------------------------------------------------------------
// SHA-1
// -----------------------------------------------------------------------------
std::string sha1Hex(const std::string& data){
	uint32_t h[5] = {0x67452301u, 0xEFCDAB89u, 0x98BADCFEu, 0x10325476u, 0xC3D2E1F0u};
	std::string msg = data;
	const uint64_t bit_len = static_cast<uint64_t>(data.size()) * 8u;
	msg.push_back(static_cast<char>(0x80));
	while(msg.size() % 64 != 56) msg.push_back('\0');
	for(int i = 7; i >= 0; --i) msg.push_back(static_cast<char>((bit_len >> (8 * i)) & 0xFF));

	auto rol = [](uint32_t v, int s) { return (v << s) | (v >> (32 - s)); };
	for(size_t off = 0; off < msg.size(); off += 64){
		uint32_t w[80];
		for(int i = 0; i < 16; ++i){
			w[i] = (static_cast<uint32_t>(static_cast<uint8_t>(msg[off + 4 * i])) << 24) |
			       (static_cast<uint32_t>(static_cast<uint8_t>(msg[off + 4 * i + 1])) << 16) |
			       (static_cast<uint32_t>(static_cast<uint8_t>(msg[off + 4 * i + 2])) << 8) |
			       static_cast<uint32_t>(static_cast<uint8_t>(msg[off + 4 * i + 3]));
		}
		for(int i = 16; i < 80; ++i) w[i] = rol(w[i - 3] ^ w[i - 8] ^ w[i - 14] ^ w[i - 16], 1);
		uint32_t a = h[0], b = h[1], c = h[2], d = h[3], e = h[4];
		for(int i = 0; i < 80; ++i){
			uint32_t f, k;
			if(i < 20){
				f = (b & c) | (~b & d);
				k = 0x5A827999u;
			}else if(i < 40){
				f = b ^ c ^ d;
				k = 0x6ED9EBA1u;
			}else if(i < 60){
				f = (b & c) | (b & d) | (c & d);
				k = 0x8F1BBCDCu;
			}else{
				f = b ^ c ^ d;
				k = 0xCA62C1D6u;
			}
			const uint32_t tmp = rol(a, 5) + f + e + k + w[i];
			e = d;
			d = c;
			c = rol(b, 30);
			b = a;
			a = tmp;
		}
		h[0] += a;
		h[1] += b;
		h[2] += c;
		h[3] += d;
		h[4] += e;
	}
	static const char* hex = "0123456789abcdef";
	std::string out;
	for(uint32_t v : h)
		for(int i = 7; i >= 0; --i) out.push_back(hex[(v >> (4 * i)) & 0xF]);
	return out;
}

// -----------------------------------------------------------------------------
// YAML helpers. Every error carries the key path.
// -----------------------------------------------------------------------------
namespace {

[[noreturn]] void fail(const std::string& path, const std::string& what){
	throw std::runtime_error("field spec: " + path + ": " + what);
}

std::string child(const std::string& path, const std::string& key){ return path + "." + key; }
std::string idx(const std::string& path, size_t i){ return path + "[" + std::to_string(i) + "]"; }

YAML::Node req(const YAML::Node& n, const std::string& path, const std::string& key){
	if(!n.IsMap()) fail(path, "expected a map");
	YAML::Node v = n[key];
	if(!v.IsDefined() || v.IsNull()) fail(child(path, key), "missing required key '" + key + "'");
	return v;
}

double asDouble(const YAML::Node& n, const std::string& path){
	try{
		return n.as<double>();
	}catch(const YAML::Exception&){
		fail(path, "expected a number");
	}
}

std::string asString(const YAML::Node& n, const std::string& path){
	if(!n.IsScalar()) fail(path, "expected a string");
	return n.as<std::string>();
}

bool asBool(const YAML::Node& n, const std::string& path){
	try{
		return n.as<bool>();
	}catch(const YAML::Exception&){
		fail(path, "expected true or false");
	}
}

Tier asTier(const YAML::Node& n, const std::string& path){
	try{
		return parseTier(asString(n, path));
	}catch(const std::runtime_error& e){
		if(std::string(e.what()).rfind("field spec:", 0) == 0) throw;
		fail(path, e.what());
	}
}

Vec2 asVec2(const YAML::Node& n, const std::string& path){
	if(!n.IsSequence() || n.size() != 2) fail(path, "expected [x, y]");
	return {asDouble(n[0], idx(path, 0)), asDouble(n[1], idx(path, 1))};
}

Pose2 asPose(const YAML::Node& n, const std::string& path){
	if(!n.IsSequence() || n.size() != 3) fail(path, "expected [x, y, yaw]");
	return {asDouble(n[0], idx(path, 0)), asDouble(n[1], idx(path, 1)), asDouble(n[2], idx(path, 2))};
}

Provenance readProv(const YAML::Node& n){
	Provenance p;
	if(n["src"].IsDefined() && n["src"].IsScalar()) p.src = n["src"].as<std::string>();
	if(n["verified"].IsDefined()){
		try{
			p.verified = n["verified"].as<bool>();
		}catch(const YAML::Exception&){
			p.verified = false;
		}
	}
	return p;
}

Shape parseShape(const YAML::Node& n, const std::string& path){
	const std::string type = asString(req(n, path, "type"), child(path, "type"));
	if(type == "rect"){
		return Shape::rect(asVec2(req(n, path, "min"), child(path, "min")),
			asVec2(req(n, path, "max"), child(path, "max")));
	}
	if(type == "circle"){
		return Shape::circle(asVec2(req(n, path, "c"), child(path, "c")),
			asDouble(req(n, path, "r"), child(path, "r")));
	}
	if(type == "segment"){
		return Shape::segment(asVec2(req(n, path, "a"), child(path, "a")),
			asVec2(req(n, path, "b"), child(path, "b")),
			asDouble(req(n, path, "w"), child(path, "w")));
	}
	if(type == "union"){
		const YAML::Node parts = req(n, path, "parts");
		if(!parts.IsSequence()) fail(child(path, "parts"), "expected a list");
		std::vector<Shape> v;
		for(size_t i = 0; i < parts.size(); ++i) v.push_back(parseShape(parts[i], idx(child(path, "parts"), i)));
		return Shape::unionOf(std::move(v));
	}
	fail(child(path, "type"), "unknown shape type '" + type + "' (rect, circle, segment, union)");
}

Pose2 mirrorPose(const Pose2& p){ return {-p.x, p.y, wrapAngle(kPi - p.yaw)}; }

std::vector<Pose2> poseList(const YAML::Node& n, const std::string& path){
	std::vector<Pose2> out;
	if(!n.IsDefined() || n.IsNull()) return out;
	if(!n.IsSequence()) fail(path, "expected a list of [x, y, yaw]");
	for(size_t i = 0; i < n.size(); ++i) out.push_back(asPose(n[i], idx(path, i)));
	return out;
}

std::vector<Tier> tierList(const YAML::Node& n, const std::string& path){
	std::vector<Tier> out;
	if(!n.IsDefined() || n.IsNull()) return out;
	if(!n.IsSequence()) fail(path, "expected a list of tiers");
	for(size_t i = 0; i < n.size(); ++i) out.push_back(asTier(n[i], idx(path, i)));
	return out;
}
} // namespace

// -----------------------------------------------------------------------------
// FieldSpec
// -----------------------------------------------------------------------------
FieldSpec FieldSpec::load(const std::string& path, Team team){
	std::ifstream in(path, std::ios::binary);
	if(!in) throw std::runtime_error("field spec: cannot open '" + path + "'");
	std::stringstream ss;
	ss << in.rdbuf();
	const std::string bytes = ss.str();

	YAML::Node doc;
	try{
		doc = YAML::Load(bytes);
	}catch(const YAML::Exception& e){
		throw std::runtime_error("field spec: YAML parse error in '" + path + "': " + e.msg);
	}

	FieldSpec fs;
	fs.team_ = team;
	fs.sha1_ = sha1Hex(bytes);
	const bool mirror = (team == Team::Red);

	const std::string root_path = "field_spec";
	if(!doc.IsMap() || !doc["field_spec"].IsDefined()) fail(root_path, "missing required key 'field_spec'");
	const YAML::Node root = doc["field_spec"];

	fs.frame_id_ = root["frame_id"].IsDefined() ? asString(root["frame_id"], "field_spec.frame_id") : "map";

	// tiers ----------------------------------------------------------------------
	const std::string tiers_path = child(root_path, "tiers");
	const YAML::Node tiers = req(root, root_path, "tiers");
	fs.tiers_.resize(3);
	for(Tier t : {Tier::Ground, Tier::L1, Tier::L2}){
		const std::string tp = child(tiers_path, toString(t));
		const YAML::Node n = req(tiers, tiers_path, toString(t));
		TierSpec ts;
		ts.tier = t;
		ts.z = asDouble(req(n, tp, "z"), child(tp, "z"));
		ts.region = parseShape(req(n, tp, "region"), child(tp, "region"));
		if(mirror) ts.region = mirrorShape(ts.region);
		ts.prov = readProv(n);
		fs.tiers_[static_cast<size_t>(t)] = ts;
	}

	// areas (map id -> entry) ----------------------------------------------------
	const std::string areas_path = child(root_path, "areas");
	const YAML::Node areas = req(root, root_path, "areas");
	if(!areas.IsMap()) fail(areas_path, "expected a map of area id -> entry");
	for(auto it = areas.begin(); it != areas.end(); ++it){
		const std::string id = it->first.as<std::string>();
		const std::string ap = child(areas_path, id);
		const YAML::Node n = it->second;
		AreaSpec a;
		a.id = id;
		a.tier = asTier(req(n, ap, "tier"), child(ap, "tier"));
		a.shape = parseShape(n, ap);
		a.shared = n["shared"].IsDefined() ? asBool(n["shared"], child(ap, "shared")) : false;
		a.no_turn = n["no_turn"].IsDefined() ? asBool(n["no_turn"], child(ap, "no_turn")) : false;
		a.prov = readProv(n);
		if(mirror) a.shape = mirrorShape(a.shape);
		fs.areas_.push_back(std::move(a));
	}

	// obstacles ------------------------------------------------------------------
	const std::string obs_path = child(root_path, "obstacles");
	const YAML::Node obs = req(root, root_path, "obstacles");
	if(!obs.IsSequence()) fail(obs_path, "expected a list");
	for(size_t i = 0; i < obs.size(); ++i){
		const std::string op = idx(obs_path, i);
		const YAML::Node n = obs[i];
		ObstacleSpec o;
		o.id = asString(req(n, op, "id"), child(op, "id"));
		o.tier = asTier(req(n, op, "tier"), child(op, "tier"));
		o.shape = parseShape(n, op);
		o.h = n["h"].IsDefined() ? asDouble(n["h"], child(op, "h")) : 0.0;
		o.note = n["note"].IsDefined() ? asString(n["note"], child(op, "note")) : "";
		o.prov = readProv(n);
		if(mirror) o.shape = mirrorShape(o.shape);
		fs.obstacles_.push_back(std::move(o));
	}

	// pois -----------------------------------------------------------------------
	const std::string pois_path = child(root_path, "pois");
	const YAML::Node pois = req(root, root_path, "pois");
	if(!pois.IsSequence()) fail(pois_path, "expected a list");
	for(size_t i = 0; i < pois.size(); ++i){
		const std::string pp = idx(pois_path, i);
		const YAML::Node n = pois[i];
		PoiSpec p;
		p.id = asString(req(n, pp, "id"), child(pp, "id"));
		for(const auto& other : fs.pois_)
			if(other.id == p.id) fail(child(pp, "id"), "duplicate POI id '" + p.id + "'");
		p.type = asString(req(n, pp, "type"), child(pp, "type"));
		p.tier = asTier(req(n, pp, "tier"), child(pp, "tier"));
		p.pose = asPose(req(n, pp, "pose"), child(pp, "pose"));
		p.shared = n["shared"].IsDefined() ? asBool(n["shared"], child(pp, "shared")) : false;
		p.accessible = n["accessible"].IsDefined() ? asBool(n["accessible"], child(pp, "accessible")) : true;
		p.approach = poseList(n["approach"], child(pp, "approach"));
		// Approach poses are mechanism-dependent placeholders unless the entry says otherwise.
		p.approach_verified = n["approach_verified"].IsDefined() ? n["approach_verified"].as<bool>() : p.approach.empty();
		p.place_from = tierList(n["place_from"], child(pp, "place_from"));
		p.earth_from = tierList(n["earth_from"], child(pp, "earth_from"));
		p.prov = readProv(n);
		if(mirror){
			p.pose = mirrorPose(p.pose);
			for(auto& a : p.approach) a = mirrorPose(a);
		}
		fs.pois_.push_back(std::move(p));
	}

	// connectors -----------------------------------------------------------------
	const std::string con_path = child(root_path, "connectors");
	const YAML::Node cons = req(root, root_path, "connectors");
	if(!cons.IsSequence()) fail(con_path, "expected a list");
	for(size_t i = 0; i < cons.size(); ++i){
		const std::string cp = idx(con_path, i);
		const YAML::Node n = cons[i];
		ConnectorSpec c;
		c.id = asString(req(n, cp, "id"), child(cp, "id"));
		const std::string kind = asString(req(n, cp, "kind"), child(cp, "kind"));
		if(kind == "drive") c.kind = ConnectorSpec::Kind::Drive;
		else if(kind == "mech") c.kind = ConnectorSpec::Kind::Mech;
		else fail(child(cp, "kind"), "unknown connector kind '" + kind + "' (drive, mech)");
		c.from = asTier(req(n, cp, "from"), child(cp, "from"));
		c.to = asTier(req(n, cp, "to"), child(cp, "to"));
		if(c.kind == ConnectorSpec::Kind::Drive){
			c.waypoints = poseList(req(n, cp, "waypoints"), child(cp, "waypoints"));
			if(c.waypoints.size() < 2) fail(child(cp, "waypoints"), "a drive connector needs >= 2 waypoints");
		}else{
			c.action = asString(req(n, cp, "action"), child(cp, "action"));
			c.cost_s = asDouble(req(n, cp, "cost_s"), child(cp, "cost_s"));
			if(n["generator"].IsDefined()){
				c.generator = asString(n["generator"], child(cp, "generator"));
				c.station_offset = asDouble(req(n, cp, "station_offset"), child(cp, "station_offset"));
				if(n["station_spacing"].IsDefined())
					c.station_spacing = asDouble(n["station_spacing"], child(cp, "station_spacing"));
			}else{
				c.from_pose = asPose(req(n, cp, "from_pose"), child(cp, "from_pose"));
				c.to_pose = asPose(req(n, cp, "to_pose"), child(cp, "to_pose"));
				c.has_from_pose = c.has_to_pose = true;
			}
		}
		if(n["hold_yaw"].IsDefined()) c.hold_yaw = asBool(n["hold_yaw"], child(cp, "hold_yaw"));
		if(n["cost_s"].IsDefined() && c.kind == ConnectorSpec::Kind::Drive)
			c.cost_s = asDouble(n["cost_s"], child(cp, "cost_s"));
		c.prov = readProv(n);
		if(mirror){
			for(auto& w : c.waypoints) w = mirrorPose(w);
			if(c.has_from_pose) c.from_pose = mirrorPose(c.from_pose);
			if(c.has_to_pose) c.to_pose = mirrorPose(c.to_pose);
		}
		fs.connectors_.push_back(std::move(c));
	}

	// constants (optional) -------------------------------------------------------
	const YAML::Node consts = root["constants"];
	if(consts.IsDefined() && !consts.IsNull()){
		const std::string kp = child(root_path, "constants");
		if(!consts.IsMap()) fail(kp, "expected a map");
		for(auto it = consts.begin(); it != consts.end(); ++it){
			const std::string name = it->first.as<std::string>();
			const std::string cp = child(kp, name);
			ConstantSpec c;
			c.value = asDouble(req(it->second, cp, "value"), child(cp, "value"));
			c.prov = readProv(it->second);
			fs.constants_[name] = c;
		}
	}
	return fs;
}

std::vector<AreaSpec> FieldSpec::areasFor(Tier t) const {
	std::vector<AreaSpec> out;
	for(const auto& a : areas_)
		if(a.tier == t && !a.no_turn) out.push_back(a);
	return out;
}

std::vector<ObstacleSpec> FieldSpec::obstaclesFor(Tier t) const {
	std::vector<ObstacleSpec> out;
	for(const auto& o : obstacles_)
		if(o.tier == t) out.push_back(o);
	return out;
}

const PoiSpec* FieldSpec::findPoi(const std::string& id) const {
	for(const auto& p : pois_)
		if(p.id == id) return &p;
	return nullptr;
}

const PoiSpec& FieldSpec::poi(const std::string& id) const {
	const PoiSpec* p = findPoi(id);
	if(!p) throw std::out_of_range("field spec: unknown POI '" + id + "'");
	return *p;
}

std::vector<PoiSpec> FieldSpec::pois(Tier t) const {
	std::vector<PoiSpec> out;
	for(const auto& p : pois_)
		if(p.tier == t) out.push_back(p);
	return out;
}

double FieldSpec::constant(const std::string& name) const {
	auto it = constants_.find(name);
	if(it == constants_.end()) throw std::out_of_range("field spec: unknown constant '" + name + "'");
	return it->second.value;
}

std::vector<std::string> FieldSpec::unverifiedItems() const {
	std::vector<std::string> out;
	auto add = [&out](const char* kind, const std::string& id, const Provenance& p) {
				   if(!p.verified) out.push_back(std::string(kind) + ":" + id + " (" + (p.src.empty() ? "?" : p.src) + ")");
			   };
	for(const auto& t : tiers_) add("tier", toString(t.tier), t.prov);
	for(const auto& a : areas_) add("area", a.id, a.prov);
	for(const auto& o : obstacles_) add("obstacle", o.id, o.prov);
	for(const auto& p : pois_){
		add("poi", p.id, p.prov);
		if(!p.approach_verified) out.push_back("poi:" + p.id + ".approach (mechanism-dependent)");
	}
	for(const auto& c : connectors_) add("connector", c.id, c.prov);
	for(const auto& kv : constants_) add("constant", kv.first, kv.second.prov);
	return out;
}
} // namespace br
