// BR sim backend for the behavior tree (br_bt backend over SimWorld)
// Robot Club KMITL (RB27) BR team
#include "sim_backend.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>

#include "br_bt/context.hpp"
#include "br_bt/mech_ops.hpp"
#include "br_bt/register_nodes.hpp"

namespace brsim {

namespace {
double dist(const br::Pose2& a, const br::Pose2& b){ return std::hypot(a.x - b.x, a.y - b.y); }
constexpr double kReach = 1.2; // BR must be this close to the Transfer Area / pillar / a spot for the mechanism
} // namespace

SimBackend::SimBackend(const SimResources& res, SimWorld& sim, BtOptions opt) : res_(res), sim_(sim), opt_(opt){
	const std::string& z = res.scenario().start_zone;
	start_ = br_bt::StartInfo{true, res.scenario().team, uint8_t(z == "start_A" ? 0 : z == "L1_retry" ? 2 : 1), false, 1};
}

double SimBackend::poseZ(){ return res_.router->grid(sim_.truth().br.tier).z(); }

void SimBackend::advance(double dt){
	sim_.advance(dt);
	const OpStatus m = sim_.mechStatus();
	if(m != last_mech_){
		if(m == OpStatus::Failed && fake_fail_.empty()){
			const MechResult& r = sim_.mechResult();
			if(r.blocked) ++blocked_;
			else ++failures_;
			if(r.retry){
				++retries_;
				retry_press_at_ = sim_.now() + 1.0; // the operator re-places the BR in the retry zone and presses start
			}
		}
		last_mech_ = m;
	}
	if(retry_press_at_ >= 0 && sim_.now() >= retry_press_at_){
		retry_press_at_ = -1;
		start_.pressed = true;
		start_.zone = 2;
		start_.is_retry = true;
		++start_.seq;
	}
}

void SimBackend::startPath(const std::vector<br::Pose2>& wps, double est_time_s){
	if(wps.size() < 2) violations_.push_back("startPath with < 2 poses");
	else if(dist(wps.front(), sim_.brPose()) > 0.05) violations_.push_back("startPath: first pose is not the robot pose");
	MoveRequest r;
	r.target = wps.empty() ? sim_.brPose() : wps.back();
	r.tier_after = sim_.truth().br.tier;
	// The only inter-tier drive is the ramp (ground -> Transfer Area on L1), one drive leg.
	if(r.tier_after == br::Tier::Ground && dist(r.target, res_.spec.poi("transfer").pose) < 0.5) r.tier_after = br::Tier::L1;
	// The ramp down ends at the ground end of the drive connector (a tier event for the BT)
	if(r.tier_after == br::Tier::L1)
		for(const auto& c : res_.spec.connectors())
			if(c.kind == br::ConnectorSpec::Kind::Drive && c.from == br::Tier::Ground && c.to == br::Tier::L1 && !c.waypoints.empty() &&
					dist(r.target, c.waypoints.front()) < 0.5)
				r.tier_after = br::Tier::Ground;
	r.nominal_s = est_time_s;
	if(opt_.table_time){
		const double t = tableTime(r.target, r.tier_after);
		if(t >= 0) r.nominal_s = t;
	}
	sim_.startMove(r);
}

const br::PoiRef* SimBackend::nearestPoi(const br::Pose2& p, br::Tier tier) const {
	const br::PoiRef* best = nullptr;
	double bd = 1e9;
	for(const auto& q : res_.pois){
		if(q.tier != tier || !q.accessible) continue;
		const double d = dist(q.pose, p);
		if(d < bd){
			bd = d;
			best = &q;
		}
	}
	return best;
}

double SimBackend::tableTime(const br::Pose2& target, br::Tier tier_after) const {
	const br::PoiRef* from = nearestPoi(sim_.brPose(), sim_.truth().br.tier);
	const br::PoiRef* to = nearestPoi(target, tier_after);
	if(!from || !to) return -1.0;
	if(from->id == to->id) return 0.0;
	const br::PoiTimeTable& tb = res_.router->table();
	if(!tb.has(from->id) || !tb.has(to->id)) return -1.0;
	const double t = tb.time(from->id, to->id);
	return std::isfinite(t) ? t : -1.0;
}

const br::Spot* SimBackend::spotFor(const br_bt::MechGoal& g) const {
	const br::Pose2 p = sim_.brPose();
	const br::Spot* best = nullptr;
	double bd = 1e9;
	for(const auto& s : sim_.truth().spots){
		if(s.tier != g.tier || !s.accessible) continue;
		const double d = dist(s.centre, p);
		if(d < bd){
			bd = d;
			best = &s;
		}
	}
	return (best && bd <= kReach) ? best : nullptr;
}

void SimBackend::failNow(const std::string& why, bool violation){
	fake_fail_ = why;
	if(violation) violations_.push_back(why);
}

void SimBackend::startMech(const br_bt::MechGoal& g){
	namespace op = br_bt::mech_op;
	fake_fail_.clear();
	observed_.reset();
	spot_id_.clear();
	const br::Pose2 p = sim_.brPose();
	MechRequest r;
	r.timeout_s = g.timeout_s;
	switch(g.op){
		case op::PICK:
			r.op = MechOp::Pick;
			r.n_earth = g.n_earth;
			r.n_sky = g.n_sky;
			if(dist(p, res_.spec.poi("transfer").pose) > kReach) return failNow("PICK: not at the Transfer Area", true);
			break;
		case op::PLACE: {
			r.op = MechOp::Place;
			const br::Spot* s = spotFor(g);
			if(!s) return failNow("PLACE: no building spot within reach", true);
			if(s->height != g.layer){ // opponent (or flip) changed the spot since the BR last knew it
				++blocked_;
				fake_fail_ = "blocked: spot height " + std::to_string(s->height) + " != layer " + std::to_string(g.layer);
				observed_ = *s;
				return;
			}
			r.spot = s->id;
			spot_id_ = s->id;
			break;
		}
		case op::CLIMB_UP:
		case op::CLIMB_DOWN: {
			const bool up = g.op == op::CLIMB_UP;
			r.op = up ? MechOp::ClimbUp : MechOp::ClimbDown;
			const br::Tier from = sim_.truth().br.tier;
			const br::GridConnector* best = nullptr;
			double bd = 1e9;
			if(from != br::Tier::Ground)
				for(const auto& c : res_.router->grid(from).connectors()){
					if(c.kind != "mech" || c.action != (up ? "climb_up" : "climb_down") || c.from_cell.i < 0) continue;
					const double d = dist(c.from_pose, p);
					if(d < bd){
						bd = d;
						best = &c;
					}
				}
			if(!best || bd > 0.6) return failNow(std::string(up ? "CLIMB_UP" : "CLIMB_DOWN") + ": not at a climb station", true);
			r.set_pose = true;
			r.pose_after = best->to_pose;
			break;
		}
		case op::GRAB_MUSTIKA:
			r.op = MechOp::GetMustika;
			if(dist(p, res_.spec.poi("transfer").pose) > kReach) return failNow("GRAB_MUSTIKA: not at the Transfer Area", true);
			break;
		case op::ENSHRINE:
			r.op = MechOp::Enshrine;
			if(dist(p, res_.spec.poi("central_pillar").pose) > kReach) return failNow("ENSHRINE: not at the Central Pillar", true);
			break;
		case op::RELEASE_ALL: r.op = MechOp::Park; break;
		default: return failNow(std::string("unsupported mechanism op ") + op::name(g.op), true);
	}
	sim_.startMech(r);
	if(sim_.mechStatus() == OpStatus::Failed){  // rejected at once
		const std::string& d = sim_.mechResult().detail;
		if(d.rfind("illegal", 0) == 0) violations_.push_back(std::string(op::name(g.op)) + ": " + d);
		++failures_;
	}
	last_mech_ = sim_.mechStatus();
}

br_bt::MechResult SimBackend::mechResult(){
	br_bt::MechResult out;
	const br::BrState& b = sim_.truth().br;
	for(int i = 0; i < b.n_carry; ++i) out.carry_after.push_back(b.carry[size_t(i)]);
	if(!fake_fail_.empty()){
		out.success = false;
		out.detail = fake_fail_;
	}else{
		out.success = sim_.mechResult().success;
		out.detail = sim_.mechResult().detail;
		if(sim_.mechResult().blocked && !spot_id_.empty())
			if(const br::Spot* s = br::findSpot(sim_.truth(), spot_id_)) observed_ = *s;
	}
	out.observed_spot = observed_;
	return out;
}

br_bt::TransferObs SimBackend::transferObs(){
	const br::WorldState& t = sim_.truth();
	return br_bt::TransferObs{t.transfer.earth, t.transfer.sky, t.mustika == br::MustikaState::AtTransfer, sim_.now(), true};
}

void SimBackend::reinitLocalization(const br::Pose2& p, double z){
	br::WorldState& t = sim_.mutableTruth();
	t.br.pose = p;
	br::Tier best = br::Tier::Ground;
	double bd = 1e9;
	for(br::Tier tr : {br::Tier::Ground, br::Tier::L1, br::Tier::L2}){
		const double d = std::fabs(res_.router->grid(tr).z() - z);
		if(d < bd){
			bd = d;
			best = tr;
		}
	}
	t.br.tier = best;
	br::touch(t);
}

// ---- engine -----------------------------------------------------------------

namespace {
bool fileExists(const std::string& p){ return std::ifstream(p).good(); }
} // namespace

std::string defaultTreePath(){
	for(const char* dir : {BR_BT_SHARE_TREES, BR_BT_SRC_TREES}){
		const std::string p = std::string(dir) + "/br_main.xml";
		if(fileExists(p)) return p;
	}
	return "";
}

RunResult runBtEngine(const SimResources& res, uint64_t run_seed, bool want_timeline, BtEngineStats* stats, BtOptions opt){
	using clock = std::chrono::steady_clock;
	const Scenario& sc = res.scenario();
	SimWorld sim(res, run_seed);
	sim.enableLog(want_timeline);
	auto be = std::make_shared<SimBackend>(res, sim, opt);
	auto ctx = std::make_shared<br_bt::BrContext>(res.spec, res.gp, res.rs.tm, res.rs.planner, sc.rules, [&] {
			br_bt::BrParams bp;
			bp.block_min_height = opt.block_min_height;
			return bp;
		}());
	ctx->world.t_end = sc.duration_s;
	BT::BehaviorTreeFactory factory;
	br_bt::registerBrNodes(factory, be, ctx);
	const std::string tree_path = defaultTreePath();
	if(tree_path.empty()) throw std::runtime_error("cannot locate br_bt/trees/br_main.xml");
	BT::Tree tree = factory.createTreeFromFile(tree_path);

	constexpr double kDt = 0.05;
	BtEngineStats local;
	for(long it = 0; it < 200000 && !sim.over(); ++it){
		const size_t h0 = ctx->history.size();
		const auto c0 = clock::now();
		tree.tickExactlyOnce(); // tickOnce() would sleep(0) on a condition variable every tick (~200 us wall)
		const double dt = std::chrono::duration<double>(clock::now() - c0).count();
		++local.ticks;
		local.tick_s += dt;
		local.max_tick_s = std::max(local.max_tick_s, dt);
		if(ctx->history.size() != h0){
			++local.decisions;
			local.decision_tick_s += dt;
		}
		be->advance(kDt);
	}
	if(stats) *stats = local;

	RunResult rr;
	const auto& hist = ctx->history;
	double wait_idle = 0;
	rr.actions = static_cast<int>(hist.size());
	for(size_t i = 0; i < hist.size(); ++i){
		const double t_next = i + 1 < hist.size() ? hist[i + 1].t : sim.tEnd();
		if(hist[i].action.type == br::ActionType::Wait) wait_idle += std::max(0.0, t_next - hist[i].t);
		if(want_timeline)
			sim.log().push_back(TimelineRow{hist[i].t, "BR", br::actionTypeName(hist[i].action.type), hist[i].action.poi,
				                            t_next - hist[i].t, true, 0});
	}
	std::vector<std::string> v = ctx->violations;
	for(const auto& m : be->violations()) v.push_back(m);
	rr.violations = static_cast<int>(v.size());
	for(size_t i = 0; i < v.size() && i < 3; ++i) rr.violation_msgs.push_back(v[i]);
	rr.failures = be->failures();
	rr.retries = be->retries();
	rr.blocked = be->blocked();
	const br::ScoreBreakdown b = sim.breakdown();
	rr.score = b.total();
	rr.transfer = b.transfer;
	rr.earth = b.earth;
	rr.sky = b.sky;
	rr.mustika = b.mustika;
	rr.mandate = sim.truth().mandate_met;
	rr.mustika_done = sim.truth().mustika == br::MustikaState::Enshrined && rr.mandate;
	for(const auto& s : sim.truth().spots)
		if(br::isCompleteTower(s) && s.layer[2].team == sc.team) ++rr.sky_tops;
	for(const auto& s : sim.truth().spots)
		if(br::isMandateTower(s, sc.team, sc.rules)) (s.tier == br::Tier::L2 ? rr.towers_l2 : rr.towers_l1)++;
	rr.idle_s = sim.idleSeconds() + wait_idle;
	if(want_timeline){
		rr.timeline = std::move(sim.log());
		std::stable_sort(rr.timeline.begin(), rr.timeline.end(),
			[](const TimelineRow& x, const TimelineRow& y) { return x.t < y.t; });
	}
	return rr;
}
} // namespace brsim
