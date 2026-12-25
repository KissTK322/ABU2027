// BR sim world, virtual clock and BR primitives
// Robot Club KMITL (RB27) BR team
#include "sim_world.hpp"

#include <algorithm>
#include <cmath>
#include <sstream>

namespace brsim {

using br::BlockType;

const char* mechOpName(MechOp op){
	switch(op){
		case MechOp::Pick: return "Pick";
		case MechOp::Place: return "Place";
		case MechOp::ClimbUp: return "ClimbUp";
		case MechOp::ClimbDown: return "ClimbDown";
		case MechOp::GetMustika: return "GetMustika";
		case MechOp::Enshrine: return "Enshrine";
		case MechOp::Park: return "Park";
	}
	return "?";
}

namespace {
constexpr double kEps = 1e-9;
}

namespace {
TrCfg trCfg(const SimResources& res){
	TrCfg c = res.scenario().tr;
	c.fetch_mustika = res.scenario().rules.l2Allowed(); // L1: the Mustika stays on its pillar
	return c;
}
} // namespace

SimWorld::SimWorld(const SimResources& res, uint64_t seed)
	: res_(res),
	truth_(br::makeInitialWorld(res.spec, res.scenario().team)),
	noise_rng_(splitmix64(seed + 1)),
	fail_rng_(splitmix64(seed + 2)),
	tr_(trCfg(res), res.timings, res.scenario().noise.sigma_tr * res.scenario().noise.scale,
	    splitmix64(seed + 3)),
	opp_(res.scenario().opp, res.scenario().team, splitmix64(seed + 4)){
	truth_.t_end = res.scenario().duration_s;
	truth_.br.pose = res.spec.poi(res.scenario().start_zone).pose;
	truth_.br.tier = res.spec.poi(res.scenario().start_zone).tier;
	tr_.poll(truth_, 0.0, BrRequest{});
}

double SimWorld::sigmaFor(MechOp op) const {
	const NoiseCfg& n = res_.scenario().noise;
	double s = 0;
	switch(op){
		case MechOp::Pick: s = n.sigma_pick; break;
		case MechOp::Place: s = n.sigma_place; break;
		case MechOp::ClimbUp:
		case MechOp::ClimbDown: s = n.sigma_climb; break;
		case MechOp::GetMustika:
		case MechOp::Enshrine: s = n.sigma_mustika; break;
		case MechOp::Park: s = 0; break;
	}
	return s * n.scale;
}

double SimWorld::failProb(MechOp op, BlockType layer_block) const {
	const NoiseCfg& n = res_.scenario().noise;
	if(!n.failures) return 0.0;
	const br::ActionTimings& t = res_.timings;
	double p = 0;
	switch(op){
		case MechOp::Pick: p = t.p_fail_pick; break;
		case MechOp::Place: p = layer_block == BlockType::Sky ? t.p_fail_place_s : t.p_fail_place_e; break;
		case MechOp::ClimbUp:
		case MechOp::ClimbDown: p = t.p_fail_climb; break;
		case MechOp::GetMustika: p = n.p_fail_mustika; break;
		default: p = 0; break;
	}
	return p * n.scale;
}

double SimWorld::handlingNominal(const MechRequest& r) const {
	const br::ActionTimings& t = res_.timings;
	switch(r.op){
		case MechOp::Pick: return (r.n_earth + r.n_sky) >= 2 ? t.pick2_s : t.pick1_s;
		case MechOp::Place: {
			const br::Spot* s = br::findSpot(truth_, r.spot);
			if(!s) return t.place_e0_s;
			double d = s->height == 0 ? t.place_e0_s : s->height == 1 ? t.place_e1_s : t.place_s_s;
			if(s->tier == br::Tier::L2) d += t.place_l2_extra_s;
			return d;
		}
		case MechOp::ClimbUp: return t.climb_up_s;
		case MechOp::ClimbDown: return t.climb_down_s;
		case MechOp::GetMustika: return t.mustika_handover_s;
		case MechOp::Enshrine: return t.mustika_enshrine_s;
		case MechOp::Park: return t.park_s;
	}
	return 0.0;
}

br::Action SimWorld::toAction(const MechRequest& r) const {
	br::Action a;
	switch(r.op){
		case MechOp::Pick:
			a.type = br::ActionType::GoPick;
			a.poi = "transfer";
			a.n_earth = static_cast<uint8_t>(r.n_earth);
			a.n_sky = static_cast<uint8_t>(r.n_sky);
			break;
		case MechOp::Place: a.type = br::ActionType::Place; a.poi = r.spot; break;
		case MechOp::ClimbUp: a.type = br::ActionType::ClimbUp; break;
		case MechOp::ClimbDown: a.type = br::ActionType::ClimbDown; break;
		case MechOp::GetMustika: a.type = br::ActionType::GetMustika; break;
		case MechOp::Enshrine: a.type = br::ActionType::Enshrine; a.poi = "central_pillar"; break;
		case MechOp::Park: a.type = br::ActionType::Park; break;
	}
	return a;
}

void SimWorld::addLog(const char* actor, const std::string& action, const std::string& poi, double dur, bool ok){
	if(!log_on_) return;
	log_.push_back(TimelineRow{truth_.t, actor, action, poi, dur, ok, score()});
}

BrRequest SimWorld::brRequest() const {
	BrRequest q;
	if(mech_.status == OpStatus::Running && mech_.phase == Mech::Phase::Waiting && mech_.req.op == MechOp::Pick){
		q.earth = std::max(0, mech_.req.n_earth - int(truth_.transfer.earth));
		q.sky = std::max(0, mech_.req.n_sky - int(truth_.transfer.sky));
	}
	return q;
}

bool SimWorld::supplyReady() const {
	switch(mech_.req.op){
		case MechOp::Pick: return truth_.transfer.earth >= mech_.req.n_earth && truth_.transfer.sky >= mech_.req.n_sky;
		case MechOp::GetMustika: return truth_.mustika == br::MustikaState::AtTransfer;
		default: return true;
	}
}

// ---- primitives -------------------------------------------------------------

double SimWorld::moveProgress() const {
	if(move_.status != OpStatus::Running || move_.t1 <= move_.t0) return 1.0;
	return std::clamp((truth_.t - move_.t0) / (move_.t1 - move_.t0), 0.0, 1.0);
}

br::Pose2 SimWorld::brPose() const {
	if(move_.status != OpStatus::Running) return truth_.br.pose;
	const double f = moveProgress();
	br::Pose2 p;
	p.x = move_.from.x + f * (move_.req.target.x - move_.from.x);
	p.y = move_.from.y + f * (move_.req.target.y - move_.from.y);
	p.yaw = move_.from.yaw + f * br::wrapAngle(move_.req.target.yaw - move_.from.yaw);
	return p;
}

void SimWorld::startMove(const MoveRequest& r){
	move_ = Move{};
	move_.req = r;
	move_.from = truth_.br.pose;
	move_.t0 = truth_.t;
	const double f = noise_rng_.lognormal(res_.scenario().noise.sigma_travel * res_.scenario().noise.scale);
	move_.t1 = truth_.t + std::max(0.0, r.nominal_s) * f;
	move_.status = OpStatus::Running;
	if(r.nominal_s <= 0.0){
		truth_.br.pose = r.target;
		truth_.br.tier = r.tier_after;
		if(r.tier_after != br::Tier::Ground) truth_.br.entered_L1_once = true;
		br::touch(truth_);
		move_.status = OpStatus::Succeeded;
	}
}

void SimWorld::cancelMove(){
	if(move_.status == OpStatus::Running) truth_.br.pose = brPose();
	move_.status = OpStatus::Idle;
}

void SimWorld::startMech(const MechRequest& r){
	mech_ = Mech{};
	mech_.req = r;
	mech_.t_start = truth_.t;
	const br::Legality lg = br::checkLegal(truth_, toAction(r), res_.scenario().rules);
	if(!lg.ok){
		mech_.status = OpStatus::Failed;
		mech_.result = MechResult{false, false, false, "illegal: " + lg.reason};
		return;
	}
	mech_.status = OpStatus::Running;
	mech_.phase = Mech::Phase::Waiting;
	mech_.deadline = r.wait_for_supply ? truth_.t + r.timeout_s : truth_.t;
	checkMech();
}

void SimWorld::cancelMech(){
	if(mech_.status == OpStatus::Running) mech_.status = OpStatus::Idle;
}

void SimWorld::beginHandling(){
	const MechRequest& r = mech_.req;
	mech_.phase = Mech::Phase::Handling;
	const double f = noise_rng_.lognormal(sigmaFor(r.op));
	BlockType layer_block = BlockType::None;
	if(r.op == MechOp::Place)
		if(const br::Spot* s = br::findSpot(truth_, r.spot)) layer_block = br::nextLayerNeeds(*s);
	mech_.layer = layer_block;
	mech_.fail = fail_rng_.bern(failProb(r.op, layer_block));
	const br::Legality lg = br::checkLegal(truth_, toAction(r), res_.scenario().rules);
	if(!lg.ok){  // the world changed while waiting (for example the opponent took the spot)
		mech_.status = OpStatus::Failed;
		mech_.result = MechResult{false, false, r.op == MechOp::Place, (r.op == MechOp::Place ? "blocked: " : "illegal: ") + lg.reason};
		return;
	}
	mech_.retry = mech_.fail && r.op == MechOp::Place && layer_block == BlockType::Sky;
	mech_.t_end = truth_.t + handlingNominal(r) * f + (mech_.retry ? res_.scenario().noise.retry_penalty_s : 0.0);
}

void SimWorld::checkMech(){
	if(mech_.status != OpStatus::Running || mech_.phase != Mech::Phase::Waiting) return;
	if(supplyReady()){
		beginHandling();
		return;
	}
	if(mech_.deadline <= truth_.t + kEps){
		mech_.status = OpStatus::Failed;
		mech_.result = MechResult{false, false, false, mech_.req.wait_for_supply ? "timeout" : "empty"};
	}
}

void SimWorld::applyMech(bool ok){
	const MechRequest& r = mech_.req;
	br::BrState& b = truth_.br;
	const br::Team team = truth_.team;
	switch(r.op){
		case MechOp::Pick:
			if(ok){
				for(int i = 0; i < r.n_earth; ++i){
					--truth_.transfer.earth;
					br::addCarry(b, BlockType::Earth);
				}
				for(int i = 0; i < r.n_sky; ++i){
					--truth_.transfer.sky;
					br::addCarry(b, BlockType::Sky);
				}
			}
			break;
		case MechOp::Place: {
			br::Spot* s = br::findSpot(truth_, r.spot);
			if(!s) break;
			const BlockType need = br::nextLayerNeeds(*s);
			br::removeCarry(b, need);
			if(ok){
				br::pushLayer(*s, need, team);
				br::updateMandate(truth_, res_.scenario().rules);
			}else{
				if(s->failed_attempts < 255) ++s->failed_attempts;
				if(mech_.retry){ // dropped Sky: forced retry (RS 3.6)
					b.carry = {BlockType::None, BlockType::None};
					b.n_carry = 0;
					b.tier = br::Tier::L1;
					b.pose = res_.spec.poi("L1_retry").pose;
				}
			}
			break;
		}
		case MechOp::ClimbUp:
			if(ok){
				b.tier = br::Tier::L2;
				if(r.set_pose) b.pose = r.pose_after;
			}
			break;
		case MechOp::ClimbDown:
			if(ok){
				b.tier = br::Tier::L1;
				if(r.set_pose) b.pose = r.pose_after;
			}
			break;
		case MechOp::GetMustika:
			if(ok){
				b.mustika = true;
				truth_.mustika = br::MustikaState::CarriedByBR;
			}
			break;
		case MechOp::Enshrine:
			if(ok){
				b.mustika = false;
				truth_.mustika = br::MustikaState::Enshrined;
			}
			break;
		case MechOp::Park:
			b.carry = {BlockType::None, BlockType::None};
			b.n_carry = 0;
			break;
	}
	br::touch(truth_);
}

void SimWorld::finishMech(){
	if(mech_.req.op == MechOp::Place && !mech_.fail){
		// the opponent built on this spot while the BR was placing: the block stays in hand
		const br::Spot* s = br::findSpot(truth_, mech_.req.spot);
		if(s && br::nextLayerNeeds(*s) != mech_.layer){
			mech_.status = OpStatus::Failed;
			mech_.result = MechResult{false, false, true, "blocked: spot changed during placement"};
			br::touch(truth_);
			return;
		}
	}
	const bool ok = !mech_.fail;
	applyMech(ok);
	mech_.status = ok ? OpStatus::Succeeded : OpStatus::Failed;
	mech_.result = MechResult{ok, mech_.retry, false, ok ? "ok" : (mech_.retry ? "dropped sky: retry" : "failed")};
}

// ---- clock ------------------------------------------------------------------

double SimWorld::nextEventTime() const {
	double t = std::min(tr_.nextEventTime(), opp_.nextEventTime());
	if(move_.status == OpStatus::Running) t = std::min(t, move_.t1);
	if(mech_.status == OpStatus::Running)
		t = std::min(t, mech_.phase == Mech::Phase::Handling ? mech_.t_end : mech_.deadline);
	return t;
}

bool SimWorld::step(){
	bool any = false;
	const double t = truth_.t;
	if(tr_.nextEventTime() <= t + kEps){
		const TrEventInfo info = tr_.fire(truth_, t);
		if(info.fired){
			any = true;
			sky_delivered_ += info.sky;
			if(!info.what.empty()) addLog("TR", info.what, "transfer", 0.0, true);
		}
	}
	if(opp_.nextEventTime() <= t + kEps){
		const std::string w = opp_.fire(truth_);
		any = true;
		if(!w.empty()) addLog("OPP", w, "", 0.0, true);
	}
	if(move_.status == OpStatus::Running && move_.t1 <= t + kEps){
		truth_.br.pose = move_.req.target;
		truth_.br.tier = move_.req.tier_after;
		if(move_.req.tier_after != br::Tier::Ground) truth_.br.entered_L1_once = true;
		br::touch(truth_);
		move_.status = OpStatus::Succeeded;
		any = true;
	}
	if(mech_.status == OpStatus::Running){
		const auto before = mech_.status;
		const auto phase = mech_.phase;
		checkMech();
		if(mech_.status != before || mech_.phase != phase) any = true;
		if(mech_.status == OpStatus::Running && mech_.phase == Mech::Phase::Handling && mech_.t_end <= t + kEps){
			finishMech();
			any = true;
		}
	}
	tr_.poll(truth_, t, brRequest());
	return any;
}

void SimWorld::advanceTo(double target){
	target = std::min(target, truth_.t_end);
	for(int guard = 0; guard < 10000000; ++guard){
		int settle = 0;
		while(step() && ++settle < 1000){
		}
		if(truth_.t >= target - kEps) break;
		double nxt = std::min(target, nextEventTime());
		if(nxt < truth_.t) nxt = truth_.t;
		if(mech_.status == OpStatus::Running && mech_.phase == Mech::Phase::Waiting && mech_.req.op != MechOp::Place)
			idle_s_ += nxt - truth_.t;
		truth_.t = nxt;
	}
}

void SimWorld::runUntilIdle(){
	for(int guard = 0; guard < 10000000 && !over(); ++guard){
		advanceTo(truth_.t); // settle zero-time events
		if(move_.status != OpStatus::Running && mech_.status != OpStatus::Running) return;
		advanceTo(std::min(nextEventTime(), truth_.t_end));
	}
}

// ---- macro planning (shared ActionModel) ------------------------------------

SimWorld::MacroPlan SimWorld::planMacro(const br::Action& a) const {
	MacroPlan p;
	if(a.type == br::ActionType::Wait) return p;
	if(a.type == br::ActionType::Park){
		p.ok = true;
		p.move = MoveRequest{truth_.br.pose, truth_.br.tier, 0.0};
		p.has_mech = true;
		p.mech.op = MechOp::Park;
		return p;
	}
	br::WorldState w = truth_;
	if(a.type == br::ActionType::GoPick){
		w.transfer.earth = std::max<uint8_t>(w.transfer.earth, 2);
		w.transfer.sky = std::max<uint8_t>(w.transfer.sky, 2);
	}
	if(a.type == br::ActionType::GetMustika && w.mustika == br::MustikaState::OnPillar) w.mustika = br::MustikaState::AtTransfer;
	const double d = res_.model->expectedDuration(w, a);
	if(d < 0) return p;
	const br::WorldState post = res_.model->applyAssumedSuccess(w, a);
	MechRequest m;
	bool has_mech = true;
	switch(a.type){
		case br::ActionType::EnterL1: has_mech = false; break;
		case br::ActionType::GoPick:
			m.op = MechOp::Pick;
			m.n_earth = a.n_earth;
			m.n_sky = a.n_sky;
			m.timeout_s = res_.scenario().noise.pick_timeout_s;
			break;
		case br::ActionType::Place: m.op = MechOp::Place; m.spot = a.poi; break;
		case br::ActionType::ClimbUp: m.op = MechOp::ClimbUp; break;
		case br::ActionType::ClimbDown: m.op = MechOp::ClimbDown; break;
		case br::ActionType::GetMustika:
			m.op = MechOp::GetMustika;
			m.timeout_s = res_.scenario().noise.pick_timeout_s + res_.timings.mustika_fetch_s;
			break;
		case br::ActionType::Enshrine: m.op = MechOp::Enshrine; break;
		default: return p;
	}
	const double handling = has_mech ? handlingNominal(m) : 0.0;
	p.ok = true;
	p.has_mech = has_mech;
	p.mech = m;
	p.move.nominal_s = std::max(0.0, d - handling);
	if(a.type == br::ActionType::ClimbUp || a.type == br::ActionType::ClimbDown){
		p.move.target = truth_.br.pose; // drive to the station: pose only changes with the climb
		p.move.tier_after = truth_.br.tier;
		p.mech.set_pose = true;
		p.mech.pose_after = post.br.pose;
		// T17: same landing pose as the BT backend (connector to_pose), so both engines plan
		// from one place
		const bool up = a.type == br::ActionType::ClimbUp;
		const br::GridConnector* best = nullptr;
		double bd = 1e9;
		for(const auto& c : res_.router->grid(truth_.br.tier).connectors()){
			if(c.kind != "mech" || c.action != (up ? "climb_up" : "climb_down") || c.from_cell.i < 0) continue;
			const double d = std::hypot(c.from_pose.x - truth_.br.pose.x, c.from_pose.y - truth_.br.pose.y);
			if(d < bd){
				bd = d;
				best = &c;
			}
		}
		if(best) p.mech.pose_after = best->to_pose;
	}else{
		p.move.target = post.br.pose;
		p.move.tier_after = a.type == br::ActionType::EnterL1 ? br::Tier::L1 : truth_.br.tier;
	}
	return p;
}
} // namespace brsim
