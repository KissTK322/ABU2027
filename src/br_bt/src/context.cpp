// BR BT shared context
// Robot Club KMITL (RB27) BR team
#include "br_bt/context.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace br_bt {

namespace {
br::RuleOptions withMaxTier(br::RuleOptions r, br::Tier t){
	r.max_tier = t;
	return r;
}
} // namespace

BrContext::BrContext(const br::FieldSpec& spec_in, const br::GridParams& gp, const br::TimeModel& tm, br::PlannerParams pp,
		br::RuleOptions rules_in, BrParams params_in)
	: spec(spec_in),
	router(br::MultiTierRouter::make(spec, gp, tm)),
	pois(br::poiRefsFromField(spec)),
	rules(withMaxTier(rules_in, pp.max_tier)),
	model(pp.timing, router.table(), pois, rules),
	planner(pp, model),
	params(params_in),
	world(br::makeInitialWorld(spec, spec.team())){}

std::shared_ptr<BrContext> BrContext::fromConfigDir(const std::string& dir, br::Team team, BrParams params,
		const std::string& strategy, const std::string& max_tier){
	const br::FieldSpec spec = br::FieldSpec::load(dir + "/field_2027.yaml", team);
	const br::GridParams gp = br::GridParams::load(dir + "/grid_params.yaml");
	const br::TimeModel tm = br::TimeModel::load(dir + "/time_model.yaml");
	br::PlannerParams pp = br::loadPlannerParams(dir + "/planner.yaml");
	if(!strategy.empty()) pp.strategy = strategy;
	if(!max_tier.empty()) pp.max_tier = br::parseMaxTier(max_tier);
	return std::make_shared<BrContext>(spec, gp, tm, pp, br::RuleOptions{}, params);
}

void BrContext::syncGrids(){
	bool changed = false;
	for(const auto& s : world.spots){
		const bool want = s.height >= params.block_min_height;
		br::Grid& g = router.mutableGrid(s.tier);
		if(g.spotBlocked(s.id) == want) continue;
		if(g.setSpotBlocked(s.id, want)) changed = true;
	}
	if(changed) router.rebuild();
}

void BrContext::setTier(IRobotBackend& be, br::Tier t, const std::string& why, bool at_start){
	if(t == br::Tier::L2 && !rules.l2Allowed()){ // max_tier L1: the L2 grid is never activated
		log("WARN: tier L2 refused, max_tier is L1 (" + why + ")");
		return;
	}
	if(!at_start && world.br.tier == t && active_tier == t) return; // nothing to do
	if(active_tier != t || world.br.tier != t)
		log(std::string("tier ") + br::toString(active_tier) + " -> " + br::toString(t) + " (" + why + ")");
	world.br.tier = t;
	leg_tier = t;
	if(!at_start && t != br::Tier::Ground) world.br.entered_L1_once = true;
	active_tier = t;
	syncGrids();
	br::touch(world);
	be.onTierActivated(t, router.grid(t));
	tier_guard.reset();
	localization_suspect = false;
}

void BrContext::checkTierZ(IRobotBackend& be){
	if(params.tier_from_z) return; // old mode: the nodes judge z
	if(t0 < 0 || !be.localizationOk()){ // not started or no TF: nothing to judge
		tier_guard.reset();
		localization_suspect = false;
		return;
	}
	// On a ramp every height between the two floors is right
	const double z = be.poseZ() - params.base_link_height;
	const double low = std::min(tierZ(world.br.tier), tierZ(leg_tier));
	const double high = std::max(tierZ(world.br.tier), tierZ(leg_tier));
	const double dz = z - std::clamp(z, low, high);
	const bool was = localization_suspect;
	localization_suspect = tier_guard.update(dz, be.now(), params.tier_suspect_margin_m, params.tier_suspect_window_s);
	if(localization_suspect != was){
		br::touch(world);
		log(localization_suspect ? std::string("WARN: localization_suspect: z is ") + std::to_string(dz) + " m off the " +
			br::toString(world.br.tier) + " floor (tier stays)" : "localization_suspect cleared");
	}
}

void syncWorld(BrContext& ctx, IRobotBackend& be){
	br::WorldState& w = ctx.world;
	if(ctx.t0 >= 0) w.t = ctx.matchTime(be.now());
	w.br.pose = be.pose();
	const TransferObs o = be.transferObs();
	if(o.valid && o.stamp > ctx.last_obs_stamp){
		const int total = int(o.n_earth) + int(o.n_sky);
		if(total > ctx.last_obs_total) w.tr_delivered += total - ctx.last_obs_total;
		ctx.last_obs_total = total;
		ctx.last_obs_stamp = o.stamp;
		w.transfer.earth = o.n_earth;
		w.transfer.sky = o.n_sky;
		w.transfer.last_obs_t = w.t;
		w.transfer.from_perception = true;
		if(o.mustika && w.mustika == br::MustikaState::OnPillar) w.mustika = br::MustikaState::AtTransfer;
	}
	ctx.checkTierZ(be); // z sanity flag, never changes the tier
}

const char* zoneName(int zone){ return zone == 0 ? "start_A" : zone == 2 ? "L1_retry" : "start_B"; }

br::Pose2 zonePose(const BrContext& ctx, int zone){ return ctx.spec.poi(zoneName(zone)).pose; }
} // namespace br_bt
