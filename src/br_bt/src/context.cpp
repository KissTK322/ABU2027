// BR BT shared context
// Robot Club KMITL (RB27) BR team
#include "br_bt/context.hpp"

#include <cmath>
#include <stdexcept>

namespace br_bt {

BrContext::BrContext(const br::FieldSpec& spec_in, const br::GridParams& gp, const br::TimeModel& tm, br::PlannerParams pp,
		br::RuleOptions rules_in, BrParams params_in)
	: spec(spec_in),
	router(br::MultiTierRouter::make(spec, gp, tm)),
	pois(br::poiRefsFromField(spec)),
	rules(rules_in),
	model(pp.timing, router.table(), pois, rules),
	planner(pp, model),
	params(params_in),
	world(br::makeInitialWorld(spec, spec.team())){}

std::shared_ptr<BrContext> BrContext::fromConfigDir(const std::string& dir, br::Team team, BrParams params,
		const std::string& strategy){
	const br::FieldSpec spec = br::FieldSpec::load(dir + "/field_2027.yaml", team);
	const br::GridParams gp = br::GridParams::load(dir + "/grid_params.yaml");
	const br::TimeModel tm = br::TimeModel::load(dir + "/time_model.yaml");
	br::PlannerParams pp = br::loadPlannerParams(dir + "/planner.yaml");
	if(!strategy.empty()) pp.strategy = strategy;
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
}

const char* zoneName(int zone){ return zone == 0 ? "start_A" : zone == 2 ? "L1_retry" : "start_B"; }

br::Pose2 zonePose(const BrContext& ctx, int zone){ return ctx.spec.poi(zoneName(zone)).pose; }
} // namespace br_bt
