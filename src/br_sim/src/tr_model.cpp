// BR sim Throwing Robot model
// Robot Club KMITL (RB27) BR team
#include "tr_model.hpp"

#include <algorithm>
#include <sstream>
#include <vector>

namespace brsim {

using br::BlockType;

TrModel::TrModel(const TrCfg& cfg, const br::ActionTimings& timings, double sigma_tr, uint64_t seed)
	: cfg_(cfg), tim_(timings), sigma_(sigma_tr), rng_(seed){
	if(cfg_.mode == "script"){
		std::vector<Scripted> v;
		for(const auto& d : cfg_.deliveries){
			const double j = rng_.normal() * cfg_.jitter_s;
			v.push_back({std::max(0.1, d.t + j), d.earth, d.sky});
		}
		std::stable_sort(v.begin(), v.end(), [](const Scripted& a, const Scripted& b) { return a.t < b.t; });
		script_.assign(v.begin(), v.end());
	}
}

double TrModel::nextEventTime() const {
	double t = wake_;
	if(busy_) t = std::min(t, trip_.t_end);
	if(!script_.empty()) t = std::min(t, script_.front().t);
	return t;
}

TrEventInfo TrModel::fire(br::WorldState& truth, double now){
	TrEventInfo info;
	auto deliver = [&](int e, int s) {
					   // Supply limits were applied when the load was taken (trip) or are applied now (script).
					   truth.transfer.earth = static_cast<uint8_t>(truth.transfer.earth + e);
					   truth.transfer.sky = static_cast<uint8_t>(truth.transfer.sky + s);
					   truth.transfer.last_obs_t = now;
					   truth.transfer.from_perception = true;
					   truth.tr_delivered += e + s;
					   info.earth += e;
					   info.sky += s;
					   br::touch(truth);
				   };
	while(!script_.empty() && script_.front().t <= now + 1e-12){
		Scripted d = script_.front();
		script_.pop_front();
		const int e = std::min(d.earth, truth.earth_left_storage);
		const int s = std::min(d.sky, truth.sky_left_shared);
		truth.earth_left_storage -= e;
		truth.sky_left_shared -= s;
		deliver(e, s);
		info.fired = true;
	}
	if(busy_ && trip_.t_end <= now + 1e-12){
		busy_ = false;
		if(trip_.mustika){
			truth.mustika = br::MustikaState::AtTransfer;
			br::touch(truth);
			info.what = "mustika_at_transfer";
		}else{
			deliver(trip_.earth, trip_.sky);
		}
		info.fired = true;
	}
	if(wake_ <= now + 1e-12) wake_ = INFINITY;
	if(info.earth + info.sky > 0){
		std::ostringstream o;
		o << "deliver(E" << info.earth << ",S" << info.sky << ")";
		info.what = o.str();
	}
	return info;
}

void TrModel::demand(const br::WorldState& w, const BrRequest& req, int& e, int& s) const {
	// Remaining block sequence the BR will need, started towers first (most advanced first).
	std::vector<const br::Spot*> started;
	for(const auto& sp : w.spots)
		if(sp.accessible && sp.height > 0 && sp.height < 3 && sp.layer[0].team == w.team) started.push_back(&sp);
	std::stable_sort(started.begin(), started.end(),
		[](const br::Spot* a, const br::Spot* b) { return a->height > b->height; });
	std::vector<BlockType> seq;
	for(const auto* sp : started)
		for(int h = sp->height; h < 3; ++h) seq.push_back(h < 2 ? BlockType::Earth : BlockType::Sky);
	for(int k = 0; k < 3; ++k){
		seq.push_back(BlockType::Earth);
		seq.push_back(BlockType::Earth);
		seq.push_back(BlockType::Sky);
	}
	int have_e = w.transfer.earth, have_s = w.transfer.sky;
	for(int i = 0; i < w.br.n_carry; ++i) (w.br.carry[i] == BlockType::Earth ? have_e : have_s)++;
	e = std::max(0, req.earth);
	s = std::max(0, req.sky);
	int cap = cfg_.capacity;
	const int room = cfg_.transfer_cap - (w.transfer.earth + w.transfer.sky);
	cap = std::min(cap, room);
	if(e + s > cap){  // clip the request, Earth first
		e = std::min(e, cap);
		s = std::min(s, cap - e);
	}
	for(BlockType t : seq){
		if(e + s >= cap) break;
		int& have = (t == BlockType::Earth) ? have_e : have_s;
		if(have > 0){
			--have;
			continue;
		}
		(t == BlockType::Earth ? e : s)++;
	}
}

void TrModel::startBlockTrip(br::WorldState& truth, double now, const BrRequest& req){
	int e = 0, s = 0;
	demand(truth, req, e, s);
	e = std::min(e, truth.earth_left_storage);
	s = std::min(s, truth.sky_left_shared);
	if(e + s == 0) return;
	truth.earth_left_storage -= e;
	truth.sky_left_shared -= s;
	const double base = !first_trip_done_ ? tim_.tr_first_delivery_s : (s > 0 ? tim_.tr_sky_trip_s : tim_.tr_earth_trip_s);
	trip_ = Trip{now + base * rng_.lognormal(sigma_), e, s, false};
	busy_ = true;
	first_trip_done_ = true;
}

void TrModel::poll(br::WorldState& truth, double now, const BrRequest& req){
	if(!must_started_ && truth.mandate_met && mandate_t_ < 0){
		mandate_t_ = now;
		wake_ = now + cfg_.reaction_s;
	}
	if(busy_) return;
	if(cfg_.fetch_mustika && !must_started_ && mandate_t_ >= 0 && now + 1e-12 >= mandate_t_ + cfg_.reaction_s &&
	   truth.mustika == br::MustikaState::OnPillar){
		trip_ = Trip{now + tim_.mustika_fetch_s * rng_.lognormal(sigma_), 0, 0, true};
		busy_ = true;
		must_started_ = true;
		return;
	}
	if(cfg_.mode == "follow_br") startBlockTrip(truth, now, req);
}
} // namespace brsim
