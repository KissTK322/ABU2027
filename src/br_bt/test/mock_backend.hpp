#ifndef BR_BT_MOCK_BACKEND_HPP
#define BR_BT_MOCK_BACKEND_HPP
// Mock backend for br_bt tests: virtual clock, scripted TR, own truth for checkLegal

#include <algorithm>
#include <cmath>
#include <functional>
#include <string>
#include <vector>

#include "br_bt/backend.hpp"
#include "br_bt/mech_ops.hpp"
#include "br_core/rules.hpp"
#include "br_core/world_state.hpp"

namespace brtest {

using namespace br_bt;

class MockBackend : public IRobotBackend {
	public:
	struct Climb {
		br::Tier from, to;
		br::Pose2 from_pose, to_pose;
	};

	MockBackend(br::WorldState truth_world, std::vector<Climb> climbs, br::Pose2 transfer_pose, br::Pose2 pillar_pose)
		: truth(std::move(truth_world)), climbs_(std::move(climbs)), transfer_(transfer_pose), pillar_(pillar_pose){
		pose_ = truth.br.pose;
	}

	br::RuleOptions rules; // the rig copies the context rules here

	// ---- knobs
	double speed = 2.0;          // m/s along the path
	double motion_extra_s = 0.3;
	double pick_s = 2.5, place_s = 3.0, climb_s = 5.0, grab_s = 3.0, enshrine_s = 5.0, release_s = 1.0;
	bool frozen_flag = false;
	bool perception = true;      // false: transferObs().valid == false
	bool tr_script = true;       // the scripted TR delivers blocks
	double tr_first_s = 18.0, tr_period_s = 9.0;
	double mustika_delay_s = 8.0; // after the mandate is met the Mustika appears at the Transfer Area
	double tier_z[3] = {0.0, 0.6, 0.9};
	double z_noise = 0.0;        // poseZ() gets a uniform error of +- z_noise (m), fixed seed
	double z_offset = 0.0;       // constant z error (m)
	double motion_speed_scale = 1.0;
	bool fail_next_mech = false; // next goal fails (carry_after = truth carry)
	bool hold_mech = false;      // mechanism goals never finish while true

	// ---- ground truth and logs
	br::WorldState truth;
	std::vector<std::string> violations; // illegal or inconsistent requests seen by the backend
	std::vector<std::string> log;       // "startPath", "stopMotion", "startMech:PICK", ...
	std::vector<MechGoal> goals;
	int n_start_path = 0, n_stop_motion = 0, n_start_mech = 0, n_cancel_mech = 0, n_reinit = 0;
	StartInfo start{false, br::Team::Blue, 1, false, 0};

	// ---- time
	void advance(double dt){
		t_ += dt;
		if(tr_script) runTr();
		if(frozen_flag) return;
		if(motion_ == OpStatus::Running && t_ >= motion_done_) finishMotion();
		if(mech_ == OpStatus::Running && !hold_mech && t_ >= mech_done_) finishMech();
		if(truth.mandate_met && truth.mustika == br::MustikaState::OnPillar){
			if(mustika_at_ < 0) mustika_at_ = t_ + mustika_delay_s;
			if(t_ >= mustika_at_) truth.mustika = br::MustikaState::AtTransfer;
		}
	}
	void setTime(double t){ t_ = t; }
	void setPose(const br::Pose2& p){ pose_ = p; truth.br.pose = p; }
	// The drive ends here and is not done (tracker stopped, robot hangs)
	void failMotionAt(const br::Pose2& p){ setPose(p); motion_ = OpStatus::Failed; }
	std::vector<br::Pose2> last_path;

	// ---- IRobotBackend
	double now() override { return t_; }
	br::Pose2 pose() override { return pose_; }
	double poseZ() override {
		double n = 0;
		if(z_noise > 0){
			rng_ = rng_ * 6364136223846793005ULL + 1442695040888963407ULL;
			n = z_noise * (double(rng_ >> 11) / double(1ULL << 53) * 2.0 - 1.0);
		}
		return tier_z[static_cast<size_t>(truth.br.tier)] + z_offset + n;
	}
	bool localizationOk() override { return true; }
	void startPath(const std::vector<br::Pose2>& wps, double) override {
		++n_start_path;
		log.push_back("startPath");
		last_path = wps;
		if(wps.size() < 2) violations.push_back("startPath with < 2 poses");
		else if(std::hypot(wps.front().x - pose_.x, wps.front().y - pose_.y) > 0.05)
			violations.push_back("startPath: first pose is not the robot pose");
		double len = 0;
		for(size_t i = 1; i < wps.size(); ++i) len += std::hypot(wps[i].x - wps[i - 1].x, wps[i].y - wps[i - 1].y);
		path_goal_ = wps.empty() ? pose_ : wps.back();
		motion_ = OpStatus::Running;
		motion_done_ = t_ + len / (speed * motion_speed_scale) + motion_extra_s;
	}
	OpStatus motionStatus() override { return motion_; }
	void stopMotion() override {
		++n_stop_motion;
		log.push_back("stopMotion");
		motion_ = OpStatus::Idle;
	}
	void startMech(const MechGoal& g) override {
		++n_start_mech;
		goals.push_back(g);
		log.push_back(std::string("startMech:") + mech_op::name(g.op));
		goal_ = g;
		mech_result_ = MechResult{false, {}, ""};
		const std::string why = validate(g);
		if(!why.empty()){
			violations.push_back(std::string(mech_op::name(g.op)) + ": " + why);
			mech_ = OpStatus::Failed;
			mech_result_ = MechResult{false, carryVec(), "illegal: " + why};
			return;
		}
		mech_ = OpStatus::Running;
		mech_done_ = t_ + duration(g.op);
	}
	OpStatus mechStatus() override { return mech_; }
	MechResult mechResult() override { return mech_result_; }
	void cancelMech() override {
		++n_cancel_mech;
		log.push_back("cancelMech");
		if(mech_ == OpStatus::Running) mech_ = OpStatus::Idle;
	}
	StartInfo startInfo() override { return start; }
	bool frozen() override { return frozen_flag; }
	TransferObs transferObs() override {
		return TransferObs{truth.transfer.earth, truth.transfer.sky, truth.mustika == br::MustikaState::AtTransfer, t_, perception};
	}
	void reinitLocalization(const br::Pose2& p, double) override {
		++n_reinit;
		log.push_back("reinit");
		pose_ = p;
		truth.br.pose = p;
		truth.br.tier = p.y > 1.0 && p.x < 3.0 ? br::Tier::L1 : br::Tier::Ground; // L1 retry zone or start zones
	}
	OpStatus reinitStatus() override { return OpStatus::Succeeded; }
	void onTierActivated(br::Tier t, const br::Grid&) override { activated.push_back(t); }

	std::vector<br::Tier> activated;
	bool logHas(const std::string& s) const { return std::find(log.begin(), log.end(), s) != log.end(); }
	size_t logIndexLast(const std::string& s) const {
		for(size_t i = log.size(); i-- > 0;)
			if(log[i] == s) return i;
		return std::string::npos;
	}

	private:
	static double dist(const br::Pose2& a, const br::Pose2& b){ return std::hypot(a.x - b.x, a.y - b.y); }
	std::vector<br::BlockType> carryVec() const {
		std::vector<br::BlockType> v;
		for(int i = 0; i < truth.br.n_carry; ++i) v.push_back(truth.br.carry[size_t(i)]);
		return v;
	}
	double duration(uint8_t op) const {
		switch(op){
			case mech_op::PICK: return pick_s;
			case mech_op::PLACE: return place_s;
			case mech_op::CLIMB_UP:
			case mech_op::CLIMB_DOWN: return climb_s;
			case mech_op::GRAB_MUSTIKA: return grab_s;
			case mech_op::ENSHRINE: return enshrine_s;
			default: return release_s;
		}
	}
	const br::Spot* nearestSpot(br::Tier tier) const {
		const br::Spot* best = nullptr;
		double bd = 1e9;
		for(const auto& s : truth.spots){
			if(s.tier != tier || !s.accessible) continue;
			const double d = dist(s.centre, pose_);
			if(d < bd){ bd = d; best = &s; }
		}
		return (best && bd <= 1.2) ? best : nullptr;
	}
	// Empty if the goal is fine, else the reason
	std::string validate(const MechGoal& g){
		br::Action a;
		switch(g.op){
			case mech_op::PICK:
				a.type = br::ActionType::GoPick; a.n_earth = g.n_earth; a.n_sky = g.n_sky; a.poi = "transfer";
				if(truth.br.tier != br::Tier::L1 || dist(pose_, transfer_) > 1.2) return "not at the Transfer Area";
				break;
			case mech_op::PLACE: {
				a.type = br::ActionType::Place;
				const br::Spot* s = nearestSpot(g.tier);
				if(!s) return "no building spot within reach";
				a.poi = s->id;
				if(g.layer != s->height) return "layer " + std::to_string(g.layer) + " != spot height " + std::to_string(s->height);
				// The real mechanism only knows the counts of the goal
				const bool sky = br::nextLayerNeeds(*s) == br::BlockType::Sky;
				if(g.n_earth != (sky ? 0 : 1) || g.n_sky != (sky ? 1 : 0)) return "PLACE must name its one block";
				break;
			}
			case mech_op::CLIMB_UP: a.type = br::ActionType::ClimbUp; break;
			case mech_op::CLIMB_DOWN: a.type = br::ActionType::ClimbDown; break;
			case mech_op::GRAB_MUSTIKA:
				a.type = br::ActionType::GetMustika;
				if(truth.mustika != br::MustikaState::AtTransfer) return "no Mustika at the Transfer Area";
				if(dist(pose_, transfer_) > 1.2) return "not at the Transfer Area";
				break;
			case mech_op::ENSHRINE:
				a.type = br::ActionType::Enshrine;
				if(dist(pose_, pillar_) > 1.2) return "not at the Central Pillar";
				break;
			case mech_op::RELEASE_ALL: return "";
			default: return "unsupported op";
		}
		const br::Legality l = br::checkLegal(truth, a, rules);
		if(!l.ok) return l.reason;
		if(g.op == mech_op::CLIMB_UP || g.op == mech_op::CLIMB_DOWN){
			if(!climbFor(g.op == mech_op::CLIMB_UP ? br::Tier::L1 : br::Tier::L2)) return "not at a climb station";
		}
		return "";
	}
	const Climb* climbFor(br::Tier from) const {
		const Climb* best = nullptr;
		double bd = 1e9;
		for(const auto& c : climbs_){
			if(c.from != from) continue;
			const double d = dist(c.from_pose, pose_);
			if(d < bd){ bd = d; best = &c; }
		}
		return (best && bd <= 0.6) ? best : nullptr;
	}
	void finishMotion(){
		pose_ = path_goal_;
		truth.br.pose = pose_;
		if(truth.br.tier == br::Tier::Ground && dist(pose_, transfer_) < 0.8) truth.br.tier = br::Tier::L1; // ramp top
		motion_ = OpStatus::Succeeded;
	}
	void finishMech(){
		const MechGoal& g = goal_;
		if(fail_next_mech){
			fail_next_mech = false;
			mech_ = OpStatus::Failed;
			mech_result_ = MechResult{false, carryVec(), "injected failure"};
			return;
		}
		switch(g.op){
			case mech_op::PICK: {
				if(truth.transfer.earth < g.n_earth || truth.transfer.sky < g.n_sky){
					mech_ = OpStatus::Failed;
					mech_result_ = MechResult{false, carryVec(), "blocks not in the Transfer Area"};
					return;
				}
				truth.transfer.earth -= g.n_earth;
				truth.transfer.sky -= g.n_sky;
				for(int i = 0; i < g.n_earth; ++i) br::addCarry(truth.br, br::BlockType::Earth);
				for(int i = 0; i < g.n_sky; ++i) br::addCarry(truth.br, br::BlockType::Sky);
				break;
			}
			case mech_op::PLACE: {
				br::Spot* s = br::findSpot(truth, nearestSpot(g.tier)->id);
				const br::BlockType need = br::nextLayerNeeds(*s);
				br::removeCarry(truth.br, need);
				br::pushLayer(*s, need, truth.team);
				br::updateMandate(truth);
				break;
			}
			case mech_op::CLIMB_UP:
			case mech_op::CLIMB_DOWN: {
				const Climb* c = climbFor(g.op == mech_op::CLIMB_UP ? br::Tier::L1 : br::Tier::L2);
				pose_ = c->to_pose;
				truth.br.pose = pose_;
				truth.br.tier = c->to;
				break;
			}
			case mech_op::GRAB_MUSTIKA:
				truth.br.mustika = true;
				truth.mustika = br::MustikaState::CarriedByBR;
				break;
			case mech_op::ENSHRINE:
				truth.br.mustika = false;
				truth.mustika = br::MustikaState::Enshrined;
				break;
			case mech_op::RELEASE_ALL:
				truth.br.carry = {br::BlockType::None, br::BlockType::None};
				truth.br.n_carry = 0;
				break;
			default: break;
		}
		mech_ = OpStatus::Succeeded;
		mech_result_ = MechResult{true, carryVec(), "ok"};
	}
	void runTr(){
		if(t_ < tr_first_s) return;
		const int due = 1 + int((t_ - tr_first_s) / tr_period_s);
		while(tr_n_ < due){
			const bool sky = (tr_n_ % 3) == 2; // E, E, S, E, E, S ...
			if(sky) ++truth.transfer.sky; else ++truth.transfer.earth;
			++truth.tr_delivered;
			++tr_n_;
		}
	}

	double t_ = 0;
	br::Pose2 pose_{};
	std::vector<Climb> climbs_;
	br::Pose2 transfer_, pillar_, path_goal_{};
	OpStatus motion_ = OpStatus::Idle, mech_ = OpStatus::Idle;
	double motion_done_ = 0, mech_done_ = 0, mustika_at_ = -1;
	MechGoal goal_{};
	MechResult mech_result_{false, {}, ""};
	int tr_n_ = 0;
	uint64_t rng_ = 12345;
};
} // namespace brtest

#endif
