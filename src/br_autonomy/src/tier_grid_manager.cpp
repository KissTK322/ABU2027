// BR tier grid manager, tier detector and grid publisher
// Robot Club KMITL (RB27) BR team

#include "tier_grid_manager.hpp"

#include <cmath>

namespace br_autonomy{

br::Tier TierDetector::classify(double z, br::Tier cur, double h){
	// thresholds 0.3 and 0.75 with hysteresis around the current tier
	const double lo = 0.3, hi = 0.75;
	const double t1_lo = lo + (cur == br::Tier::Ground ? h : -h);
	const double t2_lo = hi + (cur == br::Tier::L2 ? -h : h);
	if(z > t2_lo) return br::Tier::L2;
	if(z >= t1_lo) return br::Tier::L1;
	return br::Tier::Ground;
}

br::Tier TierDetector::update(double z, double now){
	const br::Tier c = classify(z - blh_, tier_, hyst_);
	if(c == tier_){
		cand_ = tier_;
		cand_since_ = -1;
		return tier_;
	}
	if(c != cand_ || cand_since_ < 0){
		cand_ = c;
		cand_since_ = now;
	}else if(now - cand_since_ >= debounce_){
		tier_ = c;
		cand_since_ = -1;
	}
	return tier_;
}

nav_msgs::msg::OccupancyGrid toOccupancyGrid(const br::Grid& g, const std::string& frame, const rclcpp::Time& stamp){
	nav_msgs::msg::OccupancyGrid m;
	m.header.stamp = stamp;
	m.header.frame_id = frame;
	m.info.resolution = static_cast<float>(g.resolution());
	m.info.width = static_cast<uint32_t>(g.nx());
	m.info.height = static_cast<uint32_t>(g.ny());
	m.info.origin.position.x = g.origin().x;
	m.info.origin.position.y = g.origin().y;
	m.info.origin.position.z = g.z();
	m.info.origin.orientation.w = 1.0;
	m.data.resize(static_cast<size_t>(g.nx()) * static_cast<size_t>(g.ny()));
	for(int j = 0; j < g.ny(); ++j)
		for(int i = 0; i < g.nx(); ++i) m.data[static_cast<size_t>(g.cellId(i, j))] = g.traversable(i, j) ? 0 : 100;
	return m;
}

TierGridManager::TierGridManager(rclcpp::Node& node, const std::string& frame) : node_(node), frame_(frame){
	rclcpp::QoS qos(1);
	qos.reliable().transient_local();
	for(size_t i = 0; i < 3; ++i)
		pubGrid[i] = node_.create_publisher<nav_msgs::msg::OccupancyGrid>(
			std::string("grid/") + br::toString(static_cast<br::Tier>(i)), qos);
}

void TierGridManager::activate(br::Tier t, const br::Grid& g){
	const size_t i = static_cast<size_t>(t);
	active_ = t;
	grids_[i] = std::make_unique<br::Grid>(g);
	pending_[i] = true;
	publish(i);
}

void TierGridManager::refresh(const br::Grid& g){
	const size_t i = static_cast<size_t>(g.tier());
	if(!grids_[i]) return; // never activated: nothing to update
	*grids_[i] = g;
	pending_[i] = true;
	publish(i);
}

void TierGridManager::poll(){
	for(size_t i = 0; i < 3; ++i)
		if(pending_[i]) publish(i);
}

void TierGridManager::publish(size_t i){
	if(!grids_[i] || pubGrid[i]->get_subscription_count() == 0) return; // built only with subscribers
	pubGrid[i]->publish(toOccupancyGrid(*grids_[i], frame_, node_.now()));
	pending_[i] = false;
	++n_pub_[i];
}

} // namespace br_autonomy
