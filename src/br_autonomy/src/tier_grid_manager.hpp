// BR tier grid manager, tier detection from TF z and the per-tier grid publisher
// Robot Club KMITL (RB27) BR team
// Publishes the grids on grid/<tier> only when somebody subscribes (docs/design.md D3.5)
#ifndef BR_AUTONOMY_TIER_GRID_MANAGER_HPP
#define BR_AUTONOMY_TIER_GRID_MANAGER_HPP

#include <array>
#include <memory>
#include <string>

#include "br_core/grid.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/rclcpp.hpp"

namespace br_autonomy{

// z -> tier with hysteresis and debounce (docs/design.md D5.4)
// Ground < 0.3, L1 0.3..0.75, L2 > 0.75 on z - base_link_height, hysteresis 0.05 m
class TierDetector{
	public:
	TierDetector(double base_link_height, double hysteresis = 0.05, double debounce_s = 0.5)
		: blh_(base_link_height), hyst_(hysteresis), debounce_(debounce_s){}
	// Feed a z sample (map -> base_link) at time now, returns the confirmed tier
	br::Tier update(double z, double now);
	br::Tier tier() const { return tier_; }
	void reset(br::Tier t){ tier_ = t; cand_ = t; cand_since_ = -1; }
	static br::Tier classify(double tier_z, br::Tier current, double hyst);

	private:
	double blh_, hyst_, debounce_;
	br::Tier tier_ = br::Tier::Ground, cand_ = br::Tier::Ground;
	double cand_since_ = -1;
};

nav_msgs::msg::OccupancyGrid toOccupancyGrid(const br::Grid& g, const std::string& frame, const rclcpp::Time& stamp);

class TierGridManager{
	public:
	TierGridManager(rclcpp::Node& node, const std::string& frame);
	// A tier became active (ActivateTierGrid), publish now if subscribed, else remember it
	void activate(br::Tier t, const br::Grid& g);
	// Dynamic layer of the active tier changed, republish if subscribed
	void refresh(const br::Grid& g);
	// Call at 1 Hz, publishes the pending grids of tiers that got a subscriber meanwhile
	void poll();
	br::Tier active() const { return active_; }
	int published(br::Tier t) const { return n_pub_[static_cast<size_t>(t)]; }

	private:
	void publish(size_t idx);

	rclcpp::Node& node_;
	std::string frame_;
	std::array<rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr, 3> pubGrid;
	std::array<std::unique_ptr<br::Grid>, 3> grids_;
	std::array<bool, 3> pending_{false, false, false};
	std::array<int, 3> n_pub_{0, 0, 0};
	br::Tier active_ = br::Tier::Ground;
};
} // namespace br_autonomy

#endif
