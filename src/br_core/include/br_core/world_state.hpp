#ifndef BR_CORE_WORLD_STATE_HPP
#define BR_CORE_WORLD_STATE_HPP
// the BR world model (D4.1). Plain data plus small mutation helpers.

#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include "br_core/field_spec.hpp"
#include "br_core/types.hpp"

namespace br {

struct LayerBlock {
	BlockType type = BlockType::None;
	Team team = Team::Blue; // Earth: the team that placed it; Sky: the colour facing up
};

struct Spot {
	std::string id;
	Tier tier = Tier::L1;
	bool shared = false;
	bool accessible = true; // false for opponent-exclusive spots
	Pose2 centre;
	std::array<LayerBlock, 3> layer{};
	uint8_t height = 0; // 0..3
	bool contested = false;
	uint8_t failed_attempts = 0;
	TopColour top_colour = TopColour::Unknown; // seen by the camera, only for a complete tower
};

struct TransferArea {
	uint8_t earth = 0, sky = 0;
	double last_obs_t = -1;
	bool from_perception = false;
};

struct BrState {
	Tier tier = Tier::Ground;
	Pose2 pose{};
	bool entered_L1_once = false;
	std::array<BlockType, 2> carry{};
	uint8_t n_carry = 0;
	bool mustika = false;
};

struct WorldState {
	Team team = Team::Blue;
	double t = 0; // seconds since match start; keeps running across retries
	double t_end = 180.0;
	BrState br;
	std::vector<Spot> spots; // 10: 4 L1 exclusive (2 own, 2 opp), 2 L1 shared, 4 L2 shared
	TransferArea transfer;
	int tr_delivered = 0; // transfer points already earned (5 each); assumed or counted
	int earth_left_storage = 20;
	int sky_left_shared = 12;
	int tr_queue = -1; // blocks the TR is known to still have to deliver (busy TR); -1 = unknown, derive from the stock
	bool mandate_met = false; // latched (RS 3.3.4)
	MustikaState mustika = MustikaState::OnPillar;
	uint32_t version = 0; // ++ on every mutation
};

// Initial world from explicit spots (each `building_spot` of the field spec, or a hand
// list).
WorldState makeInitialWorld(std::vector<Spot> spots, Team team);

// Initial world from a FieldSpec loaded for `team` (throws std::invalid_argument if spec
// is for the other team). Spots = POIs "building_spot", BR pose = first "start_zone".
WorldState makeInitialWorld(const FieldSpec& spec, Team team);

Spot* findSpot(WorldState& w, const std::string& id);
const Spot* findSpot(const WorldState& w, const std::string& id);

inline void touch(WorldState& w){ ++w.version; }

bool carries(const BrState& br, BlockType b);
// Adds a block to the carry slots; false if both slots are used or the block is None.
bool addCarry(BrState& br, BlockType b);
// Removes one block of that type from the carry slots; false if not carried.
bool removeCarry(BrState& br, BlockType b);

// The block type the next layer of a spot needs: Earth (layers 0, 1), Sky (layer 2),
// None if the tower is complete (height 3).
BlockType nextLayerNeeds(const Spot& s);

// Puts `type` on top of the spot, owned by `team` (Earth: placer, Sky: colour up).
// Returns false (no change) if the order E, E, S is broken or the tower is full.
bool pushLayer(Spot& s, BlockType type, Team team);

// A complete tower is exactly Earth, Earth, Sky in that order.
bool isCompleteTower(const Spot& s);

// Camera says this colour is up on the Sky block, sets layer[2].team (complete tower).
// Returns true if the world changed. Unknown or a tower without a Sky on top: no change.
bool setTopColour(Spot& s, TopColour c);
} // namespace br

#endif
