#ifndef BR_BT_MECH_OPS_HPP
#define BR_BT_MECH_OPS_HPP
// Mechanism op codes (same values as br_interfaces/action/Mechanism.action, D6.1)

#include <cstdint>

namespace br_bt::mech_op {
constexpr uint8_t PICK = 0, PLACE = 1, CLIMB_UP = 2, CLIMB_DOWN = 3, CLIMB_STAIRS = 4, GRAB_MUSTIKA = 5,
		ENSHRINE = 6, RELEASE_ALL = 7, STOW = 8;
inline const char* name(uint8_t op){
	switch(op){
		case PICK: return "PICK";
		case PLACE: return "PLACE";
		case CLIMB_UP: return "CLIMB_UP";
		case CLIMB_DOWN: return "CLIMB_DOWN";
		case CLIMB_STAIRS: return "CLIMB_STAIRS";
		case GRAB_MUSTIKA: return "GRAB_MUSTIKA";
		case ENSHRINE: return "ENSHRINE";
		case RELEASE_ALL: return "RELEASE_ALL";
		case STOW: return "STOW";
	}
	return "?";
}
} // namespace br_bt::mech_op

#endif
