#ifndef BR_CORE_TYPES_HPP
#define BR_CORE_TYPES_HPP
// Basic enums and value types of br_core (D4.1, D7.1). No ROS

#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>

namespace br {

constexpr double kPi = 3.14159265358979323846;

enum class Team : uint8_t { Red, Blue };
enum class Tier : uint8_t { Ground = 0, L1 = 1, L2 = 2 };
enum class BlockType : uint8_t { None = 0, Earth = 1, Sky = 2 };
enum class MustikaState : uint8_t { OnPillar, AtTransfer, CarriedByBR, Enshrined, Invalid };
// Sky colour seen by the camera (br_vision). Unknown = not seen, keep the assumed one
enum class TopColour : uint8_t { Unknown = 0, Red = 1, Blue = 2 };

inline Team opponentOf(Team t){ return t == Team::Blue ? Team::Red : Team::Blue; }

inline const char* toString(Team t){ return t == Team::Blue ? "blue" : "red"; }
inline const char* toString(Tier t){
	switch(t){
		case Tier::Ground: return "ground";
		case Tier::L1: return "L1";
		case Tier::L2: return "L2";
	}
	return "?";
}
inline const char* toString(BlockType b){
	switch(b){
		case BlockType::None: return "none";
		case BlockType::Earth: return "earth";
		case BlockType::Sky: return "sky";
	}
	return "?";
}

// Throws std::runtime_error on an unknown name. Accepts "ground", "L1", "L2".
inline Tier parseTier(const std::string& s){
	if(s == "ground") return Tier::Ground;
	if(s == "L1") return Tier::L1;
	if(s == "L2") return Tier::L2;
	throw std::runtime_error("unknown tier '" + s + "' (expected ground, L1 or L2)");
}
// Throws std::runtime_error on an unknown name. Takes "blue", "red" (lower case only).
inline Team parseTeam(const std::string& s){
	if(s == "blue") return Team::Blue;
	if(s == "red") return Team::Red;
	throw std::runtime_error("unknown team '" + s + "' (expected blue or red)");
}

// Wrap an angle into (-pi, pi]. Values already inside the range are returned unchanged.
inline double wrapAngle(double a){
	if(a > -kPi && a <= kPi) return a;
	a = std::fmod(a, 2.0 * kPi);
	if(a <= -kPi) a += 2.0 * kPi;
	else if(a > kPi) a -= 2.0 * kPi;
	return a;
}

struct Vec2 {
	double x = 0.0, y = 0.0;
};

// Field-frame pose (metres, radians); frame `map` == field frame (D0 F9).
struct Pose2 {
	double x = 0.0, y = 0.0, yaw = 0.0;
};

// Grid cell index (i along x, j along y); cell id = j * nx + i (D3.2).
struct CellIdx {
	int i = 0, j = 0;
	bool operator==(const CellIdx& o) const { return i == o.i && j == o.j; }
	bool operator!=(const CellIdx& o) const { return !(*this == o); }
};

// Macro actions (D7.1). ActionModel/TaskPlanner (T7) use these types. They live here
// so rules.hpp (checkLegal) and action_model.hpp share one definition.
enum class ActionType : uint8_t { EnterL1, GoPick, Place, ClimbUp, ClimbDown, GetMustika, Enshrine, Wait, Park };

struct Action {
	ActionType type = ActionType::Wait;
	std::string poi;               // target POI / spot id
	uint8_t n_earth = 0, n_sky = 0; // GoPick composition
	double wait_s = 0;             // Wait
};
} // namespace br

#endif
