#ifndef BR_GZ_HALL_HPP
#define BR_GZ_HALL_HPP

// Diamond Hall world made from config/hall_diamond.yaml (static models only)
// Robot Club KMITL (RB27) BR team

#include <string>

// Counts of what was made, for the log and the tests
struct tHallStat{
	int i32People = 0;			// people placed
	int i32PeopleSkipped = 0;		// left out: outside the hall or inside the stage
	int i32TrussBars = 0;
	int i32Lights = 0;
	int i32Tables = 0;
	int i32Columns = 0;
	double f64FieldX = 0.0;			// field centre in the hall frame
	double f64FieldY = 0.0;
};

// The hall as one SDF <model>, the field stays at the origin, the hall moves round it
// Throws std::runtime_error when the yaml is broken or fieldPos is unknown
std::string br_gz_hallModel(const std::string &yamlPath, const std::string &fieldPos, tHallStat *stat = nullptr);

// The field world text with the hall model added before </world>
std::string br_gz_hallWorld(const std::string &fieldWorldText, const std::string &hallModel);

#endif
