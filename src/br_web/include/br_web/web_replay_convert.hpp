#ifndef BR_WEB_REPLAY_CONVERT_HPP
#define BR_WEB_REPLAY_CONVERT_HPP

// rosbag2 -> compact replay JSON of the Replay page
// Robot Club KMITL (RB27) BR team

#include <cstddef>
#include <string>

// JSON
#include <nlohmann/json.hpp>

struct tReplayOpts{
	std::string sMapFrame = "map";
	std::string sBaseFrame = "base_link";
	std::string sWorldTopic = "/br/world";
	std::string sPathTopic = "/br/planned_path";
	std::string sPosesTopic = "/br/poses";
	double f64PoseHz = 10.0;				// robot pose samples per second at most
	double f64BaseLinkHeight = 0.5;			// base_link above the tier surface, sent to the page
};

struct tReplayStats{
	size_t u64Messages = 0;
	size_t u64Bad = 0;						// messages that could not be read
	size_t u64Poses = 0;
	size_t u64Worlds = 0;
	size_t u64Paths = 0;
	size_t u64Events = 0;
};

// Reads the bag folder and builds the replay JSON.
// false + err when the bag cannot be opened or nothing is read from a bag with messages.
// An empty bag gives empty lists.
bool web_replayBuild(const std::string &bag, const tReplayOpts &opts, nlohmann::json &out, std::string &err,
	tReplayStats *stats = nullptr);

// web_replayBuild, then writes out (via a temp file) and out + ".gz".
// false + err on any failure
bool web_replayConvert(const std::string &bag, const std::string &out, const tReplayOpts &opts, std::string &err,
	tReplayStats *stats = nullptr);

// zlib gzip of a string (level 6), false on error
bool web_gzip(const std::string &in, std::string &out);

#endif
