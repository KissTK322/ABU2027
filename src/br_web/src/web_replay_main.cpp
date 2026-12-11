// br_replay_convert: rosbag2 folder to replay JSON (+ .gz), run at nice 19
// Robot Club KMITL (RB27) BR team

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

// our headers
#include "br_web/web_replay_convert.hpp"

int main(int argc, char **argv){
	// --bag DIR --out FILE [--map-frame F] [--base-frame F] [--base-link-height H]
	std::string bag, out;
	tReplayOpts opts;
	for(int i = 1; i + 1 < argc; i += 2){
		if(std::strcmp(argv[i], "--bag") == 0){
			bag = argv[i + 1];
		}else if(std::strcmp(argv[i], "--out") == 0){
			out = argv[i + 1];
		}else if(std::strcmp(argv[i], "--map-frame") == 0){
			opts.sMapFrame = argv[i + 1];
		}else if(std::strcmp(argv[i], "--base-frame") == 0){
			opts.sBaseFrame = argv[i + 1];
		}else if(std::strcmp(argv[i], "--base-link-height") == 0){
			opts.f64BaseLinkHeight = std::atof(argv[i + 1]);
		}
	}
	if(bag.empty() || out.empty()){
		std::fprintf(stderr, "usage: br_replay_convert --bag DIR --out FILE\n");
		return 2;
	}
	std::string err;
	tReplayStats st;
	if(!web_replayConvert(bag, out, opts, err, &st)){
		std::fprintf(stderr, "%s\n", err.c_str());
		return 1;
	}
	std::printf("messages %zu poses %zu worlds %zu paths %zu events %zu bad %zu\n",
		st.u64Messages, st.u64Poses, st.u64Worlds, st.u64Paths, st.u64Events, st.u64Bad);
	return 0;
}
