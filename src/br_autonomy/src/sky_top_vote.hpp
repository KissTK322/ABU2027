// BR sky top vote, the colour of a tower top must win over the last N camera frames
// Robot Club KMITL (RB27) BR team
#ifndef BR_AUTONOMY_SKY_TOP_VOTE_HPP
#define BR_AUTONOMY_SKY_TOP_VOTE_HPP

#include <cstdint>
#include <deque>
#include <map>
#include <string>

#include "br_core/types.hpp"

namespace br_autonomy{

class SkyTopVote{
	public:
	SkyTopVote(int n = 5, float minConf = 0.6f) : n_(n < 1 ? 1 : n), minConf_(minConf){}

	// One frame for one spot. Red or Blue only if more than half of the last N frames agree.
	// Less than N frames so far: Unknown, never from one frame (1 red, 2 blue, SkyTop.msg)
	br::TopColour add(const std::string& id, uint8_t colour, float conf){
		auto& h = hist_[id];
		h.push_back(conf >= minConf_ ? colour : 0);
		while(static_cast<int>(h.size()) > n_) h.pop_front();
		if(static_cast<int>(h.size()) < n_) return br::TopColour::Unknown;
		int nRed = 0, nBlue = 0;
		for(uint8_t c : h){
			if(c == 1) nRed++;
			if(c == 2) nBlue++;
		}
		if(nRed * 2 > n_) return br::TopColour::Red;
		if(nBlue * 2 > n_) return br::TopColour::Blue;
		return br::TopColour::Unknown;
	}

	private:
	int n_;
	float minConf_;
	std::map<std::string, std::deque<uint8_t>> hist_;
};

}

#endif
