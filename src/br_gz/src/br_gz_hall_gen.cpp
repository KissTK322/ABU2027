// br_gz_hall_gen: field world + Diamond Hall -> one world file, prints the path of it
// usage: br_gz_hall_gen --config h.yaml --field-pos centre --field-world f.sdf --out w
// Robot Club KMITL (RB27) BR team

#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>

#include <unistd.h>

// our headers
#include "br_gz/br_gz_hall.hpp"

int main(int argc, char** argv){
	std::string config, fieldPos = "centre", fieldWorld, out, verbose;
	for(int i = 1; i + 1 < argc; i += 2){
		if(!std::strcmp(argv[i], "--config")) config = argv[i + 1];
		else if(!std::strcmp(argv[i], "--field-pos")) fieldPos = argv[i + 1];
		else if(!std::strcmp(argv[i], "--field-world")) fieldWorld = argv[i + 1];
		else if(!std::strcmp(argv[i], "--out")) out = argv[i + 1];
		else if(!std::strcmp(argv[i], "--verbose")) verbose = argv[i + 1];
	}
	if(config.empty() || fieldWorld.empty() || out.empty()){
		std::cerr << "usage: br_gz_hall_gen --config hall.yaml --field-pos centre --field-world abu_2027.sdf --out world.sdf" << std::endl;
		return 2;
	}
	try{
		std::ifstream in(fieldWorld);
		if(!in){
			throw std::runtime_error("Could not read " + fieldWorld);
		}
		std::stringstream buf;
		buf << in.rdbuf();
		tHallStat st;
		const std::string world = br_gz_hallWorld(buf.str(), br_gz_hallModel(config, fieldPos, &st));
		std::filesystem::create_directories(std::filesystem::path(out).parent_path());
		// write to a temp name and rename, so gz never reads half a file
		const std::string tmp = out + ".tmp" + std::to_string(::getpid());
		{
			std::ofstream f(tmp);
			f << world;
		}
		std::filesystem::rename(tmp, out);
		// launch files stop on stderr text, so the counts are only printed on request
		if(verbose == "1"){
			std::cerr << "br_gz_hall_gen: field_pos " << fieldPos << ", people " << st.i32People << " ("
					  << st.i32PeopleSkipped << " left out), truss bars " << st.i32TrussBars << ", lights " << st.i32Lights << std::endl;
		}
		std::cout << out;			// no newline, the launch file uses it as it is
	}catch(const std::exception &e){
		std::cerr << "br_gz_hall_gen: " << e.what() << std::endl;
		return 1;
	}
	return 0;
}
