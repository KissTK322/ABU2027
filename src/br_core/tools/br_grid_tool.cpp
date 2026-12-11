// BR grid tool, writes grid YAML / PGM / ASCII dump
// usage: br_grid_tool --field <yaml> --params <yaml> --team blue|red --tier ground|L1|L2
//        [--out f] [--pgm f] [--ascii]
// Robot Club KMITL (RB27) BR team
#include <cstdio>
#include <cstring>
#include <iostream>
#include <string>

#include "br_core/field_spec.hpp"
#include "br_core/grid.hpp"

namespace {
void usage(){
	std::fprintf(stderr,
		"usage: br_grid_tool --field <field.yaml> --params <grid_params.yaml> --team blue|red --tier ground|L1|L2\n"
		"                    [--out <grid.yaml>] [--pgm <file.pgm>] [--ascii]\n");
}
} // namespace

int main(int argc, char** argv){
	std::string field, params, team, tier, out, pgm;
	bool ascii = false;
	for(int i = 1; i < argc; ++i){
		const std::string a = argv[i];
		auto next = [&](std::string& dst) {
						if(i + 1 >= argc){
							usage();
							std::exit(2);
						}
						dst = argv[++i];
					};
		if(a == "--field") next(field);
		else if(a == "--params") next(params);
		else if(a == "--team") next(team);
		else if(a == "--tier") next(tier);
		else if(a == "--out") next(out);
		else if(a == "--pgm") next(pgm);
		else if(a == "--ascii") ascii = true;
		else if(a == "--help" || a == "-h"){
			usage();
			return 0;
		}else{
			std::fprintf(stderr, "unknown argument '%s'\n", a.c_str());
			usage();
			return 2;
		}
	}
	if(field.empty() || team.empty() || tier.empty()){
		usage();
		return 2;
	}
	try{
		const br::Team t = br::parseTeam(team);
		const br::Tier tr = br::parseTier(tier);
		const br::FieldSpec spec = br::FieldSpec::load(field, t);
		const br::GridParams gp = params.empty() ? br::GridParams::defaults() : br::GridParams::load(params);
		const br::Grid g = br::Grid::build(spec, gp, tr);
		if(!out.empty()) br::saveGridYaml(g, out);
		if(!pgm.empty()) br::saveGridPgm(g, pgm);
		if(ascii) std::cout << g.ascii();
		if(out.empty() && pgm.empty() && !ascii) std::cout << br::gridToYaml(g);
	}catch(const std::exception& e){
		std::fprintf(stderr, "br_grid_tool: %s\n", e.what());
		return 1;
	}
	return 0;
}
