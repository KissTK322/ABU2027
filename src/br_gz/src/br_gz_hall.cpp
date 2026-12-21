// Diamond Hall generator: yaml -> SDF model (hall, truss, stage, barriers, people)
// Static visuals only, the floor and the outer walls of the field world keep the physics
// Robot Club KMITL (RB27) BR team

#include <cmath>
#include <sstream>
#include <stdexcept>
#include <vector>

// yaml-cpp
#include <yaml-cpp/yaml.h>

// our headers
#include "br_gz/br_gz_hall.hpp"

namespace{

struct tColor{
	double r = 0.5;
	double g = 0.5;
	double b = 0.5;
};

tColor readColor(const YAML::Node &node, const tColor &def){
	if(!node || !node.IsSequence() || node.size() != 3){
		return def;
	}
	tColor c;
	c.r = node[0].as<double>();
	c.g = node[1].as<double>();
	c.b = node[2].as<double>();
	return c;
}

// Writes visuals into one link in hall frame numbers (the model pose shifts them)
class tSdf{
	public:
		void box(const std::string &name, double x, double y, double z, double sx, double sy, double sz, const tColor &c){
			head(name, x, y, z, c);
			os << "<geometry><box><size>" << sx << " " << sy << " " << sz << "</size></box></geometry>";
			tail(c);
		}

		void cylinder(const std::string &name, double x, double y, double z, double radius, double length, const tColor &c){
			head(name, x, y, z, c);
			os << "<geometry><cylinder><radius>" << radius << "</radius><length>" << length << "</length></cylinder></geometry>";
			tail(c);
		}

		std::string str() const{
			return os.str();
		}

	private:
		std::ostringstream os;

		void head(const std::string &name, double x, double y, double z, const tColor &){
			os << "\t\t\t<visual name=\"" << name << "\"><pose>" << x << " " << y << " " << z << " 0 0 0</pose>";
		}

		void tail(const tColor &c){
			os << "<material><ambient>" << c.r << " " << c.g << " " << c.b << " 1</ambient><diffuse>" << c.r << " " << c.g << " " << c.b
			   << " 1</diffuse></material></visual>\n";
		}
};

// Point on the square ring of half side h, s in [0, 8 h) walks round it
void ringPoint(double s, double h, double &x, double &y){
	const double side = 2.0 * h;
	s = std::fmod(s, 4.0 * side);
	if(s < side){
		x = -h + s;
		y = -h;
	}else if(s < 2.0 * side){
		x = h;
		y = -h + (s - side);
	}else if(s < 3.0 * side){
		x = h - (s - 2.0 * side);
		y = h;
	}else{
		x = -h;
		y = h - (s - 3.0 * side);
	}
}

}

std::string br_gz_hallModel(const std::string &yamlPath, const std::string &fieldPos, tHallStat *stat){
	YAML::Node root;
	try{
		root = YAML::LoadFile(yamlPath);
	}catch(const std::exception &e){
		throw std::runtime_error("Could not read hall config " + yamlPath + ": " + e.what());
	}
	tHallStat st;
	tSdf sdf;
	try{
		const YAML::Node hall = root["hall"];
		const double sx = hall["size_x"].as<double>();
		const double sy = hall["size_y"].as<double>();
		const double hz = hall["ceiling"].as<double>();
		const double wt = hall["wall_thickness"].as<double>(0.3);
		if(sx < 10.0 || sy < 10.0 || hz < 3.0){
			throw std::runtime_error("hall size_x, size_y and ceiling are too small");
		}
		const tColor cWall = readColor(hall["wall_color"], tColor{0.8, 0.8, 0.78});
		const tColor cFloor = readColor(hall["floor_color"], tColor{0.55, 0.55, 0.58});
		const tColor cCeil = readColor(hall["ceiling_color"], tColor{0.88, 0.88, 0.88});

		const YAML::Node fp = root["field_positions"][fieldPos];
		if(!fp || !fp.IsSequence() || fp.size() != 2){
			std::string names;
			for(const auto &kv : root["field_positions"]){
				names += (names.empty() ? "" : ", ") + kv.first.as<std::string>();
			}
			throw std::runtime_error("unknown field_pos " + fieldPos + " (known: " + names + ")");
		}
		const double fx = fp[0].as<double>();
		const double fy = fp[1].as<double>();
		st.f64FieldX = fx;
		st.f64FieldY = fy;

		// Floor top 1 cm under the field floor (z 0), walls, ceiling
		sdf.box("floor", 0.0, 0.0, -0.06, sx, sy, 0.1, cFloor);
		sdf.box("wall_xp", sx / 2.0 + wt / 2.0, 0.0, hz / 2.0, wt, sy + 2.0 * wt, hz, cWall);
		sdf.box("wall_xn", -sx / 2.0 - wt / 2.0, 0.0, hz / 2.0, wt, sy + 2.0 * wt, hz, cWall);
		sdf.box("wall_yp", 0.0, sy / 2.0 + wt / 2.0, hz / 2.0, sx, wt, hz, cWall);
		sdf.box("wall_yn", 0.0, -sy / 2.0 - wt / 2.0, hz / 2.0, sx, wt, hz, cWall);
		sdf.box("ceiling", 0.0, 0.0, hz + 0.1, sx + 2.0 * wt, sy + 2.0 * wt, 0.2, cCeil);

		// Truss grid and the lights
		const YAML::Node tr = root["truss"];
		if(tr && tr["spacing_x"].as<double>(0.0) > 0.0 && tr["spacing_y"].as<double>(0.0) > 0.0){
			const double th = tr["height"].as<double>(hz - 0.8);
			const double ts = tr["size"].as<double>(0.3);
			const double dx = tr["spacing_x"].as<double>();
			const double dy = tr["spacing_y"].as<double>();
			const double mg = tr["margin"].as<double>(3.0);
			const double ls = tr["light_size"].as<double>(0.3);
			const tColor cT = readColor(tr["color"], tColor{0.12, 0.12, 0.13});
			std::vector<double> xs;
			std::vector<double> ys;
			for(double x = -sx / 2.0 + mg; x <= sx / 2.0 - mg + 1e-6; x += dx){
				xs.push_back(x);
			}
			for(double y = -sy / 2.0 + mg; y <= sy / 2.0 - mg + 1e-6; y += dy){
				ys.push_back(y);
			}
			const double lenX = sx - 2.0 * mg;
			const double lenY = sy - 2.0 * mg;
			for(size_t i = 0; i < xs.size(); i++){
				sdf.box("truss_y" + std::to_string(i), xs[i], 0.0, th, ts, lenY, ts, cT);
				st.i32TrussBars++;
			}
			for(size_t j = 0; j < ys.size(); j++){
				sdf.box("truss_x" + std::to_string(j), 0.0, ys[j], th + ts, lenX, ts, ts, cT);
				st.i32TrussBars++;
			}
			for(size_t i = 0; i < xs.size(); i++){
				for(size_t j = 0; j < ys.size(); j++){
					sdf.box("light_" + std::to_string(i) + "_" + std::to_string(j), xs[i], ys[j], th - ts / 2.0 - ls / 2.0, ls, ls, ls, cT);
					st.i32Lights++;
				}
			}
		}

		// Stage on the -x short side
		double stX0 = 0.0, stX1 = 0.0, stY0 = 0.0, stY1 = 0.0;
		bool haveStage = false;
		const YAML::Node sg = root["stage"];
		if(sg && sg["enable"].as<bool>(true)){
			const double w = sg["width"].as<double>();
			const double d = sg["depth"].as<double>();
			const double h = sg["height"].as<double>();
			stX0 = -sx / 2.0;
			stX1 = stX0 + d;
			stY0 = -w / 2.0;
			stY1 = w / 2.0;
			haveStage = true;
			sdf.box("stage", (stX0 + stX1) / 2.0, 0.0, h / 2.0, d, w, h, readColor(sg["color"], tColor{0.2, 0.2, 0.24}));
		}
		const YAML::Node ba0 = root["barrier"];
		// Columns (off by default): grid, none near the field wall, extra positions
		const YAML::Node co = root["columns"];
		if(co && co["enabled"].as<bool>(true)){
			const double cs = co["size"].as<double>(0.6);
			const tColor cC = readColor(co["color"], cWall);
			const double sp = co["spacing"].as<double>(0.0);
			if(sp > 0.0){
				const double fh = ba0["field_half"].as<double>(5.6) + co["field_clearance"].as<double>(3.0) + cs / 2.0;
				for(int i = -static_cast<int>(sx / 2.0 / sp); i <= static_cast<int>(sx / 2.0 / sp); i++){
					for(int j = -static_cast<int>(sy / 2.0 / sp); j <= static_cast<int>(sy / 2.0 / sp); j++){
						const double cx = i * sp, cy = j * sp;
						if(std::abs(cx) > sx / 2.0 - cs || std::abs(cy) > sy / 2.0 - cs || (std::abs(cx - fx) < fh && std::abs(cy - fy) < fh)){
							continue;
						}
						sdf.box("column_" + std::to_string(st.i32Columns), cx, cy, hz / 2.0, cs, cs, hz, cC);
						st.i32Columns++;
					}
				}
			}
			if(co["positions"] && co["positions"].IsSequence()){
				for(const auto &p : co["positions"]){
					sdf.box("column_" + std::to_string(st.i32Columns), p[0].as<double>(), p[1].as<double>(), hz / 2.0, cs, cs, hz, cC);
					st.i32Columns++;
				}
			}
		}

		// Barrier ring round the field centre, the people stand on the same ring
		const double bHalf = ba0["field_half"].as<double>(5.6) + ba0["distance"].as<double>(2.0);
		const double bh = ba0["height"].as<double>(1.1);
		const double bt = ba0["thickness"].as<double>(0.1);
		const tColor cB = readColor(ba0["color"], tColor{0.85, 0.85, 0.2});
		if(ba0["enabled"].as<bool>(true)){
			sdf.box("barrier_xp", fx + bHalf, fy, bh / 2.0, bt, 2.0 * bHalf + bt, bh, cB);
			sdf.box("barrier_xn", fx - bHalf, fy, bh / 2.0, bt, 2.0 * bHalf + bt, bh, cB);
			sdf.box("barrier_yp", fx, fy + bHalf, bh / 2.0, 2.0 * bHalf + bt, bt, bh, cB);
			sdf.box("barrier_yn", fx, fy - bHalf, bh / 2.0, 2.0 * bHalf + bt, bt, bh, cB);
		}

		// Judge tables, field frame numbers
		const YAML::Node jt = root["judge_tables"];
		if(jt && jt["positions"] && jt["positions"].IsSequence()){
			const YAML::Node sz = jt["size"];
			const tColor cJ = readColor(jt["color"], tColor{0.45, 0.3, 0.18});
			for(const auto &p : jt["positions"]){
				sdf.box("judge_table_" + std::to_string(st.i32Tables), fx + p[0].as<double>(), fy + p[1].as<double>(), sz[2].as<double>() / 2.0,
					sz[0].as<double>(), sz[1].as<double>(), sz[2].as<double>(), cJ);
				st.i32Tables++;
			}
		}

		// People: round the barrier ring, row 1 and row 2 alternate
		const YAML::Node pe = root["people"];
		if(pe){
			const int n = pe["count"].as<int>(0);
			const int rows = pe["rows"].as<int>(1) >= 2 ? 2 : 1;
			const double ph = pe["height"].as<double>(1.7);
			const double pr = pe["radius"].as<double>(0.22);
			const double gap = pe["row_gap"].as<double>(0.8);
			const double pitch = pe["row_pitch"].as<double>(0.8);
			const int seed = pe["seed"].as<int>(0);
			const tColor cP = readColor(pe["color"], tColor{0.25, 0.35, 0.6});
			for(int i = 0; i < n; i++){
				const int row = i % rows;
				const double h = bHalf + bt / 2.0 + gap + row * pitch + pr;
				const double perimeter = 8.0 * h;
				// even spacing, a fixed shift from the seed and a half step on the second row
				const double shift = std::fmod(seed * 0.6180339887, 1.0) * perimeter / n;
				const double s = (static_cast<double>(i) + 0.5 * row) * perimeter / n + shift;
				double x, y;
				ringPoint(s, h, x, y);
				const double hx = fx + x;
				const double hy = fy + y;
				const bool outside = std::fabs(hx) > sx / 2.0 - pr - 0.3 || std::fabs(hy) > sy / 2.0 - pr - 0.3;
				const bool onStage = haveStage && hx < stX1 + pr + 0.3 && hy > stY0 - pr - 0.3 && hy < stY1 + pr + 0.3;
				if(outside || onStage){
					st.i32PeopleSkipped++;
					continue;
				}
				sdf.cylinder("person_" + std::to_string(st.i32People), hx, hy, ph / 2.0, pr, ph, cP);
				st.i32People++;
			}
		}

		// The field is at the world origin, so the hall model is shifted by the field position
		std::ostringstream out;
		out << "\t<!-- Diamond Hall (br_gz_hall_gen, " << yamlPath << ", field_pos " << fieldPos << "), static visuals, values are guesses -->\n"
			<< "\t<model name=\"diamond_hall\">\n\t\t<static>true</static>\n\t\t<pose>" << (-fx + 0.0) << " " << (-fy + 0.0) << " 0 0 0 0</pose>\n"
			<< "\t\t<link name=\"body\">\n" << sdf.str() << "\t\t</link>\n\t</model>\n";
		if(stat){
			*stat = st;
		}
		return out.str();
	}catch(const YAML::Exception &e){
		throw std::runtime_error("Bad hall config " + yamlPath + ": " + e.what());
	}
}

std::string br_gz_hallWorld(const std::string &fieldWorldText, const std::string &hallModel){
	const size_t pos = fieldWorldText.rfind("</world>");
	if(pos == std::string::npos){
		throw std::runtime_error("field world has no </world>");
	}
	return fieldWorldText.substr(0, pos) + "\n" + hallModel + "  " + fieldWorldText.substr(pos);
}
