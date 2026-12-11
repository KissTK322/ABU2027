// BR web app static file lookup
// Robot Club KMITL (RB27) BR team

#include <filesystem>
#include <fstream>
#include <sstream>

// our headers
#include "br_web/web_files.hpp"

namespace fs = std::filesystem;

std::string web_urlDecode(const std::string &in, bool &ok){
	std::string out;
	ok = true;
	for(size_t i = 0; i < in.size(); i++){
		if(in[i] == '%'){
			if(i + 2 >= in.size()){
				ok = false;
				return "";
			}
			auto hex = [](char c) -> int{
				if(c >= '0' && c <= '9') return c - '0';
				if(c >= 'a' && c <= 'f') return c - 'a' + 10;
				if(c >= 'A' && c <= 'F') return c - 'A' + 10;
				return -1;
			};
			int hi = hex(in[i + 1]), lo = hex(in[i + 2]);
			if(hi < 0 || lo < 0){
				ok = false;
				return "";
			}
			out.push_back(static_cast<char>(hi * 16 + lo));
			i += 2;
		}else{
			out.push_back(in[i]);
		}
	}
	return out;
}

tWebFile web_resolvePath(const std::string &root, const std::string &urlPath){
	tWebFile res;
	bool ok = false;
	std::string path = web_urlDecode(urlPath, ok);
	if(!ok || path.find('\0') != std::string::npos || path.find('\\') != std::string::npos){
		res.eStatus = eWebFile::Forbidden;
		return res;
	}
	// any ".." segment is refused, no matter where it would end up
	std::istringstream parts(path);
	std::string seg;
	while(std::getline(parts, seg, '/')){
		if(seg == ".."){
			res.eStatus = eWebFile::Forbidden;
			return res;
		}
	}
	size_t first = path.find_first_not_of('/');
	std::string rel = (first == std::string::npos) ? "" : path.substr(first);
	if(rel.empty() || rel.back() == '/'){
		rel += "index.html";
	}
	std::error_code ec;
	fs::path canonRoot = fs::weakly_canonical(fs::path(root), ec);
	if(ec){
		return res;
	}
	fs::path canon = fs::weakly_canonical(canonRoot / rel, ec);
	if(ec){
		return res;
	}
	// a symlink inside web/ that points outside shows up here
	auto mismatch = std::mismatch(canonRoot.begin(), canonRoot.end(), canon.begin(), canon.end());
	if(mismatch.first != canonRoot.end()){
		res.eStatus = eWebFile::Forbidden;
		return res;
	}
	if(!fs::is_regular_file(canon, ec)){
		return res;
	}
	res.eStatus = eWebFile::Ok;
	res.sPath = canon.string();
	return res;
}

std::string web_mimeType(const std::string &path){
	const std::string ext = fs::path(path).extension().string();
	if(ext == ".html") return "text/html; charset=utf-8";
	if(ext == ".js") return "application/javascript; charset=utf-8";
	if(ext == ".css") return "text/css; charset=utf-8";
	if(ext == ".json") return "application/json";
	if(ext == ".png") return "image/png";
	if(ext == ".jpg" || ext == ".jpeg") return "image/jpeg";
	if(ext == ".svg") return "image/svg+xml";
	if(ext == ".ico") return "image/x-icon";
	if(ext == ".txt") return "text/plain; charset=utf-8";
	return "application/octet-stream";
}

bool web_readFile(const std::string &path, std::string &out){
	std::ifstream f(path, std::ios::binary);
	if(!f){
		return false;
	}
	std::ostringstream ss;
	ss << f.rdbuf();
	out = ss.str();
	return true;
}
