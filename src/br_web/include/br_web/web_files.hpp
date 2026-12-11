#ifndef BR_WEB_FILES_HPP
#define BR_WEB_FILES_HPP

// Static files under web/ with a path traversal check
// Robot Club KMITL (RB27) BR team

#include <string>

enum class eWebFile{
	Ok,
	Forbidden,		// tries to leave the web folder
	NotFound
};

struct tWebFile{
	eWebFile eStatus = eWebFile::NotFound;
	std::string sPath;			// canonical path, only when Ok
};

// "/a%2e%2e/x" style targets are decoded first, then the final path must stay under root
tWebFile web_resolvePath(const std::string &root, const std::string &urlPath);
std::string web_urlDecode(const std::string &in, bool &ok);
std::string web_mimeType(const std::string &path);
bool web_readFile(const std::string &path, std::string &out);

#endif
