// BR web app tests: static file lookup and path traversal
// Robot Club KMITL (RB27) BR team

#include <filesystem>
#include <fstream>

#include <unistd.h>

#include <gtest/gtest.h>

// our headers
#include "br_web/web_files.hpp"

namespace fs = std::filesystem;

class WebFiles : public ::testing::Test{
	protected:
		void SetUp() override{
			base = fs::temp_directory_path() / ("br_web_files_" + std::to_string(::getpid()));
			fs::remove_all(base);
			fs::create_directories(base / "web" / "vendor");
			fs::create_directories(base / "outside");
			std::ofstream(base / "web" / "index.html") << "<html>index</html>";
			std::ofstream(base / "web" / "vendor" / "a.js") << "var a;";
			std::ofstream(base / "outside" / "secret.txt") << "secret";
			fs::create_symlink(base / "outside" / "secret.txt", base / "web" / "leak.txt");
			fs::create_symlink(base / "outside", base / "web" / "leakdir");
			root = (base / "web").string();
		}
		void TearDown() override{
			fs::remove_all(base);
		}
		fs::path base;
		std::string root;
};

TEST_F(WebFiles, IndexAndSubfolder){
	tWebFile f = web_resolvePath(root, "/");
	ASSERT_EQ(f.eStatus, eWebFile::Ok);
	EXPECT_EQ(fs::path(f.sPath).filename(), "index.html");
	f = web_resolvePath(root, "/vendor/a.js");
	EXPECT_EQ(f.eStatus, eWebFile::Ok);
	EXPECT_EQ(web_mimeType(f.sPath), "application/javascript; charset=utf-8");
}

TEST_F(WebFiles, MissingIsNotFound){
	EXPECT_EQ(web_resolvePath(root, "/nope.html").eStatus, eWebFile::NotFound);
	EXPECT_EQ(web_resolvePath(root, "/vendor").eStatus, eWebFile::NotFound);
}

TEST_F(WebFiles, DotDotRejected){
	EXPECT_EQ(web_resolvePath(root, "/../outside/secret.txt").eStatus, eWebFile::Forbidden);
	EXPECT_EQ(web_resolvePath(root, "/vendor/../../outside/secret.txt").eStatus, eWebFile::Forbidden);
	EXPECT_EQ(web_resolvePath(root, "/..").eStatus, eWebFile::Forbidden);
}

TEST_F(WebFiles, EncodedDotDotRejected){
	EXPECT_EQ(web_resolvePath(root, "/%2e%2e/outside/secret.txt").eStatus, eWebFile::Forbidden);
	EXPECT_EQ(web_resolvePath(root, "/%2E%2E%2foutside/secret.txt").eStatus, eWebFile::Forbidden);
	EXPECT_EQ(web_resolvePath(root, "/vendor/%2e%2e/%2e%2e/outside/secret.txt").eStatus, eWebFile::Forbidden);
	EXPECT_EQ(web_resolvePath(root, "/%00").eStatus, eWebFile::Forbidden);
	EXPECT_EQ(web_resolvePath(root, "/%zz").eStatus, eWebFile::Forbidden);
	EXPECT_EQ(web_resolvePath(root, "/..%5coutside").eStatus, eWebFile::Forbidden);
}

TEST_F(WebFiles, AbsolutePathNeverEscapes){
	// the leading slash is the web root, /etc/passwd means web/etc/passwd which is not there
	EXPECT_NE(web_resolvePath(root, "/etc/passwd").eStatus, eWebFile::Ok);
	EXPECT_NE(web_resolvePath(root, "//etc/passwd").eStatus, eWebFile::Ok);
	EXPECT_NE(web_resolvePath(root, "/" + (base / "outside" / "secret.txt").string()).eStatus, eWebFile::Ok);
}

TEST_F(WebFiles, SymlinkOutsideRejected){
	EXPECT_EQ(web_resolvePath(root, "/leak.txt").eStatus, eWebFile::Forbidden);
	EXPECT_EQ(web_resolvePath(root, "/leakdir/secret.txt").eStatus, eWebFile::Forbidden);
}

TEST(WebUrlDecode, Basic){
	bool ok = false;
	EXPECT_EQ(web_urlDecode("a%20b%2Fc", ok), "a b/c");
	EXPECT_TRUE(ok);
	web_urlDecode("%4", ok);
	EXPECT_FALSE(ok);
}
