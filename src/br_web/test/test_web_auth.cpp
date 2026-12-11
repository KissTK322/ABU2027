// BR web app tests: PIN check and lockout
// Robot Club KMITL (RB27) BR team

#include <gtest/gtest.h>

// our headers
#include "br_web/web_auth.hpp"

TEST(WebAuth, RightPin){
	double now = 100.0;
	WebAuth auth("1234", [&now](){ return now; });
	std::string why;
	EXPECT_TRUE(auth.web_check("10.0.0.2", "1234", why));
	EXPECT_TRUE(why.empty());
}

TEST(WebAuth, WrongPinThenLockAfterFive){
	double now = 100.0;
	WebAuth auth("1234", [&now](){ return now; });
	std::string why;
	for(int i = 0; i < 4; i++){
		EXPECT_FALSE(auth.web_check("10.0.0.2", "0000", why));
		EXPECT_EQ(why, "bad_pin");
	}
	EXPECT_FALSE(auth.web_check("10.0.0.2", "0000", why));
	EXPECT_EQ(why, "locked");
	// locked: even the right PIN is refused
	EXPECT_FALSE(auth.web_check("10.0.0.2", "1234", why));
	EXPECT_EQ(why, "locked");
	// another phone is not affected
	EXPECT_TRUE(auth.web_check("10.0.0.3", "1234", why));
}

TEST(WebAuth, LockEndsAfter30Seconds){
	double now = 100.0;
	WebAuth auth("1234", [&now](){ return now; });
	std::string why;
	for(int i = 0; i < 5; i++){
		auth.web_check("10.0.0.2", "bad", why);
	}
	now += 29.0;
	EXPECT_FALSE(auth.web_check("10.0.0.2", "1234", why));
	EXPECT_EQ(why, "locked");
	now += 1.5;
	EXPECT_TRUE(auth.web_check("10.0.0.2", "1234", why));
	// the counter starts again from zero
	for(int i = 0; i < 4; i++){
		EXPECT_FALSE(auth.web_check("10.0.0.2", "bad", why));
		EXPECT_EQ(why, "bad_pin");
	}
}

TEST(WebAuth, RightPinClearsFailures){
	double now = 0.0;
	WebAuth auth("1234", [&now](){ return now; });
	std::string why;
	for(int i = 0; i < 4; i++){
		auth.web_check("10.0.0.2", "bad", why);
	}
	EXPECT_TRUE(auth.web_check("10.0.0.2", "1234", why));
	for(int i = 0; i < 4; i++){
		EXPECT_FALSE(auth.web_check("10.0.0.2", "bad", why));
		EXPECT_EQ(why, "bad_pin");
	}
}

TEST(WebAuth, EmptyPinIsNotATry){
	double now = 0.0;
	WebAuth auth("1234", [&now](){ return now; });
	std::string why;
	for(int i = 0; i < 20; i++){
		EXPECT_FALSE(auth.web_check("10.0.0.2", "", why));
		EXPECT_EQ(why, "bad_pin");
	}
	EXPECT_TRUE(auth.web_check("10.0.0.2", "1234", why));
}

TEST(WebAuth, ConstTimeEqual){
	EXPECT_TRUE(web_constTimeEqual("abc", "abc"));
	EXPECT_FALSE(web_constTimeEqual("abc", "abd"));
	EXPECT_FALSE(web_constTimeEqual("abc", "abcd"));
	EXPECT_FALSE(web_constTimeEqual("", "a"));
	EXPECT_TRUE(web_constTimeEqual("", ""));
}
