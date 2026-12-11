// BR web app fork server: starts the launch profile processes for the web server
// Robot Club KMITL (RB27) BR team

#include <cerrno>
#include <csignal>
#include <cstdint>
#include <cstring>
#include <string>

#include <fcntl.h>
#include <poll.h>
#include <sys/resource.h>
#include <sys/socket.h>
#include <sys/wait.h>
#include <unistd.h>

// our headers
#include "br_web/web_forkserver.hpp"

#define WEB_FORK_POLL_MIL 100		// 100 millisec: the helper looks for ended children
#define WEB_FORK_MAX_REQ 65536

// helper -> server, 12 bytes
struct tForkMsg{
	int32_t i32Type;		// 1 = spawned (pid, -1 on error), 2 = ended (pid, exit code)
	int32_t i32Pid;
	int32_t i32Code;
};

static bool web_writeAll(int fd, const void *buf, size_t len){
	const char *p = static_cast<const char *>(buf);
	while(len > 0){
		ssize_t n = write(fd, p, len);
		if(n < 0){
			if(errno == EINTR){
				continue;
			}
			return false;
		}
		p += n;
		len -= static_cast<size_t>(n);
	}
	return true;
}

static bool web_readAll(int fd, void *buf, size_t len){
	char *p = static_cast<char *>(buf);
	while(len > 0){
		ssize_t n = read(fd, p, len);
		if(n < 0 && errno == EINTR){
			continue;
		}
		if(n <= 0){
			return false;
		}
		p += n;
		len -= static_cast<size_t>(n);
	}
	return true;
}

static pid_t web_forkChild(const std::string &logPath, const std::string &command, const std::string &homeDir){
	int logFd = open(logPath.c_str(), O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
	if(logFd >= 0){
		const std::string head = "$ " + command + "\n";
		if(write(logFd, head.data(), head.size()) < 0){
			// the log line is only for the reader, the start goes on
		}
	}
	pid_t pid = fork();
	if(pid == 0){
		setsid();
		sigset_t none;
		sigemptyset(&none);
		sigprocmask(SIG_SETMASK, &none, nullptr);
		signal(SIGINT, SIG_DFL);
		signal(SIGTERM, SIG_DFL);
		signal(SIGPIPE, SIG_DFL);
		int nullFd = open("/dev/null", O_RDONLY);
		if(nullFd >= 0){
			dup2(nullFd, 0);
		}
		if(logFd >= 0){
			dup2(logFd, 1);
			dup2(logFd, 2);
		}
		if(chdir(homeDir.c_str()) != 0){
			// stay where we are
		}
		execl("/bin/bash", "bash", "-c", command.c_str(), static_cast<char *>(nullptr));
		_exit(127);
	}
	if(logFd >= 0){
		close(logFd);
	}
	return pid;
}

// Helper process main loop, never returns. Request: u32 length, then
// "name\0logPath\0homeDir\0command"
[[noreturn]] static void web_helperLoop(int fd){
	// Ctrl-C reaches the whole foreground group: server stops the profiles, helper must live
	// longer
	signal(SIGINT, SIG_IGN);
	signal(SIGTERM, SIG_IGN);
	signal(SIGPIPE, SIG_IGN);
	while(true){
		struct pollfd pfd;
		pfd.fd = fd;
		pfd.events = POLLIN;
		pfd.revents = 0;
		int ready = poll(&pfd, 1, WEB_FORK_POLL_MIL);
		if(ready > 0){
			if(pfd.revents & POLLIN){
				uint32_t len = 0;
				if(!web_readAll(fd, &len, sizeof(len)) || len > WEB_FORK_MAX_REQ){
					_exit(0);
				}
				std::string req(len, '\0');
				if(len > 0 && !web_readAll(fd, &req[0], len)){
					_exit(0);
				}
				// fields in order: name, logPath, homeDir, command
				std::string field[4];
				size_t pos = 0;
				for(int i = 0; i < 4; i++){
					size_t end = (i < 3) ? req.find('\0', pos) : req.size();
					if(end == std::string::npos){
						end = req.size();
					}
					field[i] = req.substr(pos, end - pos);
					pos = end + 1;
				}
				tForkMsg reply = {1, static_cast<int32_t>(web_forkChild(field[1], field[3], field[2])), 0};
				if(!web_writeAll(fd, &reply, sizeof(reply))){
					_exit(0);
				}
			}else{
				_exit(0);		// server closed the socket
			}
		}else if(ready < 0 && errno != EINTR){
			_exit(0);
		}
		int status = 0;
		pid_t got;
		while((got = waitpid(-1, &status, WNOHANG)) > 0){
			tForkMsg ended = {2, static_cast<int32_t>(got), WIFEXITED(status) ? WEXITSTATUS(status) : 128 + WTERMSIG(status)};
			if(!web_writeAll(fd, &ended, sizeof(ended))){
				_exit(0);
			}
		}
	}
}

WebForkServer *WebForkServer::web_create(){
	int sv[2];
	if(socketpair(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0, sv) != 0){
		return nullptr;
	}
	pid_t pid = fork();
	if(pid < 0){
		close(sv[0]);
		close(sv[1]);
		return nullptr;
	}
	if(pid == 0){
		close(sv[0]);
		web_helperLoop(sv[1]);
	}
	close(sv[1]);
	return new WebForkServer(sv[0], pid);
}

WebForkServer::WebForkServer(int fd, pid_t helper) : i32Fd(fd), helperPid(helper){
}

WebForkServer::~WebForkServer(){
	close(i32Fd);
	int status = 0;
	waitpid(helperPid, &status, 0);
}

bool WebForkServer::readFull(void *buf, size_t len, bool wait){
	char *p = static_cast<char *>(buf);
	size_t got = 0;
	while(got < len){
		ssize_t n = recv(i32Fd, p + got, len - got, (wait || got > 0) ? 0 : MSG_DONTWAIT);
		if(n < 0 && errno == EINTR){
			continue;
		}
		if(n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK) && got == 0){
			return false;
		}
		if(n <= 0){
			if(n == 0 || errno != EAGAIN){
				bHelperGone = true;
			}
			return false;
		}
		got += static_cast<size_t>(n);
	}
	return true;
}

// Takes every message the helper sent. wait = block for one spawn reply (returns after
// it)
void WebForkServer::drain(bool wait){
	tForkMsg msg;
	while(readFull(&msg, sizeof(msg), wait)){
		if(msg.i32Type == 2){
			mExited[msg.i32Pid] = msg.i32Code;
			continue;
		}
		if(wait){
			mExited[-1] = msg.i32Pid;		// the reply of the spawn request, taken by web_spawn
			return;
		}
	}
}

pid_t WebForkServer::web_spawn(const std::string &name, const std::string &command, const std::string &logPath,
		const std::string &homeDir){
	std::lock_guard<std::mutex> lock(mtx);
	if(bHelperGone){
		return -1;
	}
	std::string req = name;
	req.push_back('\0');
	req += logPath;
	req.push_back('\0');
	req += homeDir;
	req.push_back('\0');
	req += command;
	const uint32_t len = static_cast<uint32_t>(req.size());
	if(len > WEB_FORK_MAX_REQ || !web_writeAll(i32Fd, &len, sizeof(len)) || !web_writeAll(i32Fd, req.data(), req.size())){
		bHelperGone = true;
		return -1;
	}
	mExited.erase(-1);
	drain(true);
	auto it = mExited.find(-1);
	if(it == mExited.end()){
		return -1;
	}
	pid_t pid = it->second;
	mExited.erase(it);
	mExited.erase(pid);		// a reused pid must not look ended
	return pid;
}

int WebForkServer::web_poll(pid_t pid, int &code){
	std::lock_guard<std::mutex> lock(mtx);
	drain(false);
	auto it = mExited.find(pid);
	if(it != mExited.end()){
		code = it->second;
		return 1;
	}
	return bHelperGone ? -1 : 0;
}
