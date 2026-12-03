// The Windows harness appends the actual production ntpq_output function.
// Syscalls are mocked here; this validates cleanup, not Linux ABI or ntpd.
#include <atomic>
#include <cassert>
#include <cerrno>
#include <chrono>
#include <cstdlib>
#include <cstddef>
#include <stdexcept>
#include <string>
using pid_t=int;
using ssize_t=std::ptrdiff_t;
struct pollfd { int fd; short events; short revents; };
constexpr int O_CLOEXEC=1, O_WRONLY=2, F_SETFL=3, O_NONBLOCK=4;
constexpr int STDOUT_FILENO=1, STDERR_FILENO=2, POLLIN=1, WNOHANG=1, SIGKILL=9;
#define WIFEXITED(status) ((status)==0)
#define WEXITSTATUS(status) (status)
static bool killed=false;
static unsigned reads=0, closes=0;
int pipe2(int* fds,int) { fds[0]=3; fds[1]=4; return 0; }
pid_t fork() { return 42; }
int dup2(int,int) { return 0; }
int open(const char*,int) { return -1; }
int close(int) { ++closes; return 0; }
int execl(const char*,const char*,...) { return -1; }
int fcntl(int,int,int) { errno=EBADF; return -1; }
int poll(pollfd*,unsigned,int) { return 0; }
ssize_t read(int,void*,std::size_t) { ++reads; return 0; }
pid_t waitpid(pid_t child,int* status,int) { assert(child==42); *status=0; return child; }
int kill(pid_t child,int signal) { assert(child==42 && signal==SIGKILL); killed=true; return 0; }
std::string ntpq_output(const std::atomic<bool>&);
int main() {
  std::atomic<bool> stopping{false};
  bool threw=false;
  try { (void)ntpq_output(stopping); } catch(const std::runtime_error&) { threw=true; }
  assert(threw && killed && reads==0 && closes==2);
}
