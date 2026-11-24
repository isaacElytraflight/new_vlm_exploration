#include "explorer_mission/gt_navmesh_client.hpp"

#include <algorithm>
#include <chrono>
#include <cstring>
#include <sstream>
#include <string>

#if !defined(_WIN32)
#include <poll.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>
#endif

namespace explorer_mission
{
namespace
{

bool extractBool(const std::string & body, const char * key, bool * out)
{
  const std::string token = std::string("\"") + key + "\":";
  const auto pos = body.find(token);
  if (pos == std::string::npos) {
    return false;
  }
  auto rest = body.substr(pos + token.size());
  // Python json.dumps writes `"key": value` (space after the colon).
  rest.erase(0, rest.find_first_not_of(" \t"));
  if (rest.compare(0, 4, "true") == 0) {
    *out = true;
    return true;
  }
  if (rest.compare(0, 5, "false") == 0) {
    *out = false;
    return true;
  }
  return false;
}

bool extractDouble(const std::string & body, const char * key, double * out)
{
  const std::string token = std::string("\"") + key + "\":";
  const auto pos = body.find(token);
  if (pos == std::string::npos) {
    return false;
  }
  try {
    *out = std::stod(body.substr(pos + token.size()));
    return true;
  } catch (const std::exception &) {
    return false;
  }
}

}  // namespace

NavmeshQueryResult queryNavmeshOdom(
  const std::string & socket_path,
  double robot_x,
  double robot_y,
  double goal_x,
  double goal_y,
  int timeout_ms)
{
  NavmeshQueryResult result;
#if defined(_WIN32)
  (void)socket_path;
  (void)robot_x;
  (void)robot_y;
  (void)goal_x;
  (void)goal_y;
  (void)timeout_ms;
  result.error = "navmesh query is only available in the sim container";
  return result;
#else
  if (socket_path.empty()) {
    result.error = "empty habitat socket path";
    return result;
  }
  const int fd = ::socket(AF_UNIX, SOCK_STREAM, 0);
  if (fd < 0) {
    result.error = "socket() failed";
    return result;
  }
  sockaddr_un addr{};
  addr.sun_family = AF_UNIX;
  if (socket_path.size() >= sizeof(addr.sun_path)) {
    ::close(fd);
    result.error = "socket path too long";
    return result;
  }
  std::strncpy(addr.sun_path, socket_path.c_str(), sizeof(addr.sun_path) - 1);

  const auto deadline = std::chrono::steady_clock::now() +
    std::chrono::milliseconds(std::max(1, timeout_ms));
  if (::connect(fd, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) != 0) {
    ::close(fd);
    result.error = "connect failed";
    return result;
  }

  std::ostringstream req;
  req.setf(std::ios::fixed);
  req.precision(4);
  req << "{\"cmd\":\"find_path_odom\",\"robot_x\":" << robot_x
      << ",\"robot_y\":" << robot_y
      << ",\"goal_x\":" << goal_x
      << ",\"goal_y\":" << goal_y << "}\n";
  const std::string payload = req.str();
  if (::send(fd, payload.data(), payload.size(), 0) < 0) {
    ::close(fd);
    result.error = "send failed";
    return result;
  }

  std::string body;
  while (body.find('\n') == std::string::npos) {
    const auto left = std::chrono::duration_cast<std::chrono::milliseconds>(
      deadline - std::chrono::steady_clock::now()).count();
    if (left <= 0) {
      ::close(fd);
      result.error = "timeout";
      return result;
    }
    pollfd pfd{};
    pfd.fd = fd;
    pfd.events = POLLIN;
    const int pr = ::poll(&pfd, 1, static_cast<int>(left));
    if (pr <= 0) {
      ::close(fd);
      result.error = "timeout";
      return result;
    }
    char buf[1024];
    const ssize_t n = ::recv(fd, buf, sizeof(buf), 0);
    if (n <= 0) {
      break;
    }
    body.append(buf, static_cast<std::size_t>(n));
  }
  ::close(fd);

  bool ok = false;
  if (!extractBool(body, "ok", &ok) || !ok) {
    result.error = "habitat find_path_odom failed";
    return result;
  }
  extractBool(body, "reachable", &result.reachable);
  extractDouble(body, "geodesic_m", &result.geodesic_m);
  result.ok = true;
  return result;
#endif
}

}  // namespace explorer_mission
