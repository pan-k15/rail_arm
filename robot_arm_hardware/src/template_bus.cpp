#include "robot_arm_hardware/template_bus.hpp"

#include <fcntl.h>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>
#include <utility>

namespace robot_arm_hardware
{
namespace
{
// TODO(actuators): set to true when every TODO in this file is done.
constexpr bool kProtocolImplemented = false;
}  // namespace

TemplateBus::TemplateBus(std::string can_interface)
: interface_(std::move(can_interface)) {}

TemplateBus::~TemplateBus() {close();}

bool TemplateBus::open(const std::vector<int> & can_ids, std::string & error)
{
  if (!kProtocolImplemented) {
    error = "the CAN protocol of the actuators is not implemented yet (src/template_bus.cpp)";
    return false;
  }
  can_ids_ = can_ids;
  close();
  socket_ = ::socket(PF_CAN, SOCK_RAW, CAN_RAW);
  ifreq request{};
  std::strncpy(request.ifr_name, interface_.c_str(), IFNAMSIZ - 1);
  sockaddr_can address{};
  address.can_family = AF_CAN;
  bool ok = socket_ >= 0 && ::ioctl(socket_, SIOCGIFINDEX, &request) == 0;
  address.can_ifindex = request.ifr_ifindex;
  ok = ok && ::bind(socket_, reinterpret_cast<sockaddr *>(&address), sizeof(address)) == 0 &&
    ::fcntl(socket_, F_SETFL, O_NONBLOCK) == 0;
  if (!ok) {
    error = "cannot open " + interface_ + ": " + std::strerror(errno);
    close();
  }
  return ok;
  // TODO(actuators): set each drive's own watchdog, so it engages its brake when commands stop.
}

void TemplateBus::close()
{
  if (socket_ >= 0) {
    ::close(socket_);
    socket_ = -1;
  }
}

// TODO(actuators): enable frame
bool TemplateBus::enable(std::size_t) {return false;}
// TODO(actuators): disable frame
bool TemplateBus::disable(std::size_t) {return false;}
// TODO(actuators): brake output frame, or a digital output
bool TemplateBus::set_brake(std::size_t, bool) {return false;}
// TODO(actuators): position + velocity + torque feed-forward frame
bool TemplateBus::send(std::size_t, const ActuatorCommand &) {return false;}
// TODO(actuators): read every waiting frame without blocking; set fresh only on axes that answered
bool TemplateBus::receive(std::vector<ActuatorState> &) {return false;}
// TODO(actuators): digital input of the homing switch. A broken wire must read as closed.
bool TemplateBus::homing_switch() {return true;}
}  // namespace robot_arm_hardware
