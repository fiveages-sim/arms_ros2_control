#include "ocs2_controller_common/logging/Ros2LogBridge.h"

#include <ocs2_core/misc/Log.h>
#include <rcutils/logging.h>

#include <array>
#include <cstring>
#include <mutex>
#include <string>
#include <string_view>

namespace ocs2::controller_common
{
namespace
{

int toRcutilsSeverity(ocs2::log::SeverityLevel level)
{
  switch (level) {
    case ocs2::log::SeverityLevel::DEBUG:
      return RCUTILS_LOG_SEVERITY_DEBUG;
    case ocs2::log::SeverityLevel::INFO:
      return RCUTILS_LOG_SEVERITY_INFO;
    case ocs2::log::SeverityLevel::WARNING:
      return RCUTILS_LOG_SEVERITY_WARN;
    case ocs2::log::SeverityLevel::ERROR:
      return RCUTILS_LOG_SEVERITY_ERROR;
    case ocs2::log::SeverityLevel::OFF:
      return RCUTILS_LOG_SEVERITY_FATAL;
  }
  return RCUTILS_LOG_SEVERITY_INFO;
}

template <typename Fn>
decltype(auto) withNullTerminated(std::string_view sv, Fn && fn)
{
  constexpr std::size_t kStackCap = 128;
  if (sv.size() < kStackCap) {
    std::array<char, kStackCap> buf{};
    if (!sv.empty()) {
      std::memcpy(buf.data(), sv.data(), sv.size());
    }
    buf[sv.size()] = '\0';
    return fn(buf.data());
  }
  std::string owned(sv);
  return fn(owned.c_str());
}

}  // namespace

void installRos2LogSink()
{
  static std::once_flag once;
  std::call_once(once, []() {
    auto filter = [](ocs2::log::SeverityLevel level, std::string_view channel) -> bool {
      if (level == ocs2::log::SeverityLevel::OFF) {
        return false;
      }
      const int sev = toRcutilsSeverity(level);
      return withNullTerminated(channel, [sev](const char * name) {
        return rcutils_logging_logger_is_enabled_for(name, sev);
      });
    };

    auto sink = [](ocs2::log::SeverityLevel level, std::string_view channel,
                   std::string_view message) {
      if (level == ocs2::log::SeverityLevel::OFF || message.empty()) {
        return;
      }
      const int sev = toRcutilsSeverity(level);
      withNullTerminated(channel, [sev, message](const char * name) {
        rcutils_log(nullptr, sev, name, "%.*s", static_cast<int>(message.size()), message.data());
      });
    };

    ocs2::log::setSink(std::move(sink), std::move(filter));
  });
}

}  // namespace ocs2::controller_common
