#pragma once

namespace ocs2::controller_common
{

/**
 * Register the process-wide ROS 2 rcutils sink for ocs2::log channel messages.
 *
 * Severity is controlled with the standard ROS 2 logger hierarchy, e.g.
 * `--ros-args --log-level ocs2:=warn` (all channels) or `--log-level ocs2.cppad:=debug`.
 */
void installRos2LogSink();

}  // namespace ocs2::controller_common
