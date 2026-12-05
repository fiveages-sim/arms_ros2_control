#include "ocs2_controller_common/reference/HomeJointReferenceManager.h"

#include <fstream>
#include <sstream>
#include <string_view>
#include <utility>

#include <rclcpp/logging.hpp>

namespace ocs2::controller_common {

namespace {
constexpr char kReferenceLogFormat[] =
    "\n------------------------------------------------------------\n"
    "HOME joint reference enabled=%s; %s\n"
    "------------------------------------------------------------";

std::string makeLimitValidationContext(const std::string& source) {
    const std::string label = source.empty() ? "home_1" : source;
    return "HOME joint reference (" + label + ", planning URDF)";
}
}

const std::vector<double> HomeJointReferenceManager::kEmpty{};

void HomeJointReferenceManager::logAppliedReference(const rclcpp::Logger& logger, bool enabled,
                                                    const std::vector<double>& joints, bool reset) {
    std::ostringstream description;
    if (reset) {
        description << "reset to home_1";
    } else if (source_ == "home_joint_reference") {
        description << "source=home_joint_reference (explicit vector)";
    } else {
        description << "source=" << source_ << " (home_joint_reference unset, id="
                    << resolved_id_ << ')';
    }
    description << "\n  q_home (rad):";
    std::string_view previous_group;
    for (size_t i = 0; i < joints.size(); ++i) {
        const std::string_view name = expected_joint_names_.at(i);
        const auto suffix = name.find("_joint");
        const auto group = suffix == std::string_view::npos ? name : name.substr(0, suffix);
        if (i == 0 || group != previous_group) {
            description << "\n    " << group << ':';
            previous_group = group;
        }
        description << "  " << (suffix == std::string_view::npos ? name : name.substr(suffix + 1))
                    << '=' << joints[i];
    }
    std::lock_guard<std::mutex> lock(applied_log_mutex_);
    applied_description_ = description.str();
    RCLCPP_INFO(logger, kReferenceLogFormat,
                enabled ? "true" : "false", applied_description_.c_str());
}

void HomeJointReferenceManager::logReferenceEnabled(const rclcpp::Logger& logger) const {
    std::lock_guard<std::mutex> lock(applied_log_mutex_);
    RCLCPP_INFO(logger, kReferenceLogFormat, "true", applied_description_.c_str());
}

void HomeJointReferenceManager::setExpectedJointNames(std::vector<std::string> joint_names) {
    expected_joint_names_ = std::move(joint_names);
}

void HomeJointReferenceManager::setHomeConfigurations(
    std::vector<std::vector<double>> home_configs) {
    home_configs_ = std::move(home_configs);
    if (hasHome1()) {
        session_joints_ = home_configs_[0];
        source_ = "home_1";
    } else {
        session_joints_.clear();
        source_ = "home_1";
    }
}

bool HomeJointReferenceManager::hasHome1() const {
    return !home_configs_.empty() && !home_configs_[0].empty();
}

const std::vector<double>& HomeJointReferenceManager::home1Joints() const {
    return hasHome1() ? home_configs_[0] : kEmpty;
}

void HomeJointReferenceManager::updateJointLimitsFromURDF(
    const std::string& robot_description,
    const std::vector<std::string>& joint_names,
    const rclcpp::Logger& logger) {
    expected_joint_names_ = joint_names;
    std::lock_guard<std::mutex> lock(limits_mutex_);
    joint_limits_ =
        std::make_unique<arms_controller_common::JointLimitsManager>(logger);
    joint_limits_->parseFromURDF(robot_description, joint_names);
}

bool HomeJointReferenceManager::loadJointLimitsFromUrdfFile(
    const std::string& urdf_path,
    const std::vector<std::string>& joint_names,
    const rclcpp::Logger& logger) {
    expected_joint_names_ = joint_names;

    std::ifstream input(urdf_path);
    if (!input) {
        std::lock_guard<std::mutex> lock(limits_mutex_);
        joint_limits_.reset();
        RCLCPP_ERROR(logger,
                     "HOME joint reference: failed to open planning URDF '%s'",
                     urdf_path.c_str());
        return false;
    }

    std::ostringstream buffer;
    buffer << input.rdbuf();
    const std::string urdf_content = buffer.str();
    if (urdf_content.empty()) {
        std::lock_guard<std::mutex> lock(limits_mutex_);
        joint_limits_.reset();
        RCLCPP_ERROR(logger,
                     "HOME joint reference: planning URDF '%s' is empty",
                     urdf_path.c_str());
        return false;
    }

    auto limits = std::make_unique<arms_controller_common::JointLimitsManager>(logger);
    const size_t limits_count = limits->parseFromURDF(urdf_content, joint_names);

    bool all_continuous = !joint_names.empty();
    for (const auto& name : joint_names) {
        if (limits->getJointMotionType(name) !=
            arms_controller_common::JointMotionType::CONTINUOUS) {
            all_continuous = false;
            break;
        }
    }

    std::lock_guard<std::mutex> lock(limits_mutex_);
    if (limits_count == 0 && !all_continuous) {
        joint_limits_.reset();
        RCLCPP_ERROR(logger,
                     "HOME joint reference: failed to parse joint limits from planning URDF '%s'",
                     urdf_path.c_str());
        return false;
    }

    joint_limits_ = std::move(limits);
    return true;
}

bool HomeJointReferenceManager::hasJointLimits() const {
    std::lock_guard<std::mutex> lock(limits_mutex_);
    return joint_limits_ != nullptr;
}

bool HomeJointReferenceManager::acceptJointVector(const std::vector<double>& joints,
                                                  const char* label,
                                                  const rclcpp::Logger& logger) const {
    if (expected_joint_names_.empty()) {
        return true;  // joint list not known yet; validateAgainstJointLimits still gates apply
    }
    if (joints.size() != expected_joint_names_.size()) {
        RCLCPP_ERROR(logger,
                     "HOME joint reference rejected: %s has %zu joints, expected %zu "
                     "(same order/count as controller 'joints')",
                     label != nullptr ? label : "vector", joints.size(),
                     expected_joint_names_.size());
        return false;
    }
    return true;
}

bool HomeJointReferenceManager::acceptLimitsIfReady(
    const std::vector<double>& joints, const std::string& source,
    const rclcpp::Logger& /*logger*/) const {
    std::lock_guard<std::mutex> lock(limits_mutex_);
    if (!joint_limits_ || expected_joint_names_.empty()) {
        return true;
    }
    return joint_limits_->validatePositions(
        expected_joint_names_, joints, makeLimitValidationContext(source));
}

bool HomeJointReferenceManager::validateAgainstJointLimits(
    const std::vector<double>& home_joints,
    const std::vector<std::string>& joint_names,
    const rclcpp::Logger& logger,
    const std::string& source_override) const {
    const std::string context =
        makeLimitValidationContext(source_override.empty() ? source_ : source_override);
    if (home_joints.size() != joint_names.size()) {
        RCLCPP_ERROR(logger,
                     "%s rejected: got %zu joints, expected %zu "
                     "(same order/count as controller 'joints')",
                     context.c_str(), home_joints.size(), joint_names.size());
        return false;
    }

    std::lock_guard<std::mutex> lock(limits_mutex_);
    if (!joint_limits_) {
        RCLCPP_ERROR(logger, "%s rejected: planning URDF joint limits are not ready",
                     context.c_str());
        return false;
    }
    return joint_limits_->validatePositions(joint_names, home_joints, context);
}

bool HomeJointReferenceManager::resolve(const std::vector<double>& explicit_ref, int id,
                                        const rclcpp::Logger& logger, bool log_result,
                                        bool check_limits) {
    if (!hasHome1()) {
        session_joints_.clear();
        source_ = "home_1";
        if (log_result) {
            RCLCPP_WARN(logger, "HOME joint reference: no home_1 configured; session cleared");
        }
        return true;
    }

    std::vector<double> candidate;
    std::string candidate_source;

    if (!explicit_ref.empty()) {
        candidate = explicit_ref;
        candidate_source = "home_joint_reference";
    } else if (id >= 1) {
        const size_t index = static_cast<size_t>(id - 1);
        if (index >= home_configs_.size() || home_configs_[index].empty()) {
            RCLCPP_ERROR(logger,
                         "HOME joint reference rejected: home_joint_reference_id=%d has no "
                         "matching home_%d",
                         id, id);
            return false;
        }
        candidate = home_configs_[index];
        candidate_source = "home_" + std::to_string(id);
    } else if (id < 0) {
        RCLCPP_ERROR(logger,
                     "HOME joint reference rejected: home_joint_reference_id=%d is invalid "
                     "(use 0 for home_1, or 1..N for home_N)",
                     id);
        return false;
    } else {
        candidate = home_configs_[0];
        candidate_source = "home_1";
    }

    if (!acceptJointVector(candidate, candidate_source.c_str(), logger)) {
        return false;
    }
    if (check_limits && !acceptLimitsIfReady(candidate, candidate_source, logger)) {
        return false;
    }

    session_joints_ = std::move(candidate);
    source_ = std::move(candidate_source);
    resolved_id_ = id;

    if (log_result) {
        RCLCPP_INFO(logger,
                    "HOME joint reference preset updated: source=%s, joints=%zu, "
                    "home_joint_reference_id=%d, explicit_vector=%s "
                    "(live-applied if OCS2 is active; otherwise on next enter)",
                    source_.c_str(), session_joints_.size(), id,
                    explicit_ref.empty() ? "empty" : "set");
    }
    return true;
}

void HomeJointReferenceManager::refreshFromParameters(
    const rclcpp_lifecycle::LifecycleNode::SharedPtr& node) {
    if (!node) {
        session_joints_.clear();
        source_ = "home_1";
        return;
    }

    std::vector<double> explicit_ref;
    int id = 0;
    if (node->has_parameter("home_joint_reference")) {
        explicit_ref = node->get_parameter("home_joint_reference").as_double_array();
    }
    if (node->has_parameter("home_joint_reference_id")) {
        id = static_cast<int>(node->get_parameter("home_joint_reference_id").as_int());
    }
    // Defer planning URDF limit rejection to validateAgainstJointLimits() at apply time so
    // an out-of-limits home_1 / home_N / home_joint_reference is rejected outright rather than
    // silently falling back to another home preset or rewriting user parameters.
    if (resolve(explicit_ref, id, node->get_logger(), /*log_result=*/false,
                /*check_limits=*/false)) {
        return;
    }
    // Structurally invalid preset (missing home_N, negative id, or wrong joint count):
    // clear session so the caller disables HOME joint reference without substituting home_1.
    session_joints_.clear();
    if (!explicit_ref.empty()) {
        source_ = "home_joint_reference";
    } else if (id != 0) {
        source_ = "home_" + std::to_string(id);
    } else {
        source_ = "home_1";
    }
    resolved_id_ = id;
}

HomeJointReferenceParamUpdate HomeJointReferenceManager::handleParameterUpdates(
    const rclcpp_lifecycle::LifecycleNode::SharedPtr& node,
    const std::vector<rclcpp::Parameter>& updates) {
    HomeJointReferenceParamUpdate out;
    if (!node) {
        return out;
    }

    std::vector<double> explicit_ref;
    int id = 0;
    if (node->has_parameter("home_joint_reference")) {
        explicit_ref = node->get_parameter("home_joint_reference").as_double_array();
    }
    if (node->has_parameter("home_joint_reference_id")) {
        id = static_cast<int>(node->get_parameter("home_joint_reference_id").as_int());
    }

    for (const auto& param : updates) {
        if (param.get_name() == "home_joint_reference") {
            out.touched = true;
            explicit_ref = param.as_double_array();
            RCLCPP_INFO(node->get_logger(),
                        "Parameter home_joint_reference changed (%zu joints)",
                        explicit_ref.size());
        } else if (param.get_name() == "home_joint_reference_id") {
            out.touched = true;
            id = static_cast<int>(param.as_int());
            RCLCPP_INFO(node->get_logger(),
                        "Parameter home_joint_reference_id changed to %d", id);
        }
    }

    if (!out.touched) {
        return out;
    }

    if (!resolve(explicit_ref, id, node->get_logger(), /*log_result=*/true,
                 /*check_limits=*/true)) {
        out.rejected = true;
        out.reason =
            "invalid home_joint_reference / home_joint_reference_id "
            "(missing home_N, joint count, or planning URDF limits); "
            "parameter change rejected, previous value kept";
        RCLCPP_ERROR(node->get_logger(), "%s", out.reason.c_str());
    }
    return out;
}

}  // namespace ocs2::controller_common
