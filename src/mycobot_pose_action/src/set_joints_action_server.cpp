#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <trajectory_msgs/msg/joint_trajectory.hpp>

#include <moveit/move_group_interface/move_group_interface.hpp>
#include <moveit/robot_state/robot_state.hpp>
#include <moveit_msgs/msg/move_it_error_codes.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include "mycobot_pose_action/action/set_joints.hpp"

namespace
{
double bounded_or_default(double value, double fallback, double min_value, double max_value)
{
  if (value <= 0.0) {
    return fallback;
  }
  return std::clamp(value, min_value, max_value);
}

int positive_or_default(int value, int fallback)
{
  return value > 0 ? value : fallback;
}

std::string nonempty_or_default(const std::string& value, const std::string& fallback)
{
  return value.empty() ? fallback : value;
}
}  // namespace

class SetJointsActionServer : public rclcpp::Node
{
public:
  using SetJoints = mycobot_pose_action::action::SetJoints;
  using GoalHandleSetJoints = rclcpp_action::ServerGoalHandle<SetJoints>;

  explicit SetJointsActionServer(const rclcpp::NodeOptions& options)
      : Node("set_joints_action_server", options)
  {
    default_planning_group_ = get_or_declare_parameter<std::string>("planning_group", "arm");
    default_execute_ = get_or_declare_parameter<bool>("execute", true);
    default_velocity_scaling_ = get_or_declare_parameter<double>("velocity_scaling", 0.3);
    default_acceleration_scaling_ = get_or_declare_parameter<double>("acceleration_scaling", 0.1);
    default_planning_time_ = get_or_declare_parameter<double>("planning_time", 5.0);
    default_planning_attempts_ = get_or_declare_parameter<int>("planning_attempts", 5);
    action_name_ = get_or_declare_parameter<std::string>("action_name", "set_joints");
  }

  void initialize()
  {
    RCLCPP_INFO(
        get_logger(),
        "Creating MoveIt interface for planning group '%s'",
        default_planning_group_.c_str());
    move_group_ = std::make_shared<moveit::planning_interface::MoveGroupInterface>(
        shared_from_this(), default_planning_group_);
    RCLCPP_INFO(get_logger(), "MoveIt interface ready for planning group '%s'", default_planning_group_.c_str());

    trajectory_pub_ = create_publisher<trajectory_msgs::msg::JointTrajectory>(
        "/arm_controller/joint_trajectory", 10);

    action_server_ = rclcpp_action::create_server<SetJoints>(
        this,
        action_name_,
        std::bind(&SetJointsActionServer::handle_goal, this, std::placeholders::_1, std::placeholders::_2),
        std::bind(&SetJointsActionServer::handle_cancel, this, std::placeholders::_1),
        std::bind(&SetJointsActionServer::handle_accepted, this, std::placeholders::_1));

    RCLCPP_INFO(get_logger(), "SetJoints action server ready on '%s'", action_name_.c_str());
  }

private:
  template <typename T>
  T get_or_declare_parameter(const std::string& name, const T& default_value)
  {
    T value{};
    if (has_parameter(name)) {
      get_parameter(name, value);
      return value;
    }
    return declare_parameter<T>(name, default_value);
  }

  rclcpp_action::GoalResponse handle_goal(
      const rclcpp_action::GoalUUID&,
      std::shared_ptr<const SetJoints::Goal> goal)
  {
    std::lock_guard<std::mutex> lock(goal_mutex_);
    if (goal_active_) {
      RCLCPP_WARN(get_logger(), "Rejecting SetJoints goal because another goal is active");
      return rclcpp_action::GoalResponse::REJECT;
    }
    if (goal->joint_values.empty()) {
      RCLCPP_WARN(get_logger(), "Rejecting SetJoints goal with empty joint_values");
      return rclcpp_action::GoalResponse::REJECT;
    }
    goal_active_ = true;
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  rclcpp_action::CancelResponse handle_cancel(const std::shared_ptr<GoalHandleSetJoints>)
  {
    RCLCPP_INFO(get_logger(), "Cancel requested for SetJoints goal");
    cancel_requested_.store(true);
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  void handle_accepted(const std::shared_ptr<GoalHandleSetJoints> goal_handle)
  {
    std::thread{std::bind(&SetJointsActionServer::execute_goal, this, goal_handle)}.detach();
  }

  void publish_feedback(
      const std::shared_ptr<GoalHandleSetJoints>& goal_handle,
      const std::string& state,
      double progress)
  {
    auto feedback = std::make_shared<SetJoints::Feedback>();
    feedback->state = state;
    feedback->progress = progress;
    goal_handle->publish_feedback(feedback);
    RCLCPP_INFO(get_logger(), "%s", state.c_str());
  }

  void finish_goal()
  {
    cancel_requested_.store(false);
    std::lock_guard<std::mutex> lock(goal_mutex_);
    goal_active_ = false;
  }

  void execute_trajectory_direct(const trajectory_msgs::msg::JointTrajectory& jt)
  {
    double duration = 0.0;
    if (!jt.points.empty()) {
      const auto& t = jt.points.back().time_from_start;
      duration = t.sec + t.nanosec * 1e-9;
    }
    trajectory_pub_->publish(jt);
    RCLCPP_INFO(get_logger(), "Trajectory published directly (%.1f s + 2.0 s buffer)", duration);
    std::this_thread::sleep_for(std::chrono::duration<double>(duration + 2.0));
  }

  void log_plan(const moveit::planning_interface::MoveGroupInterface::Plan& plan)
  {
    const auto& trajectory = plan.trajectory.joint_trajectory;
    RCLCPP_INFO(get_logger(), "Planned trajectory has %zu points", trajectory.points.size());
    if (trajectory.points.empty()) {
      return;
    }
    const auto& last_point = trajectory.points.back();
    for (std::size_t i = 0; i < trajectory.joint_names.size() && i < last_point.positions.size(); ++i) {
      RCLCPP_INFO(
          get_logger(),
          "Final trajectory %s = %.6f rad",
          trajectory.joint_names[i].c_str(),
          last_point.positions[i]);
    }
  }

  bool target_reached(
      const std::shared_ptr<moveit::planning_interface::MoveGroupInterface>& move_group,
      const std::string& planning_group,
      const std::vector<double>& joint_targets,
      double tolerance)
  {
    auto current_state = move_group->getCurrentState(2.0);
    if (!current_state) {
      RCLCPP_WARN(get_logger(), "Could not read current robot state while checking final joint target");
      return false;
    }

    std::vector<double> current_positions;
    current_state->copyJointGroupPositions(planning_group, current_positions);
    if (current_positions.size() != joint_targets.size()) {
      return false;
    }

    for (std::size_t i = 0; i < joint_targets.size(); ++i) {
      if (std::fabs(current_positions[i] - joint_targets[i]) > tolerance) {
        return false;
      }
    }
    return true;
  }

  void execute_goal(const std::shared_ptr<GoalHandleSetJoints> goal_handle)
  {
    auto result = std::make_shared<SetJoints::Result>();
    result->success = false;
    result->moveit_error_code = moveit_msgs::msg::MoveItErrorCodes::FAILURE;

    const auto goal = goal_handle->get_goal();
    const std::string planning_group = nonempty_or_default(goal->planning_group, default_planning_group_);
    const bool execute_motion = goal->execute;
    const double velocity_scaling = bounded_or_default(
        goal->velocity_scaling, default_velocity_scaling_, 0.001, 1.0);
    const double acceleration_scaling = bounded_or_default(
        goal->acceleration_scaling, default_acceleration_scaling_, 0.001, 1.0);
    const double planning_time = bounded_or_default(goal->planning_time, default_planning_time_, 0.1, 120.0);
    const int planning_attempts = positive_or_default(goal->planning_attempts, default_planning_attempts_);

    try {
      std::lock_guard<std::mutex> commander_lock(commander_mutex_);
      publish_feedback(goal_handle, "Using MoveIt interface", 0.05);
      if (planning_group != default_planning_group_) {
        result->message = "SetJoints server was initialized for a different planning group";
        result->moveit_error_code = moveit_msgs::msg::MoveItErrorCodes::INVALID_GROUP_NAME;
        RCLCPP_ERROR(
            get_logger(),
            "%s: requested '%s', available '%s'",
            result->message.c_str(),
            planning_group.c_str(),
            default_planning_group_.c_str());
        goal_handle->abort(result);
        finish_goal();
        return;
      }
      auto move_group = move_group_;
      move_group->setMaxVelocityScalingFactor(velocity_scaling);
      move_group->setMaxAccelerationScalingFactor(acceleration_scaling);
      move_group->setPlanningTime(planning_time);
      move_group->setNumPlanningAttempts(planning_attempts);
      move_group->setStartStateToCurrentState();

      const std::vector<std::string> joint_names = move_group->getJointNames();
      if (goal->joint_values.size() != joint_names.size()) {
        result->message = "Joint target size does not match planning group";
        result->moveit_error_code = moveit_msgs::msg::MoveItErrorCodes::INVALID_GOAL_CONSTRAINTS;
        RCLCPP_ERROR(
            get_logger(),
            "%s: got %zu values for %zu joints",
            result->message.c_str(),
            goal->joint_values.size(),
            joint_names.size());
        goal_handle->abort(result);
        finish_goal();
        return;
      }

      std::vector<double> joint_targets;
      joint_targets.reserve(joint_names.size());
      for (std::size_t i = 0; i < joint_names.size(); ++i) {
        joint_targets.push_back(goal->joint_values[i]);
        RCLCPP_INFO(get_logger(), "Joint target %s = %.6f rad", joint_names[i].c_str(), goal->joint_values[i]);
      }

      if (goal_handle->is_canceling() || cancel_requested_.load()) {
        result->message = "Canceled before planning";
        goal_handle->canceled(result);
        finish_goal();
        return;
      }

      publish_feedback(goal_handle, "Planning joint target", 0.25);
      auto target_state = move_group->getCurrentState(2.0);
      if (!target_state) {
        result->message = "Could not read current robot state";
        result->moveit_error_code = moveit_msgs::msg::MoveItErrorCodes::START_STATE_INVALID;
        goal_handle->abort(result);
        finish_goal();
        return;
      }
      target_state->setJointGroupPositions(planning_group, joint_targets);
      target_state->update();

      const bool target_ok = move_group->setJointValueTarget(*target_state);
      if (!target_ok) {
        result->message = "Joint target rejected by MoveIt";
        result->moveit_error_code = moveit_msgs::msg::MoveItErrorCodes::INVALID_GOAL_CONSTRAINTS;
        goal_handle->abort(result);
        finish_goal();
        return;
      }

      if (!execute_motion) {
        moveit::planning_interface::MoveGroupInterface::Plan plan;
        const auto plan_code = move_group->plan(plan);
        result->moveit_error_code = plan_code.val;
        log_plan(plan);
        if (plan_code != moveit::core::MoveItErrorCode::SUCCESS) {
          result->message = "Joint planning failed";
          goal_handle->abort(result);
          finish_goal();
          return;
        }
        result->success = true;
        result->message = "Planning succeeded; execution disabled";
        publish_feedback(goal_handle, result->message, 1.0);
        goal_handle->succeed(result);
        finish_goal();
        return;
      }

      if (goal_handle->is_canceling() || cancel_requested_.load()) {
        result->message = "Canceled before execution";
        goal_handle->canceled(result);
        finish_goal();
        return;
      }

      publish_feedback(goal_handle, "Planning trajectory for execution", 0.5);
      moveit::planning_interface::MoveGroupInterface::Plan exec_plan;
      const auto exec_plan_code = move_group->plan(exec_plan);
      result->moveit_error_code = exec_plan_code.val;
      if (exec_plan_code != moveit::core::MoveItErrorCode::SUCCESS) {
        result->message = "Joint planning failed before execution";
        goal_handle->abort(result);
        finish_goal();
        return;
      }
      log_plan(exec_plan);

      publish_feedback(goal_handle, "Executing trajectory", 0.75);
      execute_trajectory_direct(exec_plan.trajectory.joint_trajectory);
      result->success = true;
      result->moveit_error_code = moveit_msgs::msg::MoveItErrorCodes::SUCCESS;
      result->message = "Motion executed successfully";
      if (!target_reached(move_group, planning_group, joint_targets, 0.05)) {
        RCLCPP_WARN(get_logger(), "Joints may not have reached target after execution");
      }

      publish_feedback(goal_handle, result->message, 1.0);
      goal_handle->succeed(result);
    } catch (const std::exception& ex) {
      result->message = std::string("SetJoints exception: ") + ex.what();
      RCLCPP_ERROR(get_logger(), "%s", result->message.c_str());
      goal_handle->abort(result);
    }

    finish_goal();
  }

  rclcpp_action::Server<SetJoints>::SharedPtr action_server_;
  rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr trajectory_pub_;
  std::mutex goal_mutex_;
  std::mutex commander_mutex_;
  bool goal_active_{false};
  std::atomic_bool cancel_requested_{false};
  std::shared_ptr<moveit::planning_interface::MoveGroupInterface> move_group_;

  std::string default_planning_group_;
  bool default_execute_;
  double default_velocity_scaling_;
  double default_acceleration_scaling_;
  double default_planning_time_;
  int default_planning_attempts_;
  std::string action_name_;
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<SetJointsActionServer>(
      rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));
  node->initialize();
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
