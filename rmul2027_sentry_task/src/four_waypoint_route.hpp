#pragma once

#include <array>
#include <cmath>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>

#include "behaviortree_cpp_v3/action_node.h"
#include "behaviortree_cpp_v3/bt_factory.h"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

namespace rmul2027
{

struct Waypoint
{
  double x = 0.0;
  double y = 0.0;
  double yaw = 0.0;
};

class WaypointAction
{
  using Navigate = nav2_msgs::action::NavigateToPose;
  using Client = rclcpp_action::Client<Navigate>;

public:
  WaypointAction(Client::SharedPtr client, rclcpp::Clock::SharedPtr clock, rclcpp::Logger logger)
  : client_(client), clock_(clock), logger_(logger) {}

  using Status = BT::NodeStatus;

  Status tick(const std::string & label, const Waypoint & waypoint)
  {
    if (flight_) {
      if (!flight_->success.has_value()) {
        return Status::RUNNING;
      }
      const auto status = *flight_->success ? Status::SUCCESS : Status::FAILURE;
      flight_.reset();
      return status;
    }

    if (!client_->action_server_is_ready()) {
      RCLCPP_WARN_THROTTLE(logger_, *clock_, 5000, "等待四点路线的导航动作服务");
      return Status::RUNNING;
    }

    send(label, waypoint);
    return Status::RUNNING;
  }

  void cancel()
  {
    if (!flight_ || flight_->success.has_value() || flight_->stop_requested) {
      return;
    }
    flight_->stop_requested = true;
    if (flight_->handle) {
      requestCancel(*client_, *flight_, logger_);
    }
  }

  bool settled() const { return !flight_ || flight_->success.has_value(); }
  void reset() { flight_.reset(); }

private:
  struct Flight
  {
    std::string label;
    Client::GoalHandle::SharedPtr handle;
    std::optional<bool> success;
    bool stop_requested = false;
  };

  static void requestCancel(Client & client, const Flight & flight, const rclcpp::Logger & logger)
  {
    try {
      client.async_cancel_goal(flight.handle);
    } catch (const rclcpp_action::exceptions::UnknownGoalHandleError &) {
      // A result can become available while a cancellation is being sent.
      RCLCPP_WARN(logger, "路线 %s 已无可取消的句柄，等待结果", flight.label.c_str());
    }
  }

  void send(const std::string & label, const Waypoint & waypoint)
  {
    auto flight = std::make_shared<Flight>();
    flight->label = label;
    flight_ = flight;

    Navigate::Goal goal;
    goal.pose.header.frame_id = "map";
    goal.pose.header.stamp = clock_->now();
    goal.pose.pose.position.x = waypoint.x;
    goal.pose.pose.position.y = waypoint.y;
    goal.pose.pose.orientation.z = std::sin(waypoint.yaw * 0.5);
    goal.pose.pose.orientation.w = std::cos(waypoint.yaw * 0.5);

    Client::SendGoalOptions options;
    options.goal_response_callback =
      [flight, weak_client = std::weak_ptr<Client>(client_), logger = logger_](
        const Client::GoalHandle::SharedPtr & handle) {
        if (!handle) {
          flight->success = false;
          RCLCPP_WARN(logger, "路线 %s 被拒绝", flight->label.c_str());
          return;
        }
        flight->handle = handle;
        if (flight->stop_requested) {
          if (const auto client = weak_client.lock()) {
            requestCancel(*client, *flight, logger);
          }
        }
      };
    options.result_callback = [flight, logger = logger_](const Client::WrappedResult & result) {
        flight->success = result.code == rclcpp_action::ResultCode::SUCCEEDED;
        flight->handle.reset();
        if (*flight->success) {
          RCLCPP_INFO(logger, "路线 %s 已到达", flight->label.c_str());
        } else {
          RCLCPP_WARN(logger, "路线 %s 未到达，动作结果 %d",
            flight->label.c_str(), static_cast<int>(result.code));
        }
      };

    client_->async_send_goal(goal, options);
    RCLCPP_INFO(logger_, "路线发出 %s (%.3f, %.3f, %.3f)",
      label.c_str(), waypoint.x, waypoint.y, waypoint.yaw);
  }

  Client::SharedPtr client_;
  rclcpp::Clock::SharedPtr clock_;
  rclcpp::Logger logger_;
  std::shared_ptr<Flight> flight_;
};

class VisitWaypoint : public BT::StatefulActionNode
{
public:
  VisitWaypoint(const std::string & name, const BT::NodeConfiguration & config)
  : BT::StatefulActionNode(name, config),
    action_(*config.blackboard->get<WaypointAction *>("waypoint_action"))
  {
    const auto waypoint = getInput<Waypoint>("pose");
    if (!waypoint) {
      throw std::invalid_argument("Missing route waypoint: " + name);
    }
    waypoint_ = waypoint.value();
  }

  static BT::PortsList providedPorts() { return {BT::InputPort<Waypoint>("pose")}; }

  BT::NodeStatus onStart() override { return action_.tick(name(), waypoint_); }
  BT::NodeStatus onRunning() override { return action_.tick(name(), waypoint_); }
  void onHalted() override { action_.cancel(); }

private:
  WaypointAction & action_;
  Waypoint waypoint_;
};

class FourWaypointRoute
{
public:
  using Status = BT::NodeStatus;

  FourWaypointRoute(
    const std::string & tree_path, const std::array<Waypoint, 4> & waypoints,
    rclcpp_action::Client<nav2_msgs::action::NavigateToPose>::SharedPtr client,
    rclcpp::Clock::SharedPtr clock, rclcpp::Logger logger)
  : logger_(logger), action_(client, clock, logger)
  {
    auto board = BT::Blackboard::create();
    board->set("waypoint_action", &action_);
    for (std::size_t i = 0; i < waypoints.size(); ++i) {
      board->set("waypoint_" + std::to_string(i + 1), waypoints[i]);
    }
    BT::BehaviorTreeFactory factory;
    factory.registerNodeType<VisitWaypoint>("VisitWaypoint");
    tree_ = factory.createTreeFromFile(tree_path, board);
  }

  void start()
  {
    action_.reset();
    status_ = Status::IDLE;
  }

  void tick()
  {
    if (status_ == Status::IDLE || status_ == Status::RUNNING) {
      status_ = tree_.tickRoot();
      if (status_ == Status::SUCCESS) {
        RCLCPP_INFO(logger_, "四点路线完成");
      } else if (status_ == Status::FAILURE) {
        RCLCPP_WARN(logger_, "四点路线停止");
      }
    }
  }

  bool stop()
  {
    if (status_ == Status::RUNNING) {
      tree_.haltTree();
      status_ = Status::FAILURE;
    }
    // Wait for the old goal to finish before handing navigation back to the task node.
    return action_.settled();
  }

private:
  rclcpp::Logger logger_;
  WaypointAction action_;
  BT::Tree tree_;
  Status status_ = Status::IDLE;
};

}  // namespace rmul2027
