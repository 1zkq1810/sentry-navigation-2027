// RMUL 2027 哨兵任务层 v0.1
//
// 它只回答三个问题：在哪（读裁判数据）、去哪（选目标点）、走不走（发/取消 NavigateToPose）。
// 它不回答：怎么走（Nav2 的活）、定位准不准（point_lio + small_gicp 的活）、打不打人（云台/自瞄的活）。
//
// 设计约束（都来自规则，不是偏好）：
//   1. 2027 哨兵全自动、0 操作手 → 没有人按按钮，所有决策必须自己判。
//   2. 比赛期间禁止多机通信 → 队友信息拿不到，只能信裁判系统话题。
//   3. 启动区兼补给区 → home 点就是回血点，低血往回跑是唯一天然的自救手段。

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "pb_rm_interfaces/msg/buff.hpp"
#include "pb_rm_interfaces/msg/event_data.hpp"
#include "pb_rm_interfaces/msg/game_status.hpp"
#include "pb_rm_interfaces/msg/rfid_status.hpp"
#include "pb_rm_interfaces/msg/robot_status.hpp"
#include "four_waypoint_route.hpp"

using NavigateToPose = nav2_msgs::action::NavigateToPose;
using GoalHandleNav = rclcpp_action::ClientGoalHandle<NavigateToPose>;

namespace rmul2027
{

// 任务层自己的状态，和 Nav2 的状态无关。
enum class TaskState : uint8_t
{
  WAIT = 0,       // 比赛没开始 / 已结束 / 裁判链路没通 —— 不动
  HOLD = 1,       // 比赛中但不需要动 —— 不动
  GO_HOME = 2,    // 低血回启动区补血
  GO_CENTER = 3,  // 抢中心增益点
  GO_HIGHLAND = 4,// 上高地
  PATROL = 5,     // 按巡逻点巡场
};

const char * stateName(TaskState s)
{
  switch (s) {
    case TaskState::WAIT: return "WAIT";
    case TaskState::HOLD: return "HOLD";
    case TaskState::GO_HOME: return "GO_HOME";
    case TaskState::GO_CENTER: return "GO_CENTER";
    case TaskState::GO_HIGHLAND: return "GO_HIGHLAND";
    case TaskState::PATROL: return "PATROL";
  }
  return "UNKNOWN";
}

class SentryTaskNode : public rclcpp::Node
{
  using SteadyClock = std::chrono::steady_clock;

public:
  SentryTaskNode()
  : Node("sentry_task_node")
  {
    // ---------- 参数 ----------
    dry_run_ = declare_parameter<bool>("dry_run", true);
    navigate_action_ = declare_parameter<std::string>("navigate_action", "navigate_to_pose");
    const double rate_hz = declare_parameter<double>("decision_rate_hz", 2.0);
    low_hp_ratio_ = declare_parameter<double>("low_hp_ratio", 0.50);
    resume_hp_ratio_ = declare_parameter<double>("resume_hp_ratio", 0.90);
    enable_center_gain_ = declare_parameter<bool>("enable_center_gain", true);
    enable_highland_ = declare_parameter<bool>("enable_highland", false);
    enable_patrol_ = declare_parameter<bool>("enable_patrol", false);
    four_waypoint_route_ = declare_parameter<bool>("four_waypoint_route", false);
    game_status_timeout_s_ = declare_parameter<double>("game_status_timeout_s", 5.0);
    robot_status_timeout_s_ = declare_parameter<double>("robot_status_timeout_s", 5.0);
    rfid_status_timeout_s_ = declare_parameter<double>("rfid_status_timeout_s", 5.0);
    nav_server_wait_timeout_s_ = declare_parameter<double>("nav_server_wait_timeout_s", 10.0);
    retry_delay_s_ = declare_parameter<double>("retry_delay_s", 0.5);
    failure_cooldown_s_ = declare_parameter<double>("failure_cooldown_s", 10.0);
    max_retry_ = declare_parameter<int>("max_retry", 2);
    for (const auto & setting : {
        std::make_pair("decision_rate_hz", rate_hz),
        std::make_pair("game_status_timeout_s", game_status_timeout_s_),
        std::make_pair("robot_status_timeout_s", robot_status_timeout_s_),
        std::make_pair("rfid_status_timeout_s", rfid_status_timeout_s_),
        std::make_pair("nav_server_wait_timeout_s", nav_server_wait_timeout_s_),
        std::make_pair("retry_delay_s", retry_delay_s_)})
    {
      if (!std::isfinite(setting.second) || setting.second <= 0.0) {
        throw std::invalid_argument(std::string(setting.first) + " must be finite and positive");
      }
    }
    if (!std::isfinite(failure_cooldown_s_) || failure_cooldown_s_ < 0.0) {
      throw std::invalid_argument("failure_cooldown_s must be finite and nonnegative");
    }
    if (max_retry_ < 0 || !std::isfinite(low_hp_ratio_) || !std::isfinite(resume_hp_ratio_) ||
      low_hp_ratio_ < 0.0 || low_hp_ratio_ >= resume_hp_ratio_ || resume_hp_ratio_ > 1.0)
    {
      throw std::invalid_argument("need max_retry >= 0 and 0 <= low_hp_ratio < resume_hp_ratio <= 1");
    }

    home_.x = declare_parameter<double>("home_x", 0.0);
    home_.y = declare_parameter<double>("home_y", 0.0);
    home_.yaw = declare_parameter<double>("home_yaw", 0.0);

    center_.x = declare_parameter<double>("center_x", 0.0);
    center_.y = declare_parameter<double>("center_y", 0.0);
    center_.yaw = declare_parameter<double>("center_yaw", 0.0);

    highland_.x = declare_parameter<double>("highland_x", 0.0);
    highland_.y = declare_parameter<double>("highland_y", 0.0);
    highland_.yaw = declare_parameter<double>("highland_yaw", 0.0);

    // 巡逻点用扁平数组：x1,y1,yaw1, x2,y2,yaw2, ...
    // 默认给一个三元组而不是空数组，因为空数组参数在部分 ROS 2 版本上声明会失败。
    const auto flat = declare_parameter<std::vector<double>>(
      "patrol_points", std::vector<double>{0.0, 0.0, 0.0});
    if (four_waypoint_route_ &&
      (!enable_patrol_ || flat.size() != 12 ||
      !std::all_of(flat.begin(), flat.end(), [](double v) { return std::isfinite(v); })))
    {
      throw std::invalid_argument(
              "four_waypoint_route needs enable_patrol=true and four finite x,y,yaw triples");
    }
    if (flat.size() % 3 != 0) {
      RCLCPP_ERROR(
        get_logger(),
        "patrol_points 长度 %zu 不是 3 的整数倍，格式必须是 x,y,yaw 三元组；本参数被忽略",
        flat.size());
    } else {
      for (size_t i = 0; i + 2 < flat.size(); i += 3) {
        patrol_.push_back(Waypoint{flat[i], flat[i + 1], flat[i + 2]});
      }
    }

    // ---------- 订阅：只订阅任务层真正会用到的五个话题 ----------
    game_status_sub_ = create_subscription<pb_rm_interfaces::msg::GameStatus>(
      "referee/game_status", rclcpp::QoS(10),
      [this](pb_rm_interfaces::msg::GameStatus::SharedPtr msg) {
        game_status_ = *msg;
        has_game_status_ = true;
        last_game_status_time_ = SteadyClock::now();
      });

    robot_status_sub_ = create_subscription<pb_rm_interfaces::msg::RobotStatus>(
      "referee/robot_status", rclcpp::QoS(10),
      [this](pb_rm_interfaces::msg::RobotStatus::SharedPtr msg) {
        robot_status_ = *msg;
        has_robot_status_ = true;
        last_robot_status_time_ = SteadyClock::now();
      });

    buff_sub_ = create_subscription<pb_rm_interfaces::msg::Buff>(
      "referee/buff", rclcpp::QoS(10),
      [this](pb_rm_interfaces::msg::Buff::SharedPtr msg) { buff_ = *msg; });

    rfid_sub_ = create_subscription<pb_rm_interfaces::msg::RfidStatus>(
      "referee/rfid_status", rclcpp::QoS(10),
      [this](pb_rm_interfaces::msg::RfidStatus::SharedPtr msg) {
        rfid_ = *msg;
        has_rfid_ = true;
        last_rfid_status_time_ = SteadyClock::now();
      });

    event_sub_ = create_subscription<pb_rm_interfaces::msg::EventData>(
      "referee/event_data", rclcpp::QoS(10),
      [this](pb_rm_interfaces::msg::EventData::SharedPtr msg) { event_ = *msg; });

    // ---------- Nav2 action client ----------
    if (!dry_run_) {
      nav_client_ = rclcpp_action::create_client<NavigateToPose>(this, navigate_action_);
      if (four_waypoint_route_) {
        std::array<Waypoint, 4> waypoints;
        std::copy_n(patrol_.begin(), waypoints.size(), waypoints.begin());
        const auto tree = ament_index_cpp::get_package_share_directory("rmul2027_sentry_task") +
          "/behavior_trees/four_waypoints.xml";
        patrol_route_ = std::make_unique<FourWaypointRoute>(
          tree, waypoints, nav_client_, get_clock(), get_logger());
      }
    } else {
      RCLCPP_WARN(get_logger(), "dry_run = true：只打印决定，不会真的发 NavigateToPose");
    }

    // ---------- 决策定时器 ----------
    const auto period = std::chrono::duration<double>(1.0 / std::max(0.1, rate_hz));
    timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(period),
      [this]() { tick(); });
  }

private:
  // 每拍算一次：现在该干什么，和上一次不同才动作。
  //
  // first_tick_ 这一位是必须的，不是保险。state_ 的初值就是 WAIT，
  // 如果第一拍算出来也是 WAIT，两者相等、dispatch() 永远不会被调用，
  // 于是 Nav2 里可能残留的旧目标不会被取消 —— 任务层以为自己在待命，
  // 车却在执行一个没人认领的目标。这一行保证启动后第一拍一定执行一次动作。
  void tick()
  {
    const TaskState next = decide();
    const bool leaving_route = patrol_route_ && state_ == TaskState::PATROL && next != state_;
    if (leaving_route && !patrol_route_->stop()) {
      return;
    }
    if (next != state_ || first_tick_) {
      first_tick_ = false;
      RCLCPP_INFO(
        get_logger(), "任务状态 %s -> %s（血量 %u/%u，剩余 %d 秒，game_status 年龄 %.1f 秒）",
        stateName(state_), stateName(next),
        static_cast<unsigned>(robot_status_.current_hp),
        static_cast<unsigned>(robot_status_.maximum_hp),
        static_cast<int>(game_status_.stage_remain_time),
        has_game_status_ ? dataAgeS(last_game_status_time_) : -1.0);
      state_ = next;
      // 状态切换后，旧目标的异步结果不再改变当前任务的重试状态。
      ++goal_sequence_;
      retry_pending_ = false;
      server_wait_pending_ = false;
      cooldown_pending_ = false;
      single_goal_pending_ = false;
      retry_count_ = 0;
      // The route already canceled its own goal before returning to WAIT/HOLD.
      if (!leaving_route || (next != TaskState::WAIT && next != TaskState::HOLD)) {
        dispatch(next);
      }
      return;
    }

    if (state_ == TaskState::PATROL && four_waypoint_route_) {
      if (patrol_route_) {
        patrol_route_->tick();
      }
      return;
    }

    if (cooldown_pending_) {
      if (SteadyClock::now() >= cooldown_until_) {
        cooldown_pending_ = false;
        sendGoal(last_wp_, last_dispatched_);
      }
      return;
    }

    // Wait across ticks so referee subscriptions keep running while Nav2 starts.
    if (server_wait_pending_) {
      if (dataAgeS(server_wait_started_) >= nav_server_wait_timeout_s_) {
        server_wait_pending_ = false;
        single_goal_pending_ = false;
        RCLCPP_ERROR(get_logger(), "等待 Nav2 服务 %s 超过 %.1f 秒，本次目标未发出",
          navigate_action_.c_str(), nav_server_wait_timeout_s_);
        finishRetryRound();
      } else if (nav_client_->action_server_is_ready()) {
        sendGoal(last_wp_, last_dispatched_);
      }
      return;
    }

    if (!retry_pending_ || SteadyClock::now() < next_retry_time_) {
      return;
    }
    retry_pending_ = false;
    if (state_ == TaskState::WAIT || state_ == TaskState::HOLD || last_dispatched_ != state_) {
      return;
    }

    if (retry_count_ >= max_retry_) {
      RCLCPP_ERROR(
        get_logger(), "目标 %.3f, %.3f 本轮重发 %d 次仍失败",
        last_wp_.x, last_wp_.y, max_retry_);
      retry_count_ = 0;
      single_goal_pending_ = false;
      finishRetryRound();
      return;
    }

    // 重试使用同一个目标，避免重新取巡逻点时推进索引。
    ++retry_count_;
    RCLCPP_WARN(
      get_logger(), "目标 %.3f, %.3f 未到达，第 %d/%d 次重发",
      last_wp_.x, last_wp_.y, retry_count_, max_retry_);
    sendGoal(last_wp_, last_dispatched_);
  }

  // 某个输入"多久没更新了"。用 now() 减时间戳，而不是记标志位：
  // 标志位一旦置真就永不复位，链路断了也看不出来。
  double dataAgeS(const SteadyClock::time_point & t) const
  {
    return std::chrono::duration<double>(SteadyClock::now() - t).count();
  }

  bool inputFresh(
    const char * topic, bool received, const SteadyClock::time_point & receipt, double timeout,
    const char * consequence = "保持 WAIT")
  {
    if (!received) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "%s 从未收到，%s", topic, consequence);
      return false;
    }
    const auto age = dataAgeS(receipt);
    if (age >= timeout) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "%s 已 %.1f 秒无更新（阈值 %.1f 秒），%s", topic, age, timeout, consequence);
      return false;
    }
    return true;
  }

  bool inputsReady()
  {
    if (!inputFresh("referee/game_status", has_game_status_,
      last_game_status_time_, game_status_timeout_s_))
    {
      return false;
    }
    return true;
  }

  // 决策树。顺序即优先级，改顺序就是改战术。
  TaskState decide()
  {
    // 1. 关键输入没到或已过期 = 裁判链路有问题，什么都不做（这是保护，不是保守）。
    //    具体缺哪个、缺了多久，由 inputsReady() 用日志说出来。
    if (!inputsReady()) {
      return TaskState::WAIT;
    }
    if (game_status_.game_progress != pb_rm_interfaces::msg::GameStatus::RUNNING) {
      return TaskState::WAIT;
    }

    // Unknown HP must neither cancel the route nor be interpreted as full HP.
    // Only a fresh, valid observation may change the low-HP latch.
    const bool hp_fresh = inputFresh("referee/robot_status", has_robot_status_,
      last_robot_status_time_, robot_status_timeout_s_, "血量未知，保留任务及已确认的低血量状态");
    if (hp_fresh && robot_status_.maximum_hp > 0 &&
      robot_status_.current_hp <= robot_status_.maximum_hp)
    {
      const double hp_ratio = hpRatio();
      if (hp_ratio < low_hp_ratio_) {
        low_hp_latched_ = true;
      }
      if (low_hp_latched_ && hp_ratio >= resume_hp_ratio_) {
        low_hp_latched_ = false;
      }
    } else if (hp_fresh) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
        "血量无效（%u/%u），按未知处理，保留任务及已确认的低血量状态",
        static_cast<unsigned>(robot_status_.current_hp),
        static_cast<unsigned>(robot_status_.maximum_hp));
    }
    if (low_hp_latched_) {
      return TaskState::GO_HOME;
    }

    const bool needs_rfid = enable_center_gain_ || enable_highland_;
    const bool rfid_fresh = needs_rfid && inputFresh("referee/rfid_status", has_rfid_,
      last_rfid_status_time_, rfid_status_timeout_s_, "RFID 未知，不触发新的 RFID 任务");

    // 3. 抢中心增益点：前提是本栈真的收到了 RFID，且当前不在点上。
    if (enable_center_gain_ && rfid_fresh && !rfid_.center_gain_point) {
      return TaskState::GO_CENTER;
    }

    // 4. 高地
    if (enable_highland_ && rfid_fresh && !rfid_.central_highland_gain_point) {
      return TaskState::GO_HIGHLAND;
    }

    // An already-issued target remains usable when its RFID trigger becomes
    // unknown. Let it finish, then fall back to the configured route.
    if (needs_rfid && !rfid_fresh && single_goal_pending_ &&
      (state_ == TaskState::GO_CENTER || state_ == TaskState::GO_HIGHLAND))
    {
      return state_;
    }

    // 5. 巡逻
    if (enable_patrol_ && !patrol_.empty()) {
      return TaskState::PATROL;
    }

    // 6. 兜底：守在 home
    return TaskState::HOLD;
  }

  double hpRatio() const
  {
    return static_cast<double>(robot_status_.current_hp) /
           static_cast<double>(robot_status_.maximum_hp);
  }

  Waypoint targetOf(TaskState s)
  {
    switch (s) {
      case TaskState::GO_HOME: return home_;
      case TaskState::GO_CENTER: return center_;
      case TaskState::GO_HIGHLAND: return highland_;
      case TaskState::PATROL: {
          // 先取当前点、再前进。原来的先加后取会让 patrol_[0] 永远不跑。
          const Waypoint wp = patrol_[patrol_index_];
          patrol_index_ = (patrol_index_ + 1) % patrol_.size();
          return wp;
        }
      default: return home_;
    }
  }

  void dispatch(TaskState s)
  {
    if (s == TaskState::WAIT || s == TaskState::HOLD) {
      stopMotion();
      return;
    }

    if (s == TaskState::PATROL && four_waypoint_route_) {
      if (patrol_route_) {
        patrol_route_->start();
      } else {
        for (std::size_t i = 0; i < patrol_.size(); ++i) {
          const auto & wp = patrol_[i];
          RCLCPP_INFO(get_logger(), "[dry_run] 路线 W%zu (%.3f, %.3f, %.3f)",
            i + 1, wp.x, wp.y, wp.yaw);
        }
      }
      return;
    }

    const Waypoint wp = targetOf(s);

    if (dry_run_) {
      RCLCPP_INFO(get_logger(), "[dry_run] 目标 %.3f, %.3f, yaw %.3f", wp.x, wp.y, wp.yaw);
      return;
    }

    sendGoal(wp, s);
  }

  // 真正把目标送进 Nav2。和 dispatch() 分开，是因为失败重试要重发同一个点，
  // 不能再走一次 targetOf()（PATROL 会推进索引，变成跳点）。
  void sendGoal(const Waypoint & wp, TaskState s)
  {
    if (!nav_client_) {
      return;
    }
    last_wp_ = wp;
    last_dispatched_ = s;
    single_goal_pending_ = true;
    if (!nav_client_->action_server_is_ready()) {
      if (!server_wait_pending_) {
        server_wait_started_ = SteadyClock::now();
      }
      server_wait_pending_ = true;
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "Nav2 action 服务 %s 尚未就绪，保留目标等待（最多 %.1f 秒）",
        navigate_action_.c_str(), nav_server_wait_timeout_s_);
      return;
    }
    server_wait_pending_ = false;

    NavigateToPose::Goal goal;
    goal.pose = makePose(wp);
    goal.pose.header.stamp = now();

    const std::uint64_t goal_sequence = ++goal_sequence_;
    rclcpp_action::Client<NavigateToPose>::SendGoalOptions opts;
    opts.goal_response_callback = [this, goal_sequence](const GoalHandleNav::SharedPtr & handle) {
        if (goal_sequence != goal_sequence_) {
          if (handle) {
            try {
              nav_client_->async_cancel_goal(handle);
              RCLCPP_INFO(get_logger(), "取消状态切换后才被接受的旧目标");
            } catch (const rclcpp_action::exceptions::UnknownGoalHandleError &) {
              // The stale goal may already have reached a terminal state.
            }
          }
          return;
        }
        if (!handle) {
          RCLCPP_WARN(get_logger(), "目标被 Nav2 拒绝，进入有限重试");
          scheduleRetry();
        }
      };
    opts.result_callback = [this, wp, goal_sequence](const GoalHandleNav::WrappedResult & result) {
        if (goal_sequence != goal_sequence_) {
          return;
        }
        if (result.code == rclcpp_action::ResultCode::SUCCEEDED) {
          RCLCPP_INFO(get_logger(), "到达 %.3f, %.3f", wp.x, wp.y);
          retry_pending_ = false;
          retry_count_ = 0;
          single_goal_pending_ = false;
        } else {
          RCLCPP_WARN(
            get_logger(), "目标 %.3f, %.3f 未到达，code=%d",
            wp.x, wp.y, static_cast<int>(result.code));
          if (result.code == rclcpp_action::ResultCode::ABORTED) {
            scheduleRetry();
          } else {
            single_goal_pending_ = false;
          }
        }
      };

    // 新目标会抢占 Nav2 里正在执行的老目标，所以这里不需要先取消。
    try {
      nav_client_->async_send_goal(goal, opts);
    } catch (const std::exception & ex) {
      RCLCPP_WARN(get_logger(), "发送导航目标失败：%s，进入有限重试", ex.what());
      scheduleRetry();
      return;
    }
    RCLCPP_INFO(get_logger(), "发出目标 %.3f, %.3f, yaw %.3f", wp.x, wp.y, wp.yaw);
  }

  void scheduleRetry()
  {
    retry_pending_ = true;
    next_retry_time_ = SteadyClock::now() +
      std::chrono::duration_cast<SteadyClock::duration>(std::chrono::duration<double>(retry_delay_s_));
  }

  void finishRetryRound()
  {
    retry_count_ = 0;
    if (failure_cooldown_s_ > 0.0) {
      single_goal_pending_ = true;
      cooldown_pending_ = true;
      cooldown_until_ = SteadyClock::now() + std::chrono::duration_cast<SteadyClock::duration>(
        std::chrono::duration<double>(failure_cooldown_s_));
      RCLCPP_WARN(get_logger(), "单点本轮尝试结束，冷却 %.1f 秒后重试同一目标 %.3f, %.3f",
        failure_cooldown_s_, last_wp_.x, last_wp_.y);
    } else {
      single_goal_pending_ = false;
    }
  }

  void stopMotion()
  {
    if (dry_run_ || !nav_client_ || !nav_client_->action_server_is_ready()) {
      return;
    }
    RCLCPP_INFO(get_logger(), "取消 Nav2 当前所有目标");
    nav_client_->async_cancel_all_goals();
  }

  static geometry_msgs::msg::PoseStamped makePose(const Waypoint & wp)
  {
    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id = "map";
    pose.pose.position.x = wp.x;
    pose.pose.position.y = wp.y;
    pose.pose.position.z = 0.0;
    // 只绕 z 轴转，避免为一次四元数换算引入 tf2 依赖
    const double half = wp.yaw * 0.5;
    pose.pose.orientation.z = std::sin(half);
    pose.pose.orientation.w = std::cos(half);
    return pose;
  }

  // ---------- 参数 ----------
  bool dry_run_{true};
  std::string navigate_action_{"navigate_to_pose"};
  double low_hp_ratio_{0.50};
  double resume_hp_ratio_{0.90};
  bool enable_center_gain_{true};
  bool enable_highland_{false};
  bool enable_patrol_{false};
  bool four_waypoint_route_{false};
  Waypoint home_, center_, highland_;
  std::vector<Waypoint> patrol_;

  // ---------- 运行态 ----------
  TaskState state_{TaskState::WAIT};
  bool first_tick_{true};
  bool low_hp_latched_{false};
  size_t patrol_index_{0};

  // ---------- 数据新鲜度与失败重试 ----------
  double game_status_timeout_s_{5.0};
  double robot_status_timeout_s_{5.0};
  double rfid_status_timeout_s_{5.0};
  double nav_server_wait_timeout_s_{10.0};
  double retry_delay_s_{0.5};
  double failure_cooldown_s_{10.0};
  int max_retry_{2};
  SteadyClock::time_point last_game_status_time_{};
  SteadyClock::time_point last_robot_status_time_{};
  SteadyClock::time_point last_rfid_status_time_{};
  SteadyClock::time_point server_wait_started_{};
  SteadyClock::time_point next_retry_time_{};
  SteadyClock::time_point cooldown_until_{};
  bool cooldown_pending_{false};
  bool server_wait_pending_{false};
  bool single_goal_pending_{false};
  Waypoint last_wp_{};
  TaskState last_dispatched_{TaskState::WAIT};
  int retry_count_{0};
  bool retry_pending_{false};
  std::uint64_t goal_sequence_{0};

  bool has_game_status_{false};
  bool has_robot_status_{false};
  bool has_rfid_{false};
  pb_rm_interfaces::msg::GameStatus game_status_{};
  pb_rm_interfaces::msg::RobotStatus robot_status_{};
  pb_rm_interfaces::msg::Buff buff_{};
  pb_rm_interfaces::msg::RfidStatus rfid_{};
  pb_rm_interfaces::msg::EventData event_{};

  // ---------- ROS 句柄 ----------
  rclcpp::Subscription<pb_rm_interfaces::msg::GameStatus>::SharedPtr game_status_sub_;
  rclcpp::Subscription<pb_rm_interfaces::msg::RobotStatus>::SharedPtr robot_status_sub_;
  rclcpp::Subscription<pb_rm_interfaces::msg::Buff>::SharedPtr buff_sub_;
  rclcpp::Subscription<pb_rm_interfaces::msg::RfidStatus>::SharedPtr rfid_sub_;
  rclcpp::Subscription<pb_rm_interfaces::msg::EventData>::SharedPtr event_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp_action::Client<NavigateToPose>::SharedPtr nav_client_;
  std::unique_ptr<FourWaypointRoute> patrol_route_;
};

}  // namespace rmul2027

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<rmul2027::SentryTaskNode>());
  } catch (const std::exception & ex) {
    RCLCPP_ERROR(rclcpp::get_logger("sentry_task_node"), "任务节点启动或运行失败：%s", ex.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
