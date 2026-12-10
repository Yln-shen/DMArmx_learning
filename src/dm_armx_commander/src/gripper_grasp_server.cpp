// 夹爪力控抓取 action server
//
// 为什么需要它：MTC 0.2.0 里 stage 没有 execute() 钩子（执行由 move_group 的
// ExecuteTaskSolution 回放轨迹），所以夹爪开合不能"塞进 MTC 的轨迹里"，只能
// 由上层在合适的时刻单独调用。这个 server 就是把「设力 + 走位置 + 判断夹稳」
// 三件事封成一个可等待、可取消的 action。
//
// 成功判据（两者任一）：
//   1. |pos - target| <= reach_tol            —— 空载正常到位
//   2. 连续 stall_time 秒 |v| < stall_vel     —— 夹到物体停住（带载的正常情况）
// 判成功后立刻 cancel JTC goal，避免它等 goal_time 后报 abort。

#include <algorithm>
#include <atomic>
#include <deque>
#include <utility>
#include <chrono>
#include <memory>
#include <string>
#include <thread>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include <control_msgs/action/follow_joint_trajectory.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>

#include <dm_armx_interfaces/action/gripper_grasp.hpp>

using namespace std::chrono_literals;
using GripperGrasp = dm_armx_interfaces::action::GripperGrasp;
using FollowJointTrajectory = control_msgs::action::FollowJointTrajectory;

class GripperGraspServer : public rclcpp_lifecycle::LifecycleNode
{
public:
  using CallbackReturn =
      rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

  GripperGraspServer() : rclcpp_lifecycle::LifecycleNode("gripper_grasp_server")
  {
    joint_ = declare_parameter<std::string>("joint", "finger_left");
    reach_tol_ = declare_parameter<double>("reach_tol", 0.002);
    stall_vel_ = declare_parameter<double>("stall_vel", 0.002);
    stall_time_ = declare_parameter<double>("stall_time", 0.3);
    grace_time_ = declare_parameter<double>("grace_time", 0.5);
    // 运动过程用的力：夹爪在闭合端静摩擦约 15 N、全行程要 45 N，
    // 10 N 的限力根本拉不动。所以"运动时用大电流、到位/夹稳后降到目标夹紧力"。
    move_force_n_ = declare_parameter<double>("move_force_n", 45.0);

    cb_group_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    RCLCPP_INFO(get_logger(),
                "gripper_grasp_server 已创建（unconfigured）：等 lifecycle_manager 或 "
                "`ros2 lifecycle set /gripper_grasp_server configure`");
  }

  // ---------------- lifecycle ----------------
  CallbackReturn on_configure(const rclcpp_lifecycle::State&) override
  {
    force_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>(
        "/gripper_force_controller/commands", 10);
    jtc_client_ = rclcpp_action::create_client<FollowJointTrajectory>(
        this, "/gripper_controller/follow_joint_trajectory", cb_group_);
    RCLCPP_INFO(get_logger(), "configure 完成: joint=%s stall=%.3fs", joint_.c_str(),
                stall_time_);
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_activate(const rclcpp_lifecycle::State&) override
  {
    if (!force_pub_ || !jtc_client_) {
      RCLCPP_ERROR(get_logger(), "activate 失败：还没 configure");
      return CallbackReturn::FAILURE;
    }

    rclcpp::SubscriptionOptions sub_opt;
    sub_opt.callback_group = cb_group_;
    js_sub_ = create_subscription<sensor_msgs::msg::JointState>(
        "/joint_states", 10,
        [this](sensor_msgs::msg::JointState::SharedPtr msg) { onJointState(*msg); },
        sub_opt);

    server_ = rclcpp_action::create_server<GripperGrasp>(
        this, "~/grasp",
        [](const rclcpp_action::GoalUUID&, std::shared_ptr<const GripperGrasp::Goal>) {
          return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
        },
        [](const std::shared_ptr<rclcpp_action::ServerGoalHandle<GripperGrasp>>) {
          return rclcpp_action::CancelResponse::ACCEPT;
        },
        [this](const std::shared_ptr<rclcpp_action::ServerGoalHandle<GripperGrasp>> gh) {
          active_goals_.fetch_add(1);
          std::thread([this, gh] {
            // 保证无论 run() 怎么退出，计数都会减回来
            struct Guard {
              std::atomic<int>& c;
              ~Guard() { c.fetch_sub(1); }
            } guard{ active_goals_ };
            run(gh);
          }).detach();
        });

    RCLCPP_INFO(get_logger(), "activate 完成: 开始接受 /gripper_grasp_server/grasp");
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_deactivate(const rclcpp_lifecycle::State&) override
  {
    // 动作执行中不许被停：否则 detached 的 run() 线程会拿着已经销毁的 goal handle
    if (active_goals_.load() > 0) {
      RCLCPP_ERROR(get_logger(),
                   "还有 %d 个夹爪 goal 在执行，拒绝 deactivate（等它结束或先 cancel）",
                   active_goals_.load());
      return CallbackReturn::FAILURE;
    }
    server_.reset();
    js_sub_.reset();
    RCLCPP_INFO(get_logger(), "deactivate 完成: 不再接受新 goal");
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_cleanup(const rclcpp_lifecycle::State&) override
  {
    jtc_client_.reset();
    force_pub_.reset();
    RCLCPP_INFO(get_logger(), "cleanup 完成");
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_shutdown(const rclcpp_lifecycle::State&) override
  {
    if (active_goals_.load() > 0) {
      RCLCPP_WARN(get_logger(), "shutdown 时还有 %d 个 goal 在执行", active_goals_.load());
    }
    return CallbackReturn::SUCCESS;
  }

private:
  using GoalHandle = rclcpp_action::ServerGoalHandle<GripperGrasp>;

  void onJointState(const sensor_msgs::msg::JointState& msg)
  {
    for (size_t i = 0; i < msg.name.size(); ++i) {
      if (msg.name[i] == joint_ && i < msg.position.size()) {
        std::lock_guard<std::mutex> lock(mtx_);
        last_pos_ = msg.position[i];
        have_pos_ = true;
        return;
      }
    }
  }

  double position() const
  {
    std::lock_guard<std::mutex> lock(mtx_);
    return last_pos_;
  }

  void publishForce(float force_n)
  {
    std_msgs::msg::Float64MultiArray msg;
    msg.data.push_back(force_n);
    force_pub_->publish(msg);
    RCLCPP_INFO(get_logger(), "设置夹紧力 %.1f N", force_n);
  }

  void run(std::shared_ptr<GoalHandle> gh)
  {
    const auto goal = gh->get_goal();
    auto feedback = std::make_shared<GripperGrasp::Feedback>();
    auto result = std::make_shared<GripperGrasp::Result>();

    const double target = goal->target_pos;
    const double timeout_s = goal->timeout_s > 0.0 ? goal->timeout_s : 8.0;

    auto finish = [&](bool ok, const std::string& msg) {
      if (goal->force_n > 0.0f) {
        publishForce(goal->force_n);   // 到位/夹稳后降到目标夹紧力
      }
      result->success = ok;
      result->final_pos = static_cast<float>(position());
      result->message = msg;
      if (ok) {
        gh->succeed(result);
      } else {
        gh->abort(result);
      }
      RCLCPP_INFO(get_logger(), "%s: %s (final_pos=%.4f)", ok ? "成功" : "失败", msg.c_str(),
                  result->final_pos);
    };

    if (!havePos()) {
      finish(false, "还没收到 /joint_states");
      return;
    }

    if (goal->force_n > 0.0f) {
      publishForce(std::max<double>(goal->force_n, move_force_n_));
    }

    if (!jtc_client_->wait_for_action_server(3s)) {
      finish(false, "JTC action server 不可用");
      return;
    }

    const bool closing = target < position();
    FollowJointTrajectory::Goal jgoal;
    jgoal.trajectory.joint_names = { joint_ };
    trajectory_msgs::msg::JointTrajectoryPoint pt;
    pt.positions = { target };
    // 真机 45 N 限力下行程速度约 2 cm/s，给足时间，否则 JTC 会因 goal_time 5 s abort
    const double dist = std::abs(target - position());
    const double duration = std::clamp(dist / 0.02, 2.0, 8.0);
    pt.time_from_start = rclcpp::Duration::from_seconds(duration);
    jgoal.trajectory.points.push_back(pt);

    auto send_future = jtc_client_->async_send_goal(jgoal);
    if (send_future.wait_for(3s) != std::future_status::ready) {
      finish(false, "发送 JTC goal 超时");
      return;
    }
    auto jtc_handle = send_future.get();
    if (!jtc_handle) {
      finish(false, "JTC 拒绝了 goal");
      return;
    }

    const auto t0 = now();
    double prev_pos = position();
    auto prev_t = t0;
    double stall = 0.0;
    bool moved = false;
    std::deque<std::pair<rclcpp::Time, double>> window;  // 最近 0.5 s 的采样

    while (rclcpp::ok()) {
      if (gh->is_canceling()) {
        jtc_client_->async_cancel_goal(jtc_handle);
        finish(false, "被取消");
        return;
      }

      const auto t = now();
      const double pos = position();
      const double dt = (t - prev_t).seconds();
      const double v = dt > 1e-6 ? std::abs(pos - prev_pos) / dt : 0.0;
      if (v > 2.0 * stall_vel_) {
        moved = true;
      }
      const double elapsed = (t - t0).seconds();

      if (std::abs(pos - target) <= reach_tol_) {
        jtc_client_->async_cancel_goal(jtc_handle);
        finish(true, "到位");
        return;
      }

      // 静止判定：有 grace 期，且要么动过、要么已经超过 grace，避免"刚开始就误判夹稳"
      // 窗口判静止：0.5 s 内位移 < 2 mm 就算停住（瞬时速度会被采样噪声打断）
      window.emplace_back(t, pos);
      while (!window.empty() && (t - window.front().first).seconds() > 0.5)
        window.pop_front();
      double lo = pos, hi = pos;
      for (const auto& s : window) {
        lo = std::min(lo, s.second);
        hi = std::max(hi, s.second);
      }
      const bool still = window.size() >= 10 && (hi - lo) < 0.002;
      const bool window_ok = moved || elapsed > grace_time_;
      if (window_ok && still) {
        stall += dt;
      } else {
        stall = 0.0;
      }
      if (stall >= stall_time_) {
        jtc_client_->async_cancel_goal(jtc_handle);
        if (closing) {
          finish(true, "夹到物体后停住");
        } else {
          finish(false, "张开时卡住（没到目标位置）");
        }
        return;
      }

      feedback->current_pos = static_cast<float>(pos);
      feedback->stall_time = static_cast<float>(stall);
      gh->publish_feedback(feedback);

      if (elapsed > timeout_s) {
        jtc_client_->async_cancel_goal(jtc_handle);
        finish(false, "超时");
        return;
      }

      prev_pos = pos;
      prev_t = t;
      std::this_thread::sleep_for(20ms);
    }

    finish(false, "节点退出");
  }

  bool havePos() const
  {
    std::lock_guard<std::mutex> lock(mtx_);
    return have_pos_;
  }

  std::string joint_;
  double reach_tol_, stall_vel_, stall_time_, grace_time_, move_force_n_;
  rclcpp::CallbackGroup::SharedPtr cb_group_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr force_pub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr js_sub_;
  rclcpp_action::Client<FollowJointTrajectory>::SharedPtr jtc_client_;
  rclcpp_action::Server<GripperGrasp>::SharedPtr server_;

  mutable std::mutex mtx_;
  double last_pos_{ 0.0 };
  bool have_pos_{ false };
  std::atomic<int> active_goals_{ 0 };
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<GripperGraspServer>();
  rclcpp::executors::MultiThreadedExecutor executor;
  // 这个 ROS 版本的 LifecycleNode 不是 rclcpp::Node 的子类，只能加 node base interface
  executor.add_node(node->get_node_base_interface());
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
