#include <thread>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <moveit/planning_scene/planning_scene.hpp>
#include <moveit/planning_scene_interface/planning_scene_interface.hpp>
#include <moveit/task_constructor/task.h>
#include <moveit/task_constructor/solvers.h>
#include <moveit/task_constructor/stages.h>
#include <moveit/task_constructor/cost_terms.h>
#if __has_include(<tf2_geometry_msgs/tf2_geometry_msgs.hpp>)
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#else
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#endif
#if __has_include(<tf2_eigen/tf2_eigen.hpp>)
#include <tf2_eigen/tf2_eigen.hpp>
#else
#include <tf2_eigen/tf2_eigen.h>
#endif

#include <functional>
#include <future>
#include <algorithm>
#include <cmath>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <moveit_msgs/action/execute_trajectory.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <map>
#include <mutex>
#include <rclcpp_action/rclcpp_action.hpp>
#include <control_msgs/action/follow_joint_trajectory.hpp>

#include <dm_armx_interfaces/action/gripper_grasp.hpp>
#include <dm_armx_interfaces/srv/pick_place.hpp>

static const rclcpp::Logger LOGGER = rclcpp::get_logger("mtc_tutorial");
namespace mtc = moveit::task_constructor;

// ---- 可调参数：全部来自 config/mtc_params.yaml，下面这些是缺省值（= 实测跑通的值）----
struct MtcParams
{
  double cube_x{ -0.044 }, cube_y{ -0.318 }, cube_z{ 0.015 };
  double cube_size{ 0.03 };
  double approach_h{ 0.05 };   // 预抓取抬高（受工作空间限制，别超 0.06）
  double lift_h{ 0.04 };       // 抓起后抬高
  double place_h{ 0.05 };      // 放置点上方多高开始下降
  double tcp_offset{ 0.16539 };  // link6 → 两指中心（沿 link6 +Z）
  double grasp_yaw{ 1.5707963267948966 };  // 绕世界 Z 的开口朝向
  double vel_scale{ 0.1 }, acc_scale{ 0.1 };
  double gripper_open{ 0.05 }, gripper_close{ 0.0 };
  float grasp_force{ 10.0f };
  int max_solutions{ 5 };
  double stage_timeout{ 10.0 };
  double gripper_timeout{ 6.0 };

  Eigen::Quaterniond grasp_quat;
  Eigen::Isometry3d tcp_iso;
  void update()
  {
    // 工具朝下：link6 的 +Z → 世界 -Z，即 Ry(180)；再绕世界 Z 转 yaw
    grasp_quat = Eigen::AngleAxisd(grasp_yaw, Eigen::Vector3d::UnitZ()) *
                 Eigen::AngleAxisd(M_PI, Eigen::Vector3d::UnitY());
    tcp_iso = Eigen::Isometry3d::Identity();
    tcp_iso.translate(Eigen::Vector3d(0.0, 0.0, tcp_offset));
  }
};
static MtcParams P;

template <typename T>
static T getParamOr(const rclcpp::Node::SharedPtr& node, const std::string& name, T fallback)
{
  return node->has_parameter(name) ? node->get_parameter(name).get_value<T>() : fallback;
}

static void loadMtcParams(const rclcpp::Node::SharedPtr& node)
{
  // cube_xyz / grasp_yaw 不再从参数读：每次由 /pick_place/run 服务传入
  // （视觉链路：config/visual_grasp.yaml → vision_bridge → orchestrator → srv）
  P.cube_size = getParamOr<double>(node, "cube_size", P.cube_size);
  P.approach_h = getParamOr<double>(node, "approach_height", P.approach_h);
  P.lift_h = getParamOr<double>(node, "lift_height", P.lift_h);
  P.place_h = getParamOr<double>(node, "place_height", P.place_h);
  P.tcp_offset = getParamOr<double>(node, "tcp_offset", P.tcp_offset);
  P.vel_scale = getParamOr<double>(node, "vel_scale", P.vel_scale);
  P.acc_scale = getParamOr<double>(node, "acc_scale", P.acc_scale);
  P.gripper_open = getParamOr<double>(node, "gripper_open", P.gripper_open);
  P.gripper_close = getParamOr<double>(node, "gripper_close", P.gripper_close);
  P.grasp_force = static_cast<float>(getParamOr<double>(node, "grasp_force", P.grasp_force));
  P.max_solutions = getParamOr<int>(node, "max_solutions", P.max_solutions);
  P.stage_timeout = getParamOr<double>(node, "stage_timeout", P.stage_timeout);
  P.gripper_timeout = getParamOr<double>(node, "gripper_timeout", P.gripper_timeout);
  P.update();

  RCLCPP_INFO(LOGGER,
              "参数: cube=(%.3f,%.3f,%.3f) size=%.3f approach=%.3f lift=%.3f place=%.3f "
              "tcp=%.5f yaw=%.3f force=%.1f vel=%.2f open=%.3f close=%.3f",
              P.cube_x, P.cube_y, P.cube_z, P.cube_size, P.approach_h, P.lift_h, P.place_h,
              P.tcp_offset, P.grasp_yaw, P.grasp_force, P.vel_scale, P.gripper_open, P.gripper_close);
}

// 由 FK 出来的 TCP 位姿造目标（放 place 用），dz 抬高
static geometry_msgs::msg::PoseStamped makePoseFromIso(const Eigen::Isometry3d& T,
                                                       const std::string& frame, double dz)
{
  geometry_msgs::msg::PoseStamped p;
  p.header.frame_id = frame;
  Eigen::Isometry3d T2 = T;
  T2.translation().z() += dz;
  p.pose = tf2::toMsg(T2);
  return p;
}

static geometry_msgs::msg::PoseStamped makePose(double x, double y, double z)
{
  geometry_msgs::msg::PoseStamped p;
  p.header.frame_id = "base_link";
  p.pose.position.x = x;
  p.pose.position.y = y;
  p.pose.position.z = z;
  p.pose.orientation.x = P.grasp_quat.x();
  p.pose.orientation.y = P.grasp_quat.y();
  p.pose.orientation.z = P.grasp_quat.z();
  p.pose.orientation.w = P.grasp_quat.w();
  return p;
}

// ============================================================================
// GripperGrasp：一个"只有执行期才有动作"的 stage
//
// 规划期：computeForward/Backward 只把状态原样透传（不产生轨迹），
//         所以在 RViz 的 stage 树里能看到它、但不影响轨迹。
// 执行期：MTC 0.2.0 的 Stage 没有 execute() 钩子（执行是 move_group 回放轨迹），
//         所以由本文件的 executeChain() 按 stage 顺序显式调用本类的 execute()。
// ============================================================================
class GripperGrasp : public mtc::PropagatingEitherWay
{
public:
  using Action = dm_armx_interfaces::action::GripperGrasp;

  GripperGrasp(const std::string& name, const rclcpp::Node::SharedPtr& node, float force_n,
               float target_pos, double timeout_s, const std::string& action_name = "/gripper_grasp_server/grasp")
    : PropagatingEitherWay(name), force_n_(force_n), target_pos_(target_pos), timeout_s_(timeout_s)
  {
    setCostTerm(std::make_unique<mtc::cost::Constant>(0.0));
    client_ = rclcpp_action::create_client<Action>(node, action_name);
  }

  float target() const { return target_pos_; }
  float force() const { return force_n_; }

  // 阻塞执行：发 goal → 等 result（action server 内部自己判"到位/夹稳"）
  bool execute() const
  {
    if (!client_->wait_for_action_server(std::chrono::seconds(3)))
    {
      RCLCPP_ERROR(LOGGER, "stage '%s': 夹爪 action server 不可用", name().c_str());
      return false;
    }

    Action::Goal goal;
    goal.force_n = force_n_;
    goal.target_pos = target_pos_;
    goal.timeout_s = static_cast<float>(timeout_s_);

    auto promise = std::make_shared<std::promise<bool>>();
    auto opts = rclcpp_action::Client<Action>::SendGoalOptions();
    opts.result_callback = [promise](const typename rclcpp_action::Client<Action>::WrappedResult& r) {
      promise->set_value(r.code == rclcpp_action::ResultCode::SUCCEEDED && r.result && r.result->success);
    };

    RCLCPP_INFO(LOGGER, "stage '%s': 夹爪 -> target=%.3f force=%.1fN", name().c_str(), target_pos_, force_n_);
    client_->async_send_goal(goal, opts);
    auto future = promise->get_future();
    if (future.wait_for(std::chrono::duration<double>(timeout_s_ + 5.0)) != std::future_status::ready)
    {
      RCLCPP_ERROR(LOGGER, "stage '%s': 等夹爪结果超时", name().c_str());
      return false;
    }
    return future.get();
  }

protected:
  void computeForward(const mtc::InterfaceState& from) override
  {
    sendForward(from, mtc::InterfaceState(from.scene()), mtc::SubTrajectory());
  }
  void computeBackward(const mtc::InterfaceState& to) override
  {
    sendBackward(mtc::InterfaceState(to.scene()), to, mtc::SubTrajectory());
  }

private:
  float force_n_, target_pos_;
  double timeout_s_;
  rclcpp_action::Client<Action>::SharedPtr client_;
};

class MTCTaskNode
{
public:
  MTCTaskNode(const rclcpp::NodeOptions& options);

  rclcpp::node_interfaces::NodeBaseInterface::SharedPtr getNodeBaseInterface();

  bool doTask();

  // lifecycle 门面调用：服务的创建/撤销。构造时不再建服务。
  void start();
  void stop();
  bool busy() const;

  // 规划场景里的方块必须与本次目标同源，否则碰撞检查用的是"幽灵方块"
  void setupPlanningScene(const geometry_msgs::msg::PoseStamped& target, double size);

  // 按 stage 顺序执行：MoveTo 段发给 move_group，GripperGrasp 段调夹爪 action
  bool executeChain(const mtc::SolutionBase& solution);
  bool runSubTrajectory(const mtc::SolutionBase& solution);

private:
  // /pick_place/run：带目标跑一次。忙时直接拒绝，不排队
  void handlePickPlace(
      const std::shared_ptr<dm_armx_interfaces::srv::PickPlace::Request> request,
      std::shared_ptr<dm_armx_interfaces::srv::PickPlace::Response> response);

  // Compose an MTC task from a series of stages.
  mtc::Task createTask();
  mtc::Task task_;
  rclcpp::Node::SharedPtr node_;
  rclcpp::Service<dm_armx_interfaces::srv::PickPlace>::SharedPtr pick_place_srv_;
  // 服务与 /joint_states 必须分属不同回调组：服务回调会阻塞几十秒，
  // 而 executeChain() 靠 /joint_states 判到位，同组会让每段都超时
  rclcpp::CallbackGroup::SharedPtr srv_cb_group_;
  mutable std::mutex run_mtx_;  // 一次只允许一条任务（const 的 busy() 也要能 try_lock）
  std::string last_message_{ "ok" };
  // 直接把每段轨迹发给 arm_controller，不经过 move_group 的 /execute_trajectory
  // （那一层转发反复出现 rclcpp_action 幽灵响应，见 runbook §16）
  rclcpp_action::Client<control_msgs::action::FollowJointTrajectory>::SharedPtr exec_client_;
  bool dry_run_{ false };  // true = 只打印分段，不执行
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr js_sub_;
  mutable std::mutex js_mtx_;
  std::map<std::string, double> js_pos_;

  // 等真机走到某段轨迹的末点（最多 timeout_s）
  bool waitForState(const moveit::core::RobotState& target, double tol, double timeout_s);
};

// 定义了一个获取节点基础接口的 getter 函数,该接口稍后将用于执行器
rclcpp::node_interfaces::NodeBaseInterface::SharedPtr MTCTaskNode::getNodeBaseInterface()
{
  return node_->get_node_base_interface();
}

MTCTaskNode::MTCTaskNode(const rclcpp::NodeOptions& options)
  : node_{ std::make_shared<rclcpp::Node>("mtc_node", options) }
{
  loadMtcParams(node_);
  exec_client_ = rclcpp_action::create_client<control_msgs::action::FollowJointTrajectory>(
      node_, "/arm_controller/follow_joint_trajectory");
  js_sub_ = node_->create_subscription<sensor_msgs::msg::JointState>(
      "/joint_states", 10, [this](sensor_msgs::msg::JointState::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(js_mtx_);
        for (size_t i = 0; i < msg->name.size() && i < msg->position.size(); ++i)
          js_pos_[msg->name[i]] = msg->position[i];
      });

  // 服务放独立回调组（见 srv_cb_group_ 的注释）
  srv_cb_group_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  // 服务不在这里建：由 lifecycle 门面在 on_activate 里调 start() 创建，
  // 这样"节点在跑"和"能接任务"是两件事。
  RCLCPP_INFO(LOGGER, "mtc_node 已创建（未激活）：等服务门面激活后才会 /pick_place/run");
}

void MTCTaskNode::start()
{
  if (pick_place_srv_) {
    return;
  }
  pick_place_srv_ = node_->create_service<dm_armx_interfaces::srv::PickPlace>(
      "/pick_place/run",
      std::bind(&MTCTaskNode::handlePickPlace, this,
                std::placeholders::_1, std::placeholders::_2),
      rclcpp::ServicesQoS(), srv_cb_group_);
  RCLCPP_INFO(LOGGER, "已就绪：等待 /pick_place/run");
}

void MTCTaskNode::stop()
{
  if (!pick_place_srv_) {
    return;
  }
  pick_place_srv_.reset();
  RCLCPP_INFO(LOGGER, "服务已撤销：/pick_place/run 不再接受请求");
}

bool MTCTaskNode::busy() const
{
  std::unique_lock<std::mutex> lock(run_mtx_, std::try_to_lock);
  return !lock.owns_lock();
}

// 此类方法用于设置示例中使用的规划场景。
// 它创建一个由尺寸指定的物体 object.primitives[0].dimensions,以及
// 由其指定的位置 pose.position.z 而且 pose.position.x。
// 可以尝试更改这些数字以调整尺寸并移动物体。
// 如果将物体移出机器人的触手可及,规划就会失败。
//
// DM_Armx: 方块由调用方给出（视觉链路算好的 base_link 位姿），
// 尺寸跟着给，保证规划场景里的方块与真实目标一致。
// 第一版不建桌面 collision box（见 MTC抓取_runbook.md §0 决策 2）。
void MTCTaskNode::setupPlanningScene(const geometry_msgs::msg::PoseStamped& target, double size)
{
  moveit_msgs::msg::CollisionObject object;
  object.id = "cube";
  object.header.frame_id = target.header.frame_id.empty() ? "base_link" : target.header.frame_id;
  object.primitives.resize(1);
  object.primitives[0].type = shape_msgs::msg::SolidPrimitive::BOX;
  object.primitives[0].dimensions = { size, size, size };

  geometry_msgs::msg::Pose pose;
  pose.position.x = target.pose.position.x;
  pose.position.y = target.pose.position.y;
  pose.position.z = target.pose.position.z;
  pose.orientation.w = 1.0;   // 方块用轴对齐包围盒，不跟 yaw 转
  object.pose = pose;

  moveit::planning_interface::PlanningSceneInterface psi;
  psi.applyCollisionObject(object);
}

// 此函数与 MoveIt 任务构造函数接口。
// 它首先创建一个任务,包括设置一些属性和添加步骤。
// 这将在其中进一步讨论 createTask 函数定义。
// 接下来,task.init() 初始化任务和 task.plan(5) 制定一个计划,找到 5 个成功计划后停止。
// 下一行发布要在 RViz 中可视化的解决方案——如果您不考虑可视化,可以删除此行。
// 最后,task.execute() 执行计划。执行通过使用 RViz 插件的操作服务器接口进行。
//
// DM_Armx: 由 /pick_place/run 调用；execute 参数控制是否驱动真机。
bool MTCTaskNode::doTask()
{
  task_ = createTask();

  try
  {
    task_.init();
  }
  catch (mtc::InitStageException& e)
  {
    RCLCPP_ERROR_STREAM(LOGGER, e);
    last_message_ = "init failed";
    return false;
  }

  if (!task_.plan(P.max_solutions))
  {
    RCLCPP_ERROR_STREAM(LOGGER, "Task planning failed");
    last_message_ = "planning failed";
    return false;
  }
  task_.introspection().publishSolution(*task_.solutions().front());

  RCLCPP_INFO(LOGGER, "Task planning succeeded, %zu solution(s)", task_.solutions().size());

  const bool do_execute = node_->has_parameter("execute") && node_->get_parameter("execute").as_bool();
  dry_run_ = node_->has_parameter("dry_run") && node_->get_parameter("dry_run").as_bool();
  if (!do_execute)
  {
    RCLCPP_INFO(LOGGER, "execute=false：只规划，不驱动真机");
    last_message_ = "planned only (execute=false)";
    return true;
  }
  RCLCPP_WARN(LOGGER, "execute=true：开始按 stage 顺序执行（真机会动）");
  if (!executeChain(*task_.solutions().front()))
  {
    RCLCPP_ERROR(LOGGER, "执行中断");
    last_message_ = "execution failed";
    return false;
  }
  RCLCPP_INFO(LOGGER, "整条任务执行完成");
  last_message_ = "ok";
  return true;
}

// /pick_place/run 的服务端：一次只跑一条任务，忙时直接拒绝。
void MTCTaskNode::handlePickPlace(
    const std::shared_ptr<dm_armx_interfaces::srv::PickPlace::Request> request,
    std::shared_ptr<dm_armx_interfaces::srv::PickPlace::Response> response)
{
  std::unique_lock<std::mutex> lock(run_mtx_, std::try_to_lock);
  if (!lock.owns_lock())
  {
    response->success = false;
    response->message = "busy";
    RCLCPP_WARN(LOGGER, "上一条任务还在跑，拒绝本次请求");
    return;
  }

  const auto& pos = request->target.pose.position;
  const auto& q = request->target.pose.orientation;
  const double yaw = std::atan2(2.0 * (q.w * q.z), 1.0 - 2.0 * (q.z * q.z));

  if (pos.z <= 0.0)
  {
    response->success = false;
    response->message = "invalid target z";
    RCLCPP_ERROR(LOGGER, "目标 z=%.4f 不合法（应在桌面之上）", pos.z);
    return;
  }

  P.cube_x = pos.x;
  P.cube_y = pos.y;
  P.cube_z = pos.z;
  P.cube_size = std::max<double>(request->cube_size, 0.005);
  P.grasp_yaw = yaw;
  P.update();

  RCLCPP_INFO(LOGGER, "收到抓取请求: (%.4f, %.4f, %.4f) yaw=%.1f° size=%.3f",
              P.cube_x, P.cube_y, P.cube_z, yaw * 180.0 / M_PI, P.cube_size);

  setupPlanningScene(request->target, P.cube_size);

  const bool ok = doTask();
  response->success = ok;
  response->message = last_message_;
  RCLCPP_INFO(LOGGER, "请求结束: success=%d message=%s", ok, response->message.c_str());
}

// 按 stage 顺序执行整条解：
//   - MoveTo/Connect 等有轨迹的 stage → 把该段轨迹发给 move_group 的 /execute_trajectory
//   - GripperGrasp stage → 调夹爪 action（阻塞等结果）
// MTC 0.2.0 本身没有 stage 级执行钩子，所以这一步必须自己做。
bool MTCTaskNode::executeChain(const mtc::SolutionBase& solution)
{
  // 顶层是容器(category)的 SolutionSequence，要递归展开成叶子 stage 的轨迹序列
  std::vector<const mtc::SolutionBase*> chain;
  std::function<void(const mtc::SolutionBase&)> flatten = [&](const mtc::SolutionBase& node) {
    if (const auto* seq = dynamic_cast<const mtc::SolutionSequence*>(&node))
    {
      for (const mtc::SolutionBase* child : seq->solutions())
        flatten(*child);
      return;
    }
    if (const auto* wrapped = dynamic_cast<const mtc::WrappedSolution*>(&node))
    {
      if (wrapped->wrapped() != nullptr)
        flatten(*wrapped->wrapped());
      return;
    }
    chain.push_back(&node);
  };
  flatten(solution);
  RCLCPP_INFO(LOGGER, "执行计划展开为 %zu 段", chain.size());

  for (const mtc::SolutionBase* s : chain)
  {
    const mtc::Stage* stage = s->creator();
    const std::string name = stage ? stage->name() : std::string("(unknown)");

    if (const auto* g = dynamic_cast<const GripperGrasp*>(stage))
    {
      RCLCPP_INFO(LOGGER, "执行 [%s]（夹爪 target=%.3f force=%.1f）", name.c_str(), g->target(),
                  g->force());
      if (dry_run_)
        continue;
      if (!g->execute())
      {
        RCLCPP_ERROR(LOGGER, "stage [%s] 失败，停止执行", name.c_str());
        return false;
      }
      continue;
    }

    const auto* sub = dynamic_cast<const mtc::SubTrajectory*>(s);
    if (sub == nullptr || !sub->trajectory() || sub->trajectory()->getWayPointCount() == 0)
    {
      RCLCPP_INFO(LOGGER, "执行 [%s]（无轨迹，跳过）", name.c_str());
      continue;
    }

    {
      const auto traj = sub->trajectory();
      // 退化轨迹（只有 1 个点 / 时长≈0）不要下发给控制器：
      // JTC 会报 "Current goal preempted by new incoming action"（INVALID_GOAL），
      // 整条执行就被判失败，其实这一段本来就不需要动。
      if (traj->getWayPointCount() <= 1 || traj->getDuration() < 0.05)
      {
        RCLCPP_INFO(LOGGER, "执行 [%s]（无位移，跳过）", name.c_str());
        continue;
      }
      const auto& first = traj->getFirstWayPoint();
      const auto& last = traj->getLastWayPoint();
      RCLCPP_INFO(LOGGER, "执行 [%s]（%zu 个轨迹点） first(j2=%.3f j3=%.3f) last(j2=%.3f j3=%.3f)",
                  name.c_str(), traj->getWayPointCount(), first.getVariablePosition("joint2"),
                  first.getVariablePosition("joint3"), last.getVariablePosition("joint2"),
                  last.getVariablePosition("joint3"));
    }
    if (dry_run_)
      continue;
    if (!runSubTrajectory(*s))
    {
      RCLCPP_ERROR(LOGGER, "stage [%s] 执行失败，停止", name.c_str());
      return false;
    }

    // 关键：等 move_group 的内部状态跟上真机，否则下一段会被判
    // "start point deviates from current robot state"
    if (sub->trajectory()->getWayPointCount() > 0)
    {
      const auto& last = sub->trajectory()->getLastWayPoint();
      if (!waitForState(last, 0.02, 3.0))
        RCLCPP_WARN(LOGGER, "stage [%s] 执行后姿态没完全到位（继续）", name.c_str());
    }
  }
  return true;
}

bool MTCTaskNode::waitForState(const moveit::core::RobotState& target, double tol, double timeout_s)
{
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration<double>(timeout_s);
  while (std::chrono::steady_clock::now() < deadline)
  {
    bool ok = true;
    {
      std::lock_guard<std::mutex> lock(js_mtx_);
      if (js_pos_.empty())
        return false;
      for (const std::string& name : target.getVariableNames())
      {
        const auto it = js_pos_.find(name);
        if (it == js_pos_.end())
          continue;  // 不是单自由度关节（比如不带 finger）
        if (std::abs(it->second - target.getVariablePosition(name)) > tol)
        {
          ok = false;
          break;
        }
      }
    }
    if (ok)
      return true;
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  return false;
}

bool MTCTaskNode::runSubTrajectory(const mtc::SolutionBase& solution)
{
  const auto* sub = dynamic_cast<const mtc::SubTrajectory*>(&solution);
  if (sub == nullptr || !sub->trajectory())
    return true;

  if (!exec_client_->wait_for_action_server(std::chrono::seconds(3)))
  {
    RCLCPP_ERROR(LOGGER, "/arm_controller/follow_joint_trajectory 不可用（控制器没起？）");
    return false;
  }

  moveit_msgs::msg::RobotTrajectory rt;
  sub->trajectory()->getRobotTrajectoryMsg(rt);
  control_msgs::action::FollowJointTrajectory::Goal goal;
  goal.trajectory = rt.joint_trajectory;

  // 用 goal handle 绑定结果：不再用 promise + 广播式回调。
  // 否则任何一条不属于本次 goal 的 result（rclcpp_action 会报 unknown result
  // response）都会把 promise 提前置值 → "轨迹其实成功了却报失败"（runbook §16）。
  const auto t_send = std::chrono::steady_clock::now();
  auto gh_future = exec_client_->async_send_goal(goal);
  if (gh_future.wait_for(std::chrono::seconds(5)) != std::future_status::ready)
  {
    RCLCPP_ERROR(LOGGER, "发送 /execute_trajectory goal 超时");
    return false;
  }
  auto gh = gh_future.get();
  if (!gh)
  {
    RCLCPP_ERROR(LOGGER, "  /execute_trajectory 拒绝了 goal");
    return false;
  }

  auto res_future = exec_client_->async_get_result(gh);
  if (res_future.wait_for(std::chrono::seconds(120)) != std::future_status::ready)
  {
    RCLCPP_ERROR(LOGGER, "等轨迹执行结果超时");
    return false;
  }
  const auto wrapped = res_future.get();
  const double dt = std::chrono::duration<double>(std::chrono::steady_clock::now() - t_send).count();
  const bool ok = wrapped.code == rclcpp_action::ResultCode::SUCCEEDED;
  RCLCPP_INFO(LOGGER, "  轨迹结果 code=%d error_code=%d", static_cast<int>(wrapped.code),
              wrapped.result ? wrapped.result->error_code : -1);
  RCLCPP_INFO(LOGGER, "  轨迹结果 ok=%d 用了 %.2f s", ok, dt);
  return ok;
}

// 此函数会创建一个 MoveIt 任务构造函数对象,并设置一些初始属性。
// 在这种情况下,我们将任务名称设置为 "dm_armx pick&place",
// 加载机器人模型,定义一些有用帧的名称,
// 并将这些帧名设置为任务的属性 task.setProperty(property_name, value)。
// 接下来的几个代码块将填写此函数正文。
mtc::Task MTCTaskNode::createTask()
{
  mtc::Task task;
  task.stages()->setName("dm_armx pick&place");
  task.loadRobotModel(node_);

  const auto& arm_group_name = "arm";       // 机械臂的 SRDF 关节组名
  const auto& hand_group_name = "gripper";  // 夹爪的 SRDF 关节组名
  const auto& hand_frame = "link6";         // IK 参考系：必须是 SRDF 组 arm 的 tip（KDL 限制）

  // Set task properties 设置任务级属性
  task.setProperty("group", arm_group_name);
  task.setProperty("eef", hand_group_name);
  task.setProperty("ik_frame", hand_frame);

  auto stage_state_current = std::make_unique<mtc::stages::CurrentState>("current");
  task.add(std::move(stage_state_current));

  // 放在最前面：否则起点的"橡皮擦"检查（CheckStartStateCollision）会因为掌部贴着方块直接失败
  auto stage_allow = std::make_unique<mtc::stages::ModifyPlanningScene>("allow cube collisions");
  stage_allow->allowCollisions({ "finger_left_link", "finger_right_link", "end_link" }, { "cube" }, true);
  task.add(std::move(stage_allow));

  // M1: 先只放 home / ready 两个命名状态，验证 group 名与编译链路。
  // 注意 joint_limits.yaml 的 default_velocity_scaling_factor 不会被 MTC 自动读取，
  // 这里显式设成 0.1，与真机 0.5 rad/s × 0.1 保持一致。
  auto stage_home = std::make_unique<mtc::stages::MoveTo>(
      "home", std::make_shared<mtc::solvers::PipelinePlanner>(node_));
  stage_home->setGroup(arm_group_name);
  stage_home->setGoal("home");
  stage_home->setTimeout(P.stage_timeout);
  task.add(std::move(stage_home));

  auto stage_ready = std::make_unique<mtc::stages::MoveTo>(
      "ready", std::make_shared<mtc::solvers::PipelinePlanner>(node_));
  stage_ready->setGroup(arm_group_name);
  stage_ready->setGoal("ready");
  stage_ready->setTimeout(P.stage_timeout);
  task.add(std::move(stage_ready));

  // M2: 用写死的方块坐标落 pre-grasp + descend，验证 TCP 偏移与抓取姿态。
  // ik_frame 仍是 end_link，但目标位姿按"两指中心"（TCP）给，偏移由 setIKFrame 传进去。
  const Eigen::Isometry3d& tcp = P.tcp_iso;  // link6 → 两指中心

  // 方块在场景里，顶抓时两指必然"碰到"它（3cm 方块 vs 两指间距 3cm），
  // 不放开碰撞检查 descend 一定失败。只放夹爪三个 link，别放开整条臂。
  // 接近前必须先张开：否则闭合着下去会把方块顶跑
  task.add(std::make_unique<GripperGrasp>("open gripper (prepare)", node_, P.grasp_force,
                                          static_cast<float>(P.gripper_open), P.gripper_timeout));

  auto pipeline = std::make_shared<mtc::solvers::PipelinePlanner>(node_);
  pipeline->setMaxVelocityScalingFactor(P.vel_scale);
  pipeline->setMaxAccelerationScalingFactor(P.acc_scale);

  auto cartesian = std::make_shared<mtc::solvers::CartesianPath>();
  cartesian->setStepSize(0.005);
  cartesian->setMinFraction(0.9);
  cartesian->setMaxVelocityScalingFactor(P.vel_scale);
  cartesian->setMaxAccelerationScalingFactor(P.acc_scale);

  auto stage_pre_grasp = std::make_unique<mtc::stages::MoveTo>("pre-grasp", pipeline);
  stage_pre_grasp->setGroup(arm_group_name);
  stage_pre_grasp->setIKFrame(tcp, hand_frame);
  stage_pre_grasp->setGoal(makePose(P.cube_x, P.cube_y, P.cube_z + P.approach_h));
  stage_pre_grasp->setTimeout(P.stage_timeout);
  task.add(std::move(stage_pre_grasp));

  auto stage_descend = std::make_unique<mtc::stages::MoveTo>("descend", cartesian);
  stage_descend->setGroup(arm_group_name);
  stage_descend->setIKFrame(tcp, hand_frame);
  stage_descend->setGoal(makePose(P.cube_x, P.cube_y, P.cube_z));
  stage_descend->setTimeout(P.stage_timeout);
  task.add(std::move(stage_descend));

  // ---------------- M3: 闭合 → attach → 抬起 → 放置 → 张开 → detach → 回位 ----------------
  // 夹爪开合在 M4 才会接 GripperGrasp.action；这里先用空的 ModifyPlanningScene 占位，
  // 保证 stage 树和执行顺序已经排好（空 diff 只透传状态，不产生轨迹）。
  // 夹爪闭合力控：规划期透传，执行期由 executeChain() 调 action
  task.add(std::make_unique<GripperGrasp>("close gripper", node_, P.grasp_force,
                                          static_cast<float>(P.gripper_close), P.gripper_timeout));

  auto stage_attach = std::make_unique<mtc::stages::ModifyPlanningScene>("attach cube");
  stage_attach->attachObject("cube", "link6");   // attach 到 SRDF end_effector 的 parent_link（不是 "gripper"，那是 ee 名不是 link）
  task.add(std::move(stage_attach));

  auto stage_lift = std::make_unique<mtc::stages::MoveTo>("lift", cartesian);
  stage_lift->setGroup(arm_group_name);
  stage_lift->setIKFrame(tcp, hand_frame);
  stage_lift->setGoal(makePose(P.cube_x, P.cube_y, P.cube_z + P.lift_h));
  stage_lift->setTimeout(P.stage_timeout);
  task.add(std::move(stage_lift));

  // place 是 arm 组的关节状态 → 先 FK 出它的 TCP 位姿，再用位姿做 pre-place / place，
  // 这样"下降是直线"且落点就是 place 那个关节姿态对应的 TCP。
  const auto* arm_jmg = task.getRobotModel()->getJointModelGroup(arm_group_name);
  moveit::core::RobotState place_state(task.getRobotModel());
  place_state.setToDefaultValues();
  place_state.setToDefaultValues(arm_jmg, "place");
  place_state.update();
  const Eigen::Isometry3d place_tcp = place_state.getGlobalLinkTransform(hand_frame) * tcp;
  const std::string model_frame = task.getRobotModel()->getModelFrame();
  RCLCPP_INFO(LOGGER, "place TCP: (%.3f, %.3f, %.3f) in %s", place_tcp.translation().x(),
              place_tcp.translation().y(), place_tcp.translation().z(), model_frame.c_str());

  auto stage_pre_place = std::make_unique<mtc::stages::MoveTo>("pre-place", pipeline);
  stage_pre_place->setGroup(arm_group_name);
  stage_pre_place->setIKFrame(tcp, hand_frame);
  stage_pre_place->setGoal(makePoseFromIso(place_tcp, model_frame, P.place_h));
  stage_pre_place->setTimeout(P.stage_timeout);
  task.add(std::move(stage_pre_place));

  auto stage_place = std::make_unique<mtc::stages::MoveTo>("place", cartesian);
  stage_place->setGroup(arm_group_name);
  stage_place->setIKFrame(tcp, hand_frame);
  stage_place->setGoal(makePoseFromIso(place_tcp, model_frame, 0.0));
  stage_place->setTimeout(P.stage_timeout);
  task.add(std::move(stage_place));

  task.add(std::make_unique<GripperGrasp>("open gripper", node_, P.grasp_force,
                                          static_cast<float>(P.gripper_open), P.gripper_timeout));

  auto stage_detach = std::make_unique<mtc::stages::ModifyPlanningScene>("detach cube");
  stage_detach->detachObject("cube", "link6");
  task.add(std::move(stage_detach));

  auto stage_retreat = std::make_unique<mtc::stages::MoveTo>("retreat", cartesian);
  stage_retreat->setGroup(arm_group_name);
  stage_retreat->setIKFrame(tcp, hand_frame);
  stage_retreat->setGoal(makePoseFromIso(place_tcp, model_frame, P.place_h));
  stage_retreat->setTimeout(P.stage_timeout);
  task.add(std::move(stage_retreat));

  auto stage_ready_return = std::make_unique<mtc::stages::MoveTo>(
      "ready (return)", std::make_shared<mtc::solvers::PipelinePlanner>(node_));
  stage_ready_return->setGroup(arm_group_name);
  stage_ready_return->setGoal("ready");
  stage_ready_return->setTimeout(P.stage_timeout);
  task.add(std::move(stage_ready_return));

  auto stage_home_return = std::make_unique<mtc::stages::MoveTo>(
      "home (return)", std::make_shared<mtc::solvers::PipelinePlanner>(node_));
  stage_home_return->setGroup(arm_group_name);
  stage_home_return->setGoal("home");
  stage_home_return->setTimeout(P.stage_timeout);
  task.add(std::move(stage_home_return));

  // 收尾：回到 home 后把夹爪闭合（需求：home 处夹爪是闭合状态）
  task.add(std::make_unique<GripperGrasp>("close gripper (home)", node_, P.grasp_force,
                                          static_cast<float>(P.gripper_close), P.gripper_timeout));

  RCLCPP_INFO(LOGGER, "task stages: %zu", task.stages()->numChildren());
  return task;
}

// ============================================================================
// MTCServiceFacade：MTC 的 lifecycle 门面
//
// 为什么需要它：这个 ROS 版本的 rclcpp_lifecycle::LifecycleNode 不再是 rclcpp::Node
// 的子类，而 MoveIt Task Constructor 的 Task::loadRobotModel() 和
// solvers::PipelinePlanner() 都硬编码要求 rclcpp::Node::SharedPtr。所以做不到
// "让 MTC 直接跑在 LifecycleNode 里"。
//
// 做法：一个进程里放两个节点
//   * mtc_node     （普通 rclcpp::Node）—— MTC 全部逻辑，/pick_place/run 服务在这里
//   * mtc_tutorial （LifecycleNode）   —— 只做状态门面，被 lifecycle_manager 托管
// 门面 on_activate 时才让 mtc_node 建服务；on_deactivate 时先确认没在跑再撤销服务
// （执行中拒绝被停，避免服务被删了任务还在动）。
// ============================================================================
class MTCServiceFacade : public rclcpp_lifecycle::LifecycleNode
{
public:
  using CallbackReturn =
      rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

  explicit MTCServiceFacade(std::shared_ptr<MTCTaskNode> task)
    : rclcpp_lifecycle::LifecycleNode("mtc_tutorial"), task_(std::move(task))
  {
    RCLCPP_INFO(get_logger(),
                "mtc_tutorial 已创建（unconfigured）：等 lifecycle_manager 或 "
                "`ros2 lifecycle set /mtc_tutorial configure`");
  }

  CallbackReturn on_configure(const rclcpp_lifecycle::State&) override
  {
    RCLCPP_INFO(get_logger(), "configure 完成");
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_activate(const rclcpp_lifecycle::State&) override
  {
    task_->start();
    RCLCPP_INFO(get_logger(), "activate 完成: /pick_place/run 已开放");
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_deactivate(const rclcpp_lifecycle::State&) override
  {
    if (task_->busy()) {
      RCLCPP_ERROR(get_logger(),
                   "任务执行中，拒绝 deactivate（等它跑完或先 cancel 当前请求）");
      return CallbackReturn::FAILURE;
    }
    task_->stop();
    RCLCPP_INFO(get_logger(), "deactivate 完成");
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_cleanup(const rclcpp_lifecycle::State&) override
  {
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_shutdown(const rclcpp_lifecycle::State&) override
  {
    return CallbackReturn::SUCCESS;
  }

private:
  std::shared_ptr<MTCTaskNode> task_;
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);

  rclcpp::NodeOptions options;
  options.automatically_declare_parameters_from_overrides(true);

  auto mtc_task_node = std::make_shared<MTCTaskNode>(options);
  auto facade = std::make_shared<MTCServiceFacade>(mtc_task_node);

  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(mtc_task_node->getNodeBaseInterface());
  // LifecycleNode 不是 rclcpp::Node 的子类，只能加 node base interface
  executor.add_node(facade->get_node_base_interface());
  executor.spin();

  rclcpp::shutdown();
  return 0;
}
