#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <std_msgs/msg/string.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <moveit_msgs/msg/collision_object.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <thread>
#include <atomic>
#include <cmath>

using namespace std::chrono_literals;
using std::placeholders::_1;

const std::string PLANNING_GROUP    = "panda_arm";
const std::string EEF_LINK          = "panda_hand";
const double MOVE_COOLDOWN_SEC      = 2.0;
const double MIN_MOVE_DISTANCE      = 0.03;
const double PLANNING_TIME_SEC      = 5.0;
const double MAX_VELOCITY_SCALE     = 0.3;
const double MAX_ACCEL_SCALE        = 0.3;
const int    MAX_PLAN_RETRIES       = 3;
const double WS_X_MIN=0.2, WS_X_MAX=0.7;
const double WS_Y_MIN=-0.4,WS_Y_MAX=0.4;
const double WS_Z_MIN=0.1, WS_Z_MAX=0.8;

class MoveitController : public rclcpp::Node {
public:
  MoveitController()
  : Node("moveit_controller",
         rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true)),
    is_moving_(false), moveit_ready_(false), total_moves_(0), failed_plans_(0)
  {
    target_sub_ = create_subscription<geometry_msgs::msg::PointStamped>(
        "/target_pose", 10, std::bind(&MoveitController::on_target, this, _1));
    status_sub_ = create_subscription<std_msgs::msg::String>(
        "/vision_status", 10, std::bind(&MoveitController::on_status, this, _1));
    last_move_time_ = now() - rclcpp::Duration::from_seconds(MOVE_COOLDOWN_SEC + 1.0);
    last_target_.x = last_target_.y = last_target_.z = -999.0;
    RCLCPP_INFO(get_logger(),
      "\n╔══════════════════════════════════╗\n"
      "║  TWA MoveIt Controller READY     ║\n"
      "║  Waiting: /target_pose           ║\n"
      "╚══════════════════════════════════╝");
  }

  void init_moveit() {
    RCLCPP_INFO(get_logger(), "Connecting to MoveIt 2 move_group...");
    move_group_ = std::make_shared<moveit::planning_interface::MoveGroupInterface>(
        shared_from_this(), PLANNING_GROUP);
    move_group_->setPlanningTime(PLANNING_TIME_SEC);
    move_group_->setMaxVelocityScalingFactor(MAX_VELOCITY_SCALE);
    move_group_->setMaxAccelerationScalingFactor(MAX_ACCEL_SCALE);
    move_group_->setNumPlanningAttempts(MAX_PLAN_RETRIES);
    move_group_->setPlannerId("RRTConnect");
    planning_scene_ = std::make_shared<moveit::planning_interface::PlanningSceneInterface>();
    add_table();
    go_home();
    moveit_ready_.store(true);
    RCLCPP_INFO(get_logger(), "MoveIt 2 ready | EEF: %s", EEF_LINK.c_str());
  }

private:
  void on_target(const geometry_msgs::msg::PointStamped::SharedPtr msg) {
    if (!moveit_ready_.load() || is_moving_.load()) return;
    if ((now() - last_move_time_).seconds() < MOVE_COOLDOWN_SEC) return;
    const auto& p = msg->point;
    double dist = std::sqrt(std::pow(p.x-last_target_.x,2)+
                            std::pow(p.y-last_target_.y,2)+
                            std::pow(p.z-last_target_.z,2));
    if (dist < MIN_MOVE_DISTANCE && last_target_.x != -999.0) return;
    if (!in_ws(p.x,p.y,p.z)) {
      RCLCPP_WARN(get_logger(),"Target OOB (%.3f,%.3f,%.3f)",p.x,p.y,p.z); return;
    }
    last_target_=p; last_move_time_=now(); is_moving_.store(true);
    RCLCPP_INFO(get_logger(),"→ Moving (%.3f,%.3f,%.3f)",p.x,p.y,p.z);
    std::thread([this,t=p](){ execute(t); is_moving_.store(false); }).detach();
  }

  void on_status(const std_msgs::msg::String::SharedPtr msg) {
    if (msg->data != last_status_) {
      last_status_ = msg->data;
      RCLCPP_INFO_THROTTLE(get_logger(),*get_clock(),3000,"[Vision] %s",msg->data.c_str());
    }
  }

  void execute(const geometry_msgs::msg::Point t) {
    geometry_msgs::msg::Pose pose;
    pose.position = t;
    tf2::Quaternion q; q.setRPY(M_PI,0.0,0.0); q.normalize();
    pose.orientation = tf2::toMsg(q);
    move_group_->setPoseTarget(pose, EEF_LINK);
    moveit::planning_interface::MoveGroupInterface::Plan plan;
    bool ok = false;
    for (int i=1; i<=MAX_PLAN_RETRIES; ++i) {
      if (move_group_->plan(plan)==moveit::core::MoveItErrorCode::SUCCESS){ok=true;break;}
      RCLCPP_WARN(get_logger(),"Plan attempt %d/%d failed",i,MAX_PLAN_RETRIES);
      std::this_thread::sleep_for(200ms);
    }
    if (!ok){failed_plans_++;move_group_->clearPoseTargets();return;}
    if (move_group_->execute(plan)==moveit::core::MoveItErrorCode::SUCCESS)
      RCLCPP_INFO(get_logger(),"Moved! Total: %d",++total_moves_);
    else RCLCPP_ERROR(get_logger(),"Execution failed");
    move_group_->clearPoseTargets();
  }

  void go_home() {
    move_group_->setNamedTarget("ready");
    moveit::planning_interface::MoveGroupInterface::Plan p;
    if (move_group_->plan(p)==moveit::core::MoveItErrorCode::SUCCESS) {
      move_group_->execute(p);
      RCLCPP_INFO(get_logger(),"Arm at home");
    }
  }

  void add_table() {
    moveit_msgs::msg::CollisionObject tbl;
    tbl.header.frame_id = move_group_->getPlanningFrame();
    tbl.id = "table";
    shape_msgs::msg::SolidPrimitive box;
    box.type = shape_msgs::msg::SolidPrimitive::BOX;
    box.dimensions = {1.5,1.5,0.05};
    geometry_msgs::msg::Pose tp;
    tp.position.x=0.4;tp.position.y=0.0;tp.position.z=-0.05;tp.orientation.w=1.0;
    tbl.primitives.push_back(box);
    tbl.primitive_poses.push_back(tp);
    tbl.operation = moveit_msgs::msg::CollisionObject::ADD;
    planning_scene_->applyCollisionObject(tbl);
    RCLCPP_INFO(get_logger(),"Table collision added");
  }

  bool in_ws(double x,double y,double z){
    return x>=WS_X_MIN&&x<=WS_X_MAX&&y>=WS_Y_MIN&&y<=WS_Y_MAX&&z>=WS_Z_MIN&&z<=WS_Z_MAX;
  }

  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr target_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr status_sub_;
  std::shared_ptr<moveit::planning_interface::MoveGroupInterface> move_group_;
  std::shared_ptr<moveit::planning_interface::PlanningSceneInterface> planning_scene_;
  std::atomic<bool> is_moving_, moveit_ready_;
  rclcpp::Time last_move_time_;
  geometry_msgs::msg::Point last_target_;
  std::string last_status_;
  int total_moves_, failed_plans_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto exec = std::make_shared<rclcpp::executors::MultiThreadedExecutor>();
  auto node = std::make_shared<MoveitController>();
  exec->add_node(node);
  std::thread spin([&exec](){ exec->spin(); });
  std::this_thread::sleep_for(500ms);
  node->init_moveit();
  spin.join();
  rclcpp::shutdown();
  return 0;
}
