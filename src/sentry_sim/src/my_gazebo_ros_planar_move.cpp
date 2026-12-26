// 来源：本项目编写。结构参考 ROS 2 Humble gazebo_plugins 的
//       gazebo_ros_planar_move.cpp（ModelPlugin + ConnectWorldUpdateBegin）。
// 作用：仿真底盘驱动插件，订阅 /sentry/cmd_vel 并输出实测底盘速度。
//       订阅 /sentry/cmd_vel，每个物理步只对 base_link 设置线速度和角速度，并保持出生高度和近水平姿态。
//       lio_odom_bridge 是唯一导航里程计/TF 发布者；本插件提供相对底盘运动反馈，
//       供仿真中 LIO 退化时融合使用。
//
// 为什么不用官方 gazebo_ros_planar_move：
//   官方插件每个物理步对整个 model 调用 SetLinearVel/SetAngularVel，
//   会把云台三个关节的角速度一起清零，云台速度电机和 IMU 陀螺会周期归零。
//   这里只操作 base_link，上部关节继续由物理引擎驱动。
//
// 话题（节点命名空间由 SDF <ros><namespace> 决定，当前为 /sentry）：
//   订阅 cmd_vel -> /sentry/cmd_vel
//   发布 chassis_feedback -> /sentry/chassis_feedback，作为全向底盘速度反馈。
//   发布 chassis_motion -> /sentry/chassis_motion，作为累计相对底盘位移反馈。
// SDF 参数：无。

#include <gazebo/common/Events.hh>
#include <gazebo/common/Plugin.hh>
#include <gazebo/physics/Link.hh>
#include <gazebo/physics/Model.hh>
#include <gazebo_ros/node.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>

#include <chrono>
#include <cmath>
#include <mutex>

namespace gazebo
{

class my_gazebo_ros_planar_move : public ModelPlugin
{
public:
  void Load(physics::ModelPtr model, sdf::ElementPtr sdf) override
  {
    node_ = gazebo_ros::Node::Get(sdf);
    model_ = model;
    base_ = model->GetLink("base_link");
    if (!base_) {
      RCLCPP_ERROR(node_->get_logger(), "Planar base requires link [base_link]");
      return;
    }

    // 记录出生高度，之后每个物理步都把底盘拉回这个高度。
    height_ = base_->WorldPose().Pos().Z();
    feedback_pose_ = base_->WorldPose();
    feedback_origin_ = feedback_pose_;
    feedback_pub_ = node_->create_publisher<geometry_msgs::msg::TwistStamped>(
      "chassis_feedback", 10);
    motion_pub_ = node_->create_publisher<nav_msgs::msg::Odometry>("chassis_motion", 10);
    cmd_sub_ = node_->create_subscription<geometry_msgs::msg::Twist>(
      "cmd_vel", 10, [this](const geometry_msgs::msg::Twist & cmd) {
        std::lock_guard<std::mutex> lock(cmd_mutex_);
        cmd_ = cmd;
        last_cmd_ = std::chrono::steady_clock::now();
      });
    update_ = event::Events::ConnectWorldUpdateBegin(
      [this](const common::UpdateInfo & info) { OnUpdate(info); });
  }

  void Reset() override
  {
    std::lock_guard<std::mutex> lock(cmd_mutex_);
    cmd_ = geometry_msgs::msg::Twist();
    last_cmd_ = {};
    if (base_) {
      feedback_pose_ = base_->WorldPose();
      feedback_origin_ = feedback_pose_;
      last_feedback_ = common::Time();
    }
  }

private:
  void OnUpdate(const common::UpdateInfo & info)
  {
    auto pose = base_->WorldPose();
    // 这是平面底盘模型。中央 10mm 铺装要求底盘高于铺装，洞顶又只有
    // 约 1.5mm 净空。仅在实际偏离平面时校正 Z、roll、pitch，
    // 保留水平位置、yaw 和全部关节角，避免底盘边缘卡住低铺装或碰洞顶。
    if (std::abs(pose.Pos().Z() - height_) > 0.0005 ||
      std::abs(pose.Rot().Roll()) > 0.002 ||
      std::abs(pose.Rot().Pitch()) > 0.002)
    {
      pose.Pos().Z(height_);
      pose.Rot() = ignition::math::Quaterniond(0.0, 0.0, pose.Rot().Yaw());
      model_->SetLinkWorldPose(pose, base_);
    }
    const double yaw = pose.Rot().Yaw();
    const double c = std::cos(yaw);
    const double s = std::sin(yaw);

    // 使用两个采样点之间的实际位移计算反馈速度，避免碰撞瞬间的接触冲量
    // 被当作持续 20ms 的速度积分。反馈仍会反映底盘撞阻和横向滑移。
    const double feedback_dt = (info.simTime - last_feedback_).Double();
    if (feedback_dt < 0.0 || feedback_dt >= 0.02) {
      geometry_msgs::msg::TwistStamped feedback;
      feedback.header.stamp.sec = info.simTime.sec;
      feedback.header.stamp.nanosec = info.simTime.nsec;
      feedback.header.frame_id = "base_link";
      if (feedback_dt > 0.0 && feedback_dt <= 0.1) {
        const auto delta = (pose.Pos() - feedback_pose_.Pos()) / feedback_dt;
        const double yaw_delta = std::atan2(
          std::sin(yaw - feedback_pose_.Rot().Yaw()),
          std::cos(yaw - feedback_pose_.Rot().Yaw()));
        const double mid_yaw = yaw - yaw_delta / 2.0;
        feedback.twist.linear.x = std::cos(mid_yaw) * delta.X() + std::sin(mid_yaw) * delta.Y();
        feedback.twist.linear.y = -std::sin(mid_yaw) * delta.X() + std::cos(mid_yaw) * delta.Y();
        feedback.twist.angular.z = yaw_delta / feedback_dt;
      }
      feedback_pub_->publish(feedback);
      // 仿真底盘的相对累计位移，等价于无噪声全向底盘里程计。
      // 不直接发布地图位姿和 TF；融合桥接负责唯一的导航里程计输出。
      const auto displacement = pose.Pos() - feedback_origin_.Pos();
      const double origin_yaw = feedback_origin_.Rot().Yaw();
      const double heading = yaw - origin_yaw;
      nav_msgs::msg::Odometry motion;
      motion.header.stamp = feedback.header.stamp;
      motion.header.frame_id = "chassis_odom";
      motion.child_frame_id = "base_link";
      motion.pose.pose.position.x =
        std::cos(origin_yaw) * displacement.X() + std::sin(origin_yaw) * displacement.Y();
      motion.pose.pose.position.y =
        -std::sin(origin_yaw) * displacement.X() + std::cos(origin_yaw) * displacement.Y();
      motion.pose.pose.orientation.z = std::sin(heading / 2.0);
      motion.pose.pose.orientation.w = std::cos(heading / 2.0);
      motion.twist.twist = feedback.twist;
      motion_pub_->publish(motion);
      last_feedback_ = info.simTime;
      feedback_pose_ = pose;
    }

    geometry_msgs::msg::Twist cmd;
    {
      std::lock_guard<std::mutex> lock(cmd_mutex_);
      if (std::chrono::steady_clock::now() - last_cmd_ < std::chrono::milliseconds(600)) {
        cmd = cmd_;
      }
    }

    // 平面底盘保持出生高度，并把倾角修正量旋转到世界坐标系。
    // 速度只施加给 base_link，碰撞和上部关节仍参与物理计算。
    constexpr double level_gain = 35.0;
    const double roll = pose.Rot().Roll();
    const double pitch = pose.Rot().Pitch();
    base_->SetLinearVel({
      c * cmd.linear.x - s * cmd.linear.y,
      s * cmd.linear.x + c * cmd.linear.y,
      level_gain * (height_ - pose.Pos().Z())});
    base_->SetAngularVel({
      -level_gain * (c * roll - s * pitch),
      -level_gain * (s * roll + c * pitch),
      cmd.angular.z});
  }

  physics::LinkPtr base_;
  physics::ModelPtr model_;
  gazebo_ros::Node::SharedPtr node_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr feedback_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr motion_pub_;
  std::mutex cmd_mutex_;
  geometry_msgs::msg::Twist cmd_;
  std::chrono::steady_clock::time_point last_cmd_{};
  common::Time last_feedback_;
  ignition::math::Pose3d feedback_pose_;
  ignition::math::Pose3d feedback_origin_;
  double height_ = 0.0;
  event::ConnectionPtr update_;
};

GZ_REGISTER_MODEL_PLUGIN(my_gazebo_ros_planar_move)

}  // namespace gazebo
