// 来源：本项目编写。结构参考 ROS 2 Humble gazebo_plugins 的
//       gazebo_ros_planar_move.cpp（ModelPlugin + ConnectWorldUpdateBegin）。
// 作用：用来取代Gazebo官方`libgazebo_ros_planar_move.so`I（每个物理步把！！【整个模型】！！的速度直接设成/cmd_vel指定的值，云台电机刚积分出来的角速度，下一个物理步就被底盘插件抹掉）
//       平面底盘驱动。订阅 cmd_vel，只对 base_link 设置线速度和角速度，并发布 odom 与 odom -> base_link 的 TF。
// 为什么不用官方 gazebo_ros_planar_move：
//   官方插件每个物理步对整个 model 调用 SetLinearVel/SetAngularVel，
//   会把云台三个关节的角速度一起清零，云台速度电机和 IMU 陀螺会周期归零。
//   这里只操作 base_link，上部关节继续由物理引擎驱动。
//
// 话题（节点命名空间由 SDF <ros><namespace> 决定，当前为 /sentry）：
//   订阅 cmd_vel  -> /sentry/cmd_vel
//   发布 odom     -> /sentry/odom
//   TF           odom -> base_link（/tf）
// SDF 参数：无。

#include <gazebo/common/Events.hh>
#include <gazebo/common/Plugin.hh>
#include <gazebo/physics/Link.hh>
#include <gazebo/physics/Model.hh>
#include <gazebo_ros/conversions/builtin_interfaces.hpp>
#include <gazebo_ros/conversions/geometry_msgs.hpp>
#include <gazebo_ros/node.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <tf2_ros/transform_broadcaster.h>

#include <cmath>
#include <memory>
#include <mutex>

namespace gazebo
{

class my_gazebo_ros_planar_move : public ModelPlugin
{
public:
  void Load(physics::ModelPtr model, sdf::ElementPtr sdf) override
  {
    node_ = gazebo_ros::Node::Get(sdf);
    base_ = model->GetLink("base_link");
    if (!base_) {
      RCLCPP_ERROR(node_->get_logger(), "Planar base requires link [base_link]");
      return;
    }

    // 记录出生高度，之后每个物理步都把底盘拉回这个高度。
    height_ = base_->WorldPose().Pos().Z();
    odom_pub_ = node_->create_publisher<nav_msgs::msg::Odometry>("odom", 10);
    tf_ = std::make_unique<tf2_ros::TransformBroadcaster>(node_);
    cmd_sub_ = node_->create_subscription<geometry_msgs::msg::Twist>(
      "cmd_vel", 10, [this](const geometry_msgs::msg::Twist & cmd) {
        std::lock_guard<std::mutex> lock(cmd_mutex_);
        cmd_ = cmd;
      });
    update_ = event::Events::ConnectWorldUpdateBegin(
      [this](const common::UpdateInfo & info) { OnUpdate(info.simTime); });
  }

  void Reset() override
  {
    std::lock_guard<std::mutex> lock(cmd_mutex_);
    cmd_ = geometry_msgs::msg::Twist();
  }

private:
  void OnUpdate(const common::Time & stamp)
  {
    const auto pose = base_->WorldPose();
    const double yaw = pose.Rot().Yaw();
    const double c = std::cos(yaw);
    const double s = std::sin(yaw);

    // 里程计与 TF 按 50Hz 发布（物理步 500Hz，没必要每步都发）。
    if (stamp < last_odom_stamp_ || (stamp - last_odom_stamp_).Double() >= 0.02) {
      nav_msgs::msg::Odometry odom;
      odom.header.stamp = gazebo_ros::Convert<builtin_interfaces::msg::Time>(stamp);
      odom.header.frame_id = "odom";
      odom.child_frame_id = "base_link";
      odom.pose.pose = gazebo_ros::Convert<geometry_msgs::msg::Pose>(pose);
      const auto velocity = base_->WorldLinearVel();
      odom.twist.twist.linear.x = c * velocity.X() + s * velocity.Y();
      odom.twist.twist.linear.y = -s * velocity.X() + c * velocity.Y();
      odom.twist.twist.angular.z = base_->WorldAngularVel().Z();
      odom.pose.covariance[0] = odom.pose.covariance[7] = 1e-5;
      odom.pose.covariance[14] = odom.pose.covariance[21] = odom.pose.covariance[28] = 1e12;
      odom.pose.covariance[35] = 1e-3;
      odom.twist.covariance = odom.pose.covariance;
      odom_pub_->publish(odom);

      geometry_msgs::msg::TransformStamped transform;
      transform.header = odom.header;
      transform.child_frame_id = odom.child_frame_id;
      transform.transform = gazebo_ros::Convert<geometry_msgs::msg::Transform>(pose);
      tf_->sendTransform(transform);
      last_odom_stamp_ = stamp;
    }

    geometry_msgs::msg::Twist cmd;
    {
      std::lock_guard<std::mutex> lock(cmd_mutex_);
      cmd = cmd_;
    }

    // 平面底盘保持出生高度，并把倾角修正量旋转到世界坐标系。
    // 速度只施加给 base_link，碰撞和上部关节仍参与物理计算。
    constexpr double level_gain = 5.0;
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
  gazebo_ros::Node::SharedPtr node_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  std::mutex cmd_mutex_;
  geometry_msgs::msg::Twist cmd_;
  common::Time last_odom_stamp_;
  double height_ = 0.0;
  event::ConnectionPtr update_;
};

GZ_REGISTER_MODEL_PLUGIN(my_gazebo_ros_planar_move)

}  // namespace gazebo