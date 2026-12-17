// 来源：本项目编写。结构参考 ROS 2 Humble gazebo_plugins 的
//       gazebo_ros_joint_state_publisher.cpp
//       （gazebo_ros::Node::Get + ConnectWorldUpdateBegin 的写法）。
//
// 作用：给一个关节加“速度电机”。订阅 std_msgs/Float64 目标角速度，
//       每个物理步调用 Joint::SetParam("vel")，让 Gazebo 按物理步
//       真正积分出 link 角速度。
//
// 为什么需要它：
//   gazebo_ros_joint_pose_trajectory 用 Joint::SetPosition() 每帧瞬移关节，
//   并且 SetWorldPose 会清零整车 link 速度，导致 IMU 陀螺恒为 0、
//   底盘速度被反复抹掉。速度电机由物理引擎积分，速度和姿态一致。
//
// SDF 参数：
//   <joint_name>  目标关节名（必填）
//   <topic>       目标角速度话题，默认 /sentry/gimbal_controller/bigyaw_velocity
//   <max_force>   速度电机最大力矩，默认 50 N*m；设为 0 关节不会动

#include <gazebo/common/Events.hh>
#include <gazebo/common/Plugin.hh>
#include <gazebo/physics/Joint.hh>
#include <gazebo/physics/Model.hh>
#include <gazebo_ros/node.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64.hpp>

#include <atomic>
#include <memory>
#include <string>

namespace gazebo
{

class my_gazebo_ros_joint_velocity : public ModelPlugin
{
public:
  void Load(physics::ModelPtr model, sdf::ElementPtr sdf) override
  {
    node_ = gazebo_ros::Node::Get(sdf);

    if (!sdf->HasElement("joint_name")) {
      RCLCPP_ERROR(node_->get_logger(), "Plugin missing <joint_name>");
      return;
    }
    const std::string joint_name = sdf->Get<std::string>("joint_name");
    joint_ = model->GetJoint(joint_name);
    if (!joint_) {
      RCLCPP_ERROR(node_->get_logger(), "Joint [%s] does not exist", joint_name.c_str());
      return;
    }

    const std::string topic =
        sdf->Get<std::string>("topic", "/sentry/gimbal_controller/bigyaw_velocity").first;
    max_force_ = sdf->Get<double>("max_force", 50.0).first;

    // 打开速度电机：fmax 是最大力矩，不设置时电机不出力。
    joint_->SetParam("fmax", 0, max_force_);

    sub_ = node_->create_subscription<std_msgs::msg::Float64>(
        topic, 10,
        [this](std_msgs::msg::Float64::SharedPtr msg) {
          target_velocity_.store(msg->data);
        });

    update_conn_ = event::Events::ConnectWorldUpdateBegin(
        std::bind(&my_gazebo_ros_joint_velocity::OnUpdate, this, std::placeholders::_1));

    RCLCPP_INFO(node_->get_logger(),
                "Joint [%s] velocity motor on [%s], fmax %.1f",
                joint_name.c_str(), topic.c_str(), max_force_);
  }

private:
  void OnUpdate(const common::UpdateInfo &)
  {
    joint_->SetParam("vel", 0, target_velocity_.load());
  }

  gazebo_ros::Node::SharedPtr node_;
  physics::JointPtr joint_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr sub_;
  event::ConnectionPtr update_conn_;
  std::atomic<double> target_velocity_{0.0};
  double max_force_{50.0};
};

GZ_REGISTER_MODEL_PLUGIN(my_gazebo_ros_joint_velocity)

}  // namespace gazebo