#include <fstream>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"

#include "sensor_msgs/msg/point_cloud2.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"

#include "tf2/LinearMath/Quaternion.h"
#include "tf2_ros/transform_broadcaster.h"

class LidarOdometryNode : public rclcpp::Node
{
public:
  LidarOdometryNode()
  : Node("lidar_odometry")
  {
    input_topic_ = this->declare_parameter<std::string>("input_topic", "/ouster/points");
    odom_frame_ = this->declare_parameter<std::string>("odom_frame", "odom");
    publish_tf_ = this->declare_parameter<bool>("publish_tf", true);
    publish_odometry_ = this->declare_parameter<bool>("publish_odometry", true);
    dump_estimates_ = this->declare_parameter<bool>("dump_estimates", true);
    estimate_path_ = this->declare_parameter<std::string>("estimate_path", "./estimate.txt");

    if (dump_estimates_) {
      estimate_file_.open(estimate_path_, std::ios::out);

      if (!estimate_file_.is_open()) {
        RCLCPP_ERROR(
          this->get_logger(),
          "Could not open estimate file: %s",
          estimate_path_.c_str()
        );
      } else {
        RCLCPP_INFO(
          this->get_logger(),
          "Writing pose estimates to: %s",
          estimate_path_.c_str()
        );
      }
    }

    if (publish_tf_) {
      tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    }

    if (publish_odometry_) {
      odometry_publisher_ = this->create_publisher<nav_msgs::msg::Odometry>(
        "/odom",
        10
      );
    }

    auto qos = rclcpp::SensorDataQoS();

    pointcloud_subscriber_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
      input_topic_,
      qos,
      std::bind(&LidarOdometryNode::pointcloud_callback, this, std::placeholders::_1)
    );

    RCLCPP_INFO(
      this->get_logger(),
      "LiDAR odometry node started. Subscribing to: %s",
      input_topic_.c_str()
    );
  }

  ~LidarOdometryNode()
  {
    if (estimate_file_.is_open()) {
      estimate_file_.close();
    }
  }

private:
  void pointcloud_callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    if (!initialized_) {
      initialized_ = true;
      first_timestamp_ = msg->header.stamp;

      RCLCPP_INFO(
        this->get_logger(),
        "Received first cloud. Initializing odometry frame '%s'.",
        odom_frame_.c_str()
      );
    }

    const std::string child_frame = msg->header.frame_id;

    const double tx = 0.0;
    const double ty = 0.0;
    const double tz = 0.0;

    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, 0.0);
    q.normalize();

    if (publish_tf_ && tf_broadcaster_) {
      publish_tf_transform(msg, child_frame, tx, ty, tz, q);
    }

    if (publish_odometry_ && odometry_publisher_) {
      publish_odometry_message(msg, child_frame, tx, ty, tz, q);
    }

    if (dump_estimates_ && estimate_file_.is_open()) {
      dump_estimate(msg, tx, ty, tz, q);
    }

    RCLCPP_INFO_THROTTLE(
      this->get_logger(),
      *this->get_clock(),
      1000,
      "Processed cloud: frame=%s, width=%u, height=%u",
      child_frame.c_str(),
      msg->width,
      msg->height
    );
  }

  void publish_tf_transform(
    const sensor_msgs::msg::PointCloud2::SharedPtr msg,
    const std::string & child_frame,
    double tx,
    double ty,
    double tz,
    const tf2::Quaternion & q)
  {
    geometry_msgs::msg::TransformStamped transform;

    transform.header.stamp = msg->header.stamp;
    transform.header.frame_id = odom_frame_;
    transform.child_frame_id = child_frame;

    transform.transform.translation.x = tx;
    transform.transform.translation.y = ty;
    transform.transform.translation.z = tz;

    transform.transform.rotation.x = q.x();
    transform.transform.rotation.y = q.y();
    transform.transform.rotation.z = q.z();
    transform.transform.rotation.w = q.w();

    tf_broadcaster_->sendTransform(transform);
  }

  void publish_odometry_message(
    const sensor_msgs::msg::PointCloud2::SharedPtr msg,
    const std::string & child_frame,
    double tx,
    double ty,
    double tz,
    const tf2::Quaternion & q)
  {
    nav_msgs::msg::Odometry odom_msg;

    odom_msg.header.stamp = msg->header.stamp;
    odom_msg.header.frame_id = odom_frame_;
    odom_msg.child_frame_id = child_frame;

    odom_msg.pose.pose.position.x = tx;
    odom_msg.pose.pose.position.y = ty;
    odom_msg.pose.pose.position.z = tz;

    odom_msg.pose.pose.orientation.x = q.x();
    odom_msg.pose.pose.orientation.y = q.y();
    odom_msg.pose.pose.orientation.z = q.z();
    odom_msg.pose.pose.orientation.w = q.w();

    odometry_publisher_->publish(odom_msg);
  }

  void dump_estimate(
    const sensor_msgs::msg::PointCloud2::SharedPtr msg,
    double tx,
    double ty,
    double tz,
    const tf2::Quaternion & q)
  {
    const double timestamp =
      static_cast<double>(msg->header.stamp.sec) +
      static_cast<double>(msg->header.stamp.nanosec) * 1e-9;

    estimate_file_
      << timestamp << " "
      << tx << " "
      << ty << " "
      << tz << " "
      << q.x() << " "
      << q.y() << " "
      << q.z() << " "
      << q.w() << "\n";
  }

  std::string input_topic_;
  std::string odom_frame_;
  bool publish_tf_;
  bool publish_odometry_;
  bool dump_estimates_;
  std::string estimate_path_;

  bool initialized_ = false;
  builtin_interfaces::msg::Time first_timestamp_;

  std::ofstream estimate_file_;

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr pointcloud_subscriber_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odometry_publisher_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LidarOdometryNode>());
  rclcpp::shutdown();
  return 0;
}
