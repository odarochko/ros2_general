// ORB-SLAM3 RGB-D SLAM as a ROS 2 node, a drop-in SLAM method for launch/slam.launch.py.
//
// Subscribes rgb/image (rgb8), depth/image (32FC1, metres) and rgb/camera_info; writes
// ORB-SLAM3's settings from the first camera_info, then tracks every image pair. Publishes the
// robot's pose as the map -> odom TF, like slam_toolbox and rtabmap: projected to 2D (x, y, yaw),
// with the map frame where the robot's odom frame was when tracking started (the spawn pose).
// No occupancy grid: ORB-SLAM3 builds a sparse map of features.
//
// If ORB-SLAM3 loses tracking for long, it starts a new map with a new origin; the node then
// anchors the new map where the old estimate (and wheel odometry since) put the robot.

#include <cmath>
#include <fstream>
#include <iomanip>
#include <memory>
#include <sstream>
#include <string>

#include <cv_bridge/cv_bridge.hpp>
#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/exact_time.h>
#include <message_filters/synchronizer.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

#include "System.h"

using sensor_msgs::msg::CameraInfo;
using sensor_msgs::msg::Image;
using Sync = message_filters::Synchronizer<message_filters::sync_policies::ExactTime<Image, Image>>;

namespace {

// A 2D pose (x, y, yaw) and its composition.
struct Pose2 {
  double x = 0, y = 0, yaw = 0;
  Pose2 operator*(const Pose2 & o) const {
    return {x + std::cos(yaw) * o.x - std::sin(yaw) * o.y,
            y + std::sin(yaw) * o.x + std::cos(yaw) * o.y, yaw + o.yaw};
  }
  Pose2 inverse() const {
    return {-std::cos(yaw) * x - std::sin(yaw) * y, std::sin(yaw) * x - std::cos(yaw) * y, -yaw};
  }
};

Pose2 to_2d(const Sophus::SE3f & T) {
  const Eigen::Matrix3f R = T.rotationMatrix();
  return {T.translation().x(), T.translation().y(), std::atan2(R(1, 0), R(0, 0))};
}

// A number as ORB-SLAM3's settings need a real one: with a decimal point even when whole, as
// OpenCV reads "320" as an integer and ORB-SLAM3 then refuses it.
std::string real(double v) {
  std::ostringstream s;
  s << std::fixed << std::setprecision(6) << v;
  return s.str();
}

Sophus::SE3f to_sophus(const geometry_msgs::msg::Transform & t) {
  const Eigen::Quaternionf q(t.rotation.w, t.rotation.x, t.rotation.y, t.rotation.z);
  return Sophus::SE3f(q.normalized(), Eigen::Vector3f(t.translation.x, t.translation.y,
                                                      t.translation.z));
}

}  // namespace

class RgbdSlam : public rclcpp::Node {
public:
  RgbdSlam() : Node("orbslam3") {
    vocabulary_ = declare_parameter<std::string>(
      "vocabulary", "/opt/orbslam3/ORB_SLAM3/Vocabulary/ORBvoc.txt");
    base_frame_ = declare_parameter<std::string>("base_frame", "base_link");
    odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
    map_frame_ = declare_parameter<std::string>("map_frame", "map");
    features_ = declare_parameter<int>("features", 1250);
    max_depth_ = declare_parameter<double>("max_depth", 8.0);  // points closer: "close" (trusted)

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    info_sub_ = create_subscription<CameraInfo>(
      "rgb/camera_info", 1, [this](CameraInfo::ConstSharedPtr msg) { start(*msg); });
    // Keep map -> odom current between images, so TF lookups at the latest time succeed.
    timer_ = create_wall_timer(std::chrono::milliseconds(50), [this] { publish(now()); });
  }

  ~RgbdSlam() override {
    if (slam_) {
      slam_->Shutdown();
    }
  }

private:
  void start(const CameraInfo & info) {
    if (slam_) {
      return;
    }
    const std::string settings = "/tmp/orbslam3_rgbd_" + std::to_string(getpid()) + ".yaml";
    std::ofstream f(settings);
    f << "%YAML:1.0\n"
      << "File.version: \"1.0\"\n"
      << "Camera.type: \"PinHole\"\n"
      << "Camera1.fx: " << real(info.k[0]) << "\nCamera1.fy: " << real(info.k[4]) << "\n"
      << "Camera1.cx: " << real(info.k[2]) << "\nCamera1.cy: " << real(info.k[5]) << "\n"
      << "Camera1.k1: 0.0\nCamera1.k2: 0.0\nCamera1.p1: 0.0\nCamera1.p2: 0.0\n"
      << "Camera.width: " << info.width << "\nCamera.height: " << info.height << "\n"
      << "Camera.fps: 15\nCamera.RGB: 1\n"
      // Points within ThDepth * b are "close" and triangulated from one frame.
      << "Stereo.b: 0.1\nStereo.ThDepth: " << real(max_depth_ / 0.1) << "\n"
      << "RGBD.DepthMapFactor: 1.0\n"
      << "ORBextractor.nFeatures: " << features_ << "\n"
      << "ORBextractor.scaleFactor: 1.2\nORBextractor.nLevels: 8\n"
      << "ORBextractor.iniThFAST: 20\nORBextractor.minThFAST: 7\n"
      << "Viewer.KeyFrameSize: 0.05\nViewer.KeyFrameLineWidth: 1.0\nViewer.GraphLineWidth: 0.9\n"
      << "Viewer.PointSize: 2.0\nViewer.CameraSize: 0.08\nViewer.CameraLineWidth: 3.0\n"
      << "Viewer.ViewpointX: 0.0\nViewer.ViewpointY: -0.7\nViewer.ViewpointZ: -1.8\n"
      << "Viewer.ViewpointF: 500.0\n";
    f.close();
    RCLCPP_INFO(get_logger(), "loading the ORB vocabulary (%s), this takes a while",
                vocabulary_.c_str());
    slam_ = std::make_unique<ORB_SLAM3::System>(vocabulary_, settings, ORB_SLAM3::System::RGBD,
                                                false);  // no viewer
    rgb_sub_.subscribe(this, "rgb/image");
    depth_sub_.subscribe(this, "depth/image");
    sync_ = std::make_unique<Sync>(message_filters::sync_policies::ExactTime<Image, Image>(10),
                                   rgb_sub_, depth_sub_);
    sync_->registerCallback(&RgbdSlam::track, this);
    info_sub_.reset();
    RCLCPP_INFO(get_logger(), "ORB-SLAM3 ready");
  }

  void track(const Image::ConstSharedPtr & rgb, const Image::ConstSharedPtr & depth) {
    const double t = rclcpp::Time(rgb->header.stamp).seconds();
    cv::Mat d = cv_bridge::toCvCopy(depth, "32FC1")->image;
    cv::patchNaNs(d, 0.0);
    d.setTo(0.0, d > 100.0);  // no return (inf): no depth, as ORB-SLAM3 expects
    const Sophus::SE3f Tcw = slam_->TrackRGBD(cv_bridge::toCvShare(rgb, "rgb8")->image, d, t);
    const int state = slam_->GetTrackingState();
    if (state == ORB_SLAM3::Tracking::NOT_INITIALIZED) {
      anchored_ = false;  // a new map: anchor it when it starts tracking
    }
    if (state != ORB_SLAM3::Tracking::OK) {
      return;
    }
    Sophus::SE3f T_base_cam;
    Pose2 odom_base;
    try {
      T_base_cam = to_sophus(tf_buffer_->lookupTransform(
        base_frame_, rgb->header.frame_id, tf2::TimePointZero).transform);
      odom_base = to_2d(to_sophus(tf_buffer_->lookupTransform(
        odom_frame_, base_frame_, rgb->header.stamp,
        rclcpp::Duration::from_seconds(0.1)).transform));
    } catch (const tf2::TransformException & e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "%s", e.what());
      return;
    }
    const Sophus::SE3f Twc = Tcw.inverse();  // camera in ORB-SLAM3's map
    if (!anchored_) {
      // The robot is where map -> odom (identity at first) and wheel odometry put it.
      const Pose2 map_base = map_odom_ * odom_base;
      const Sophus::SE3f T_map_base(Sophus::SO3f::rotZ(map_base.yaw),
                                    Eigen::Vector3f(map_base.x, map_base.y, 0));
      T_map_world_ = T_map_base * T_base_cam * Twc.inverse();
      anchored_ = true;
    }
    const Pose2 map_base = to_2d(T_map_world_ * Twc * T_base_cam.inverse());
    map_odom_ = map_base * odom_base.inverse();
    publish(rgb->header.stamp);
  }

  void publish(const rclcpp::Time & stamp) {
    geometry_msgs::msg::TransformStamped tf;
    tf.header.stamp = stamp;
    tf.header.frame_id = map_frame_;
    tf.child_frame_id = odom_frame_;
    tf.transform.translation.x = map_odom_.x;
    tf.transform.translation.y = map_odom_.y;
    tf2::Quaternion q;
    q.setRPY(0, 0, map_odom_.yaw);
    tf.transform.rotation.x = q.x();
    tf.transform.rotation.y = q.y();
    tf.transform.rotation.z = q.z();
    tf.transform.rotation.w = q.w();
    tf_broadcaster_->sendTransform(tf);
  }

  std::string vocabulary_, base_frame_, odom_frame_, map_frame_;
  int features_;
  double max_depth_;
  std::unique_ptr<ORB_SLAM3::System> slam_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::Subscription<CameraInfo>::SharedPtr info_sub_;
  message_filters::Subscriber<Image> rgb_sub_, depth_sub_;
  std::unique_ptr<Sync> sync_;
  rclcpp::TimerBase::SharedPtr timer_;
  bool anchored_ = false;
  Pose2 map_odom_;
  Sophus::SE3f T_map_world_;
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<RgbdSlam>());
  rclcpp::shutdown();
  return 0;
}
