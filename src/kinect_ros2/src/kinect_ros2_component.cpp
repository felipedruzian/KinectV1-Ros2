
#include "kinect_ros2/ofxKinectExtras.h"
#include "kinect_ros2/kinect_ros2_component.hpp"
#include <sys/time.h>
#include <thread>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <mutex>


using namespace std::chrono_literals;

namespace kinect_ros2
{

  KinectRosComponent::KinectRosComponent(const rclcpp::NodeOptions &options)
      : rclcpp::Node("kinect_ros2", options),
        depth_flag_(false),
        rgb_flag_(false),
        freenect_depth_pointer_(nullptr),
        freenect_rgb_pointer_(nullptr),
        running_(false)
  {
    std::string pkg_share = ament_index_cpp::get_package_share_directory("kinect_ros2");

    depth_image_ = cv::Mat::zeros(cv::Size(640, 480), CV_16UC1);
    rgb_image_ = cv::Mat::zeros(cv::Size(640, 480), CV_8UC3);

    depth_info_manager_ = std::make_shared<camera_info_manager::CameraInfoManager>(
        this, "kinect", "file://" + pkg_share + "/cfg/calibration_depth.yaml");

    rgb_info_manager_ = std::make_shared<camera_info_manager::CameraInfoManager>(
        this, "kinect", "file://" + pkg_share + "/cfg/calibration_rgb.yaml");

    depth_info_ = depth_info_manager_->getCameraInfo();
    depth_info_.header.frame_id = "kinect_depth_optical_frame";

    rgb_info_ = rgb_info_manager_->getCameraInfo();
    rgb_info_.header.frame_id = "kinect_rgb_optical_frame";

    depth_pub_ = image_transport::create_camera_publisher(this, "depth/image_raw");
    rgb_pub_ = image_transport::create_camera_publisher(this, "image_raw");

    if (freenect_init(&fn_ctx_, nullptr) < 0)
    {
      throw std::runtime_error("Failed to initialize freenect context");
    }

    // // Detect if this is a model 1473 Kinect
    // freenect_device_attributes *attr_list;
    // freenect_list_device_attributes(fn_ctx_, &attr_list);

    // bool is1473 = false;
    // for (auto *attr = attr_list; attr != nullptr; attr = attr->next)
    // {
    //   if (attr->camera_serial && strstr(attr->camera_serial, "1473"))
    //   {
    //     is1473 = true;
    //     break;
    //   }
    // }
    // freenect_free_device_attributes(attr_list);

    // //if (is1473)
    // //{
    //   RCLCPP_INFO(get_logger(), "Kinect model 1473 detected — uploading audio firmware...");
    //   freenect_set_fw_address_nui(fn_ctx_,
    //                               ofxKinectExtras::getFWData1473(),
    //                               ofxKinectExtras::getFWSize1473());

    //   freenect_set_fw_address_k4w(fn_ctx_,
    //                               ofxKinectExtras::getFWDatak4w(),
    //                               ofxKinectExtras::getFWSizek4w());
    // //}
    freenect_set_log_level(fn_ctx_, FREENECT_LOG_FATAL);
    freenect_select_subdevices(fn_ctx_, FREENECT_DEVICE_CAMERA);

    int num_devices = freenect_num_devices(fn_ctx_);
    if (num_devices <= 0)
    {
      freenect_shutdown(fn_ctx_);
      throw std::runtime_error("No Kinect devices found");
    }

    if (freenect_open_device(fn_ctx_, &fn_dev_, 0) < 0)
    {
      freenect_shutdown(fn_ctx_);
      throw std::runtime_error("Failed to open Kinect device");
    }
    // ⬇ Add tilt subscriber here
tilt_sub_ = this->create_subscription<std_msgs::msg::Float64>(
    "tilt_angle", 10,
    [this](const std_msgs::msg::Float64::SharedPtr msg) {
        double angle = msg->data;
        RCLCPP_INFO(this->get_logger(), "Setting tilt to %.2f degrees", angle);
        int ret = freenect_set_tilt_degs(fn_dev_, angle);
        if (ret != 0) {
            RCLCPP_ERROR(this->get_logger(), "Failed to set tilt: %d", ret);
        }
    });

    int video_mode_ret = freenect_set_video_mode(fn_dev_,
        freenect_find_video_mode(FREENECT_RESOLUTION_MEDIUM, FREENECT_VIDEO_RGB));
    RCLCPP_INFO(get_logger(), "freenect_set_video_mode returned: %d", video_mode_ret);
    if (video_mode_ret < 0)
    {
      freenect_shutdown(fn_ctx_);
      throw std::runtime_error("Failed to set RGB video mode");
    }

    int depth_mode_ret = freenect_set_depth_mode(fn_dev_,
        freenect_find_depth_mode(FREENECT_RESOLUTION_MEDIUM, FREENECT_DEPTH_MM));
    RCLCPP_INFO(get_logger(), "freenect_set_depth_mode returned: %d", depth_mode_ret);
    if (depth_mode_ret < 0)
    {
      freenect_shutdown(fn_ctx_);
      throw std::runtime_error("Failed to set depth mode");
    }

    freenect_set_depth_callback(fn_dev_, depth_cb_static);
    freenect_set_video_callback(fn_dev_, rgb_cb_static);
    freenect_set_user(fn_dev_, this);

    auto start_depth = [&]() {
      int ret = freenect_start_depth(fn_dev_);
      RCLCPP_INFO(get_logger(), "freenect_start_depth returned: %d", ret);
      if (ret < 0) {
        freenect_shutdown(fn_ctx_);
        throw std::runtime_error("Failed to start Kinect depth stream");
      }
    };
    auto start_video = [&]() {
      int ret = freenect_start_video(fn_dev_);
      RCLCPP_INFO(get_logger(), "freenect_start_video returned: %d", ret);
      if (ret < 0) {
        freenect_shutdown(fn_ctx_);
        throw std::runtime_error("Failed to start Kinect video stream");
      }
    };

    start_depth();
    start_video();

    running_ = true;
    event_thread_ = std::thread(&KinectRosComponent::freenect_loop, this);
    timer_ = create_wall_timer(1ms, std::bind(&KinectRosComponent::timer_callback, this));
  }

  KinectRosComponent::~KinectRosComponent()
  {
    RCLCPP_INFO(get_logger(), "Shutting down Kinect...");
    running_ = false;
    if (event_thread_.joinable()) {
      event_thread_.join();
    }
    freenect_stop_depth(fn_dev_);
    freenect_stop_video(fn_dev_);
    freenect_close_device(fn_dev_);
    freenect_shutdown(fn_ctx_);
  }

  void KinectRosComponent::depth_cb(void *depth_ptr)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (depth_flag_)
      return;

    if (freenect_depth_pointer_ != static_cast<uint16_t *>(depth_ptr))
    {
      depth_image_ = cv::Mat(480, 640, CV_16UC1, depth_ptr);
      freenect_depth_pointer_ = static_cast<uint16_t *>(depth_ptr);
    }

    depth_flag_ = true;
  }

  void KinectRosComponent::rgb_cb(void *rgb_ptr)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (rgb_flag_)
      return;

    if (freenect_rgb_pointer_ != static_cast<uint8_t *>(rgb_ptr))
    {
      rgb_image_ = cv::Mat(480, 640, CV_8UC3, rgb_ptr);
      freenect_rgb_pointer_ = static_cast<uint8_t *>(rgb_ptr);
    }

    rgb_flag_ = true;
  }

  void KinectRosComponent::depth_cb_static(freenect_device *dev, void *depth_ptr, uint32_t)
  {
    auto self = static_cast<KinectRosComponent *>(freenect_get_user(dev));
    self->depth_cb(depth_ptr);
  }

  void KinectRosComponent::rgb_cb_static(freenect_device *dev, void *rgb_ptr, uint32_t)
  {
    auto self = static_cast<KinectRosComponent *>(freenect_get_user(dev));
    self->rgb_cb(rgb_ptr);
  }

  void KinectRosComponent::freenect_loop()
  {
    while (running_ && rclcpp::ok()) {
      timeval timeout{0, 100000};
      int ret = freenect_process_events_timeout(fn_ctx_, &timeout);
      if (ret < 0 && running_) {
        RCLCPP_ERROR(get_logger(), "freenect_process_events failed: %d", ret);
        break;
      }
    }
  }

  void KinectRosComponent::timer_callback()
  {
    auto stamp = now();

    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (depth_flag_)
      {
        depth_info_.header.stamp = stamp;
        auto msg = cv_bridge::CvImage(depth_info_.header, "16UC1", depth_image_).toImageMsg();
        depth_pub_.publish(*msg, depth_info_);
        depth_flag_ = false;
      }

      if (rgb_flag_)
      {
        rgb_info_.header.stamp = stamp;
        auto msg = cv_bridge::CvImage(rgb_info_.header, "rgb8", rgb_image_).toImageMsg();
        rgb_pub_.publish(*msg, rgb_info_);
        rgb_flag_ = false;
      }
    }
  }

} // namespace kinect_ros2

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(kinect_ros2::KinectRosComponent)
