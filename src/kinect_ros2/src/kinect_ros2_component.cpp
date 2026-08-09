
#include "kinect_ros2/ofxKinectExtras.h"
#include "kinect_ros2/kinect_ros2_component.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>

#include <chrono>
#include <cstdlib>
#include <mutex>
#include <stdexcept>
#include <string>
#include <sys/time.h>
#include <thread>

using namespace std::chrono_literals;

namespace
{
std::string env_or_default(const char * name, const std::string & fallback)
{
  const char * value = std::getenv(name);
  if (value == nullptr || value[0] == '\0') {
    return fallback;
  }
  return value;
}

int64_t steady_millis()
{
  return std::chrono::duration_cast<std::chrono::milliseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

freenect_loglevel freenect_log_level_from_env()
{
  const auto value = env_or_default("TALUS_KINECT_FREENECT_LOG_LEVEL", "fatal");
  if (value == "spew" || value == "SPEW") {
    return FREENECT_LOG_SPEW;
  }
  if (value == "debug" || value == "DEBUG") {
    return FREENECT_LOG_DEBUG;
  }
  if (value == "info" || value == "INFO") {
    return FREENECT_LOG_INFO;
  }
  if (value == "notice" || value == "NOTICE") {
    return FREENECT_LOG_NOTICE;
  }
  if (value == "warning" || value == "WARNING" || value == "warn" || value == "WARN") {
    return FREENECT_LOG_WARNING;
  }
  if (value == "error" || value == "ERROR") {
    return FREENECT_LOG_ERROR;
  }
  return FREENECT_LOG_FATAL;
}
}

namespace kinect_ros2
{

  KinectRosComponent::KinectRosComponent(const rclcpp::NodeOptions &options)
      : rclcpp::Node("kinect_ros2", options),
        fn_ctx_(nullptr),
        fn_dev_(nullptr),
        depth_flag_(false),
        rgb_flag_(false),
        freenect_depth_pointer_(nullptr),
        freenect_rgb_pointer_(nullptr),
        enable_depth_stream_(true),
        enable_rgb_stream_(true),
        stream_mode_(env_or_default("TALUS_KINECT_STREAM_MODE", "rgbd")),
        stream_start_order_(env_or_default("TALUS_KINECT_STREAM_START_ORDER", "depth-first")),
        video_format_(env_or_default("TALUS_KINECT_VIDEO_FORMAT", "rgb")),
        depth_format_(env_or_default("TALUS_KINECT_DEPTH_FORMAT", "mm")),
        rgb_encoding_("rgb8"),
        rgb_cv_type_(CV_8UC3),
        running_(false),
        depth_cb_count_(0),
        rgb_cb_count_(0),
        depth_cb_dropped_(0),
        rgb_cb_dropped_(0),
        depth_pub_count_(0),
        rgb_pub_count_(0),
        last_depth_cb_ms_(0),
        last_rgb_cb_ms_(0)
  {
    std::string pkg_share = ament_index_cpp::get_package_share_directory("kinect_ros2");

    if (stream_mode_ == "rgb-only" || stream_mode_ == "video-only") {
      enable_depth_stream_ = false;
      enable_rgb_stream_ = true;
      stream_mode_ = "rgb-only";
    } else if (stream_mode_ == "depth-only") {
      enable_depth_stream_ = true;
      enable_rgb_stream_ = false;
    } else if (stream_mode_ == "rgbd" || stream_mode_ == "both") {
      enable_depth_stream_ = true;
      enable_rgb_stream_ = true;
      stream_mode_ = "rgbd";
    } else {
      RCLCPP_WARN(get_logger(), "Invalid TALUS_KINECT_STREAM_MODE='%s'; using rgbd", stream_mode_.c_str());
      stream_mode_ = "rgbd";
      enable_depth_stream_ = true;
      enable_rgb_stream_ = true;
    }

    if (stream_start_order_ != "depth-first" && stream_start_order_ != "video-first") {
      RCLCPP_WARN(get_logger(), "Invalid TALUS_KINECT_STREAM_START_ORDER='%s'; using depth-first", stream_start_order_.c_str());
      stream_start_order_ = "depth-first";
    }

    if (video_format_ == "bayer" || video_format_ == "BAYER") {
      video_format_ = "bayer";
      rgb_encoding_ = "bayer_grbg8";
      rgb_cv_type_ = CV_8UC1;
    } else if (video_format_ == "rgb" || video_format_ == "RGB") {
      video_format_ = "rgb";
      rgb_encoding_ = "rgb8";
      rgb_cv_type_ = CV_8UC3;
    } else {
      RCLCPP_WARN(get_logger(), "Invalid TALUS_KINECT_VIDEO_FORMAT='%s'; using rgb", video_format_.c_str());
      video_format_ = "rgb";
      rgb_encoding_ = "rgb8";
      rgb_cv_type_ = CV_8UC3;
    }

    if (depth_format_ == "11bit" || depth_format_ == "11BIT" || depth_format_ == "raw") {
      depth_format_ = "11bit";
    } else if (depth_format_ == "mm" || depth_format_ == "MM") {
      depth_format_ = "mm";
    } else {
      RCLCPP_WARN(get_logger(), "Invalid TALUS_KINECT_DEPTH_FORMAT='%s'; using mm", depth_format_.c_str());
      depth_format_ = "mm";
    }

    RCLCPP_INFO(
      get_logger(),
      "Kinect diag config: stream_mode=%s start_order=%s video_format=%s depth_format=%s rgb_encoding=%s freenect_log=%s",
      stream_mode_.c_str(), stream_start_order_.c_str(), video_format_.c_str(), depth_format_.c_str(), rgb_encoding_.c_str(),
      env_or_default("TALUS_KINECT_FREENECT_LOG_LEVEL", "fatal").c_str());

    depth_image_ = cv::Mat::zeros(cv::Size(640, 480), CV_16UC1);
    rgb_image_ = cv::Mat::zeros(cv::Size(640, 480), rgb_cv_type_);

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
    freenect_set_log_level(fn_ctx_, freenect_log_level_from_env());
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

    if (enable_rgb_stream_) {
      const auto freenect_video_format = video_format_ == "bayer" ? FREENECT_VIDEO_BAYER : FREENECT_VIDEO_RGB;
      int video_mode_ret = freenect_set_video_mode(fn_dev_,
          freenect_find_video_mode(FREENECT_RESOLUTION_MEDIUM, freenect_video_format));
      RCLCPP_INFO(get_logger(), "freenect_set_video_mode returned: %d", video_mode_ret);
      if (video_mode_ret < 0)
      {
        freenect_shutdown(fn_ctx_);
        throw std::runtime_error("Failed to set RGB video mode");
      }
      freenect_set_video_callback(fn_dev_, rgb_cb_static);
    } else {
      RCLCPP_INFO(get_logger(), "RGB/video stream disabled by TALUS_KINECT_STREAM_MODE");
    }

    if (enable_depth_stream_) {
      const auto freenect_depth_format = depth_format_ == "11bit" ? FREENECT_DEPTH_11BIT : FREENECT_DEPTH_MM;
      int depth_mode_ret = freenect_set_depth_mode(fn_dev_,
          freenect_find_depth_mode(FREENECT_RESOLUTION_MEDIUM, freenect_depth_format));
      RCLCPP_INFO(get_logger(), "freenect_set_depth_mode returned: %d", depth_mode_ret);
      if (depth_mode_ret < 0)
      {
        freenect_shutdown(fn_ctx_);
        throw std::runtime_error("Failed to set depth mode");
      }
      freenect_set_depth_callback(fn_dev_, depth_cb_static);
    } else {
      RCLCPP_INFO(get_logger(), "Depth stream disabled by TALUS_KINECT_STREAM_MODE");
    }

    freenect_set_user(fn_dev_, this);

    auto start_depth = [&]() {
      if (!enable_depth_stream_) {
        return;
      }
      int ret = freenect_start_depth(fn_dev_);
      RCLCPP_INFO(get_logger(), "freenect_start_depth returned: %d", ret);
      if (ret < 0) {
        freenect_shutdown(fn_ctx_);
        throw std::runtime_error("Failed to start Kinect depth stream");
      }
    };
    auto start_video = [&]() {
      if (!enable_rgb_stream_) {
        return;
      }
      int ret = freenect_start_video(fn_dev_);
      RCLCPP_INFO(get_logger(), "freenect_start_video returned: %d", ret);
      if (ret < 0) {
        freenect_shutdown(fn_ctx_);
        throw std::runtime_error("Failed to start Kinect video stream");
      }
    };

    if (stream_start_order_ == "video-first") {
      start_video();
      start_depth();
    } else {
      start_depth();
      start_video();
    }

    running_ = true;
    event_thread_ = std::thread(&KinectRosComponent::freenect_loop, this);
    timer_ = create_wall_timer(1ms, std::bind(&KinectRosComponent::timer_callback, this));
    diag_timer_ = create_wall_timer(2s, std::bind(&KinectRosComponent::diag_callback, this));
  }

  KinectRosComponent::~KinectRosComponent()
  {
    RCLCPP_INFO(get_logger(), "Shutting down Kinect...");
    running_ = false;
    if (event_thread_.joinable()) {
      event_thread_.join();
    }
    if (fn_dev_ != nullptr) {
      if (enable_depth_stream_) {
        freenect_stop_depth(fn_dev_);
      }
      if (enable_rgb_stream_) {
        freenect_stop_video(fn_dev_);
      }
      freenect_close_device(fn_dev_);
      fn_dev_ = nullptr;
    }
    if (fn_ctx_ != nullptr) {
      freenect_shutdown(fn_ctx_);
      fn_ctx_ = nullptr;
    }
  }

  void KinectRosComponent::depth_cb(void *depth_ptr)
  {
    depth_cb_count_.fetch_add(1, std::memory_order_relaxed);
    last_depth_cb_ms_.store(steady_millis(), std::memory_order_relaxed);

    std::lock_guard<std::mutex> lock(mutex_);
    if (depth_flag_) {
      depth_cb_dropped_.fetch_add(1, std::memory_order_relaxed);
      return;
    }

    if (freenect_depth_pointer_ != static_cast<uint16_t *>(depth_ptr))
    {
      depth_image_ = cv::Mat(480, 640, CV_16UC1, depth_ptr);
      freenect_depth_pointer_ = static_cast<uint16_t *>(depth_ptr);
    }

    depth_flag_ = true;
  }

  void KinectRosComponent::rgb_cb(void *rgb_ptr)
  {
    rgb_cb_count_.fetch_add(1, std::memory_order_relaxed);
    last_rgb_cb_ms_.store(steady_millis(), std::memory_order_relaxed);

    std::lock_guard<std::mutex> lock(mutex_);
    if (rgb_flag_) {
      rgb_cb_dropped_.fetch_add(1, std::memory_order_relaxed);
      return;
    }

    if (freenect_rgb_pointer_ != static_cast<uint8_t *>(rgb_ptr))
    {
      rgb_image_ = cv::Mat(480, 640, rgb_cv_type_, rgb_ptr);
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
        depth_pub_count_.fetch_add(1, std::memory_order_relaxed);
        depth_flag_ = false;
      }

      if (rgb_flag_)
      {
        rgb_info_.header.stamp = stamp;
        auto msg = cv_bridge::CvImage(rgb_info_.header, rgb_encoding_, rgb_image_).toImageMsg();
        rgb_pub_.publish(*msg, rgb_info_);
        rgb_pub_count_.fetch_add(1, std::memory_order_relaxed);
        rgb_flag_ = false;
      }
    }
  }

  void KinectRosComponent::diag_callback()
  {
    const auto now_ms = steady_millis();
    const auto last_rgb_ms = last_rgb_cb_ms_.load(std::memory_order_relaxed);
    const auto last_depth_ms = last_depth_cb_ms_.load(std::memory_order_relaxed);
    const auto rgb_age_ms = last_rgb_ms == 0 ? -1 : now_ms - last_rgb_ms;
    const auto depth_age_ms = last_depth_ms == 0 ? -1 : now_ms - last_depth_ms;

    RCLCPP_INFO(
      get_logger(),
      "kinect diag: mode=%s order=%s video_format=%s depth_format=%s cb_rgb=%llu cb_depth=%llu pub_rgb=%llu pub_depth=%llu drop_rgb=%llu drop_depth=%llu last_rgb_age_ms=%lld last_depth_age_ms=%lld",
      stream_mode_.c_str(), stream_start_order_.c_str(), video_format_.c_str(), depth_format_.c_str(),
      static_cast<unsigned long long>(rgb_cb_count_.load(std::memory_order_relaxed)),
      static_cast<unsigned long long>(depth_cb_count_.load(std::memory_order_relaxed)),
      static_cast<unsigned long long>(rgb_pub_count_.load(std::memory_order_relaxed)),
      static_cast<unsigned long long>(depth_pub_count_.load(std::memory_order_relaxed)),
      static_cast<unsigned long long>(rgb_cb_dropped_.load(std::memory_order_relaxed)),
      static_cast<unsigned long long>(depth_cb_dropped_.load(std::memory_order_relaxed)),
      static_cast<long long>(rgb_age_ms),
      static_cast<long long>(depth_age_ms));
  }

} // namespace kinect_ros2

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(kinect_ros2::KinectRosComponent)
