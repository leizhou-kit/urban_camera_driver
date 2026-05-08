#pragma once

// std
#include <chrono>
#include <functional>
#include <string>
#include <vector>
#include <map>

// ros
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/timer.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <image_transport/image_transport.hpp>

// arena sdk
#include "ArenaApi.h"
#include "GenICam.h"
// Camera configuration structure
struct CameraConfig {
  std::string serial;
  std::string topic;
  
  // Camera Type: "Normal" (default Triton), "HDR" (TRI054S), "HDR_AltaView" (TDR054S with tone mapping)
  std::string camera_type;
  
  // IP Configuration
  bool force_ip;
  std::string ip_address;
  std::string subnet_mask;
  std::string default_gateway;
  
  // Image dimensions
  size_t width;
  size_t height;
  
  // Binning
  int binning_x;
  int binning_y;
  
  // ROI
  bool use_roi;
  int offset_x;
  int offset_y;
  int roi_width;
  int roi_height;
  
  // Image parameters
  std::string pixelformat_ros;
  std::string pixelformat_pfnc;
  double gain;
  double exposure_time;
  bool set_exposure_time;
  
  // HDR-specific parameters (for TRI054S / TDR054S)
  bool hdr_enable;
  std::string hdr_output_mode;     // "HDR" (24-bit linear), "HDRToneMap8", "HDRToneMap10", "HDRToneMap12"
  double hdr_gain_ch0;             // Channel 0 Gain (Conversion Gain High, Exposure High)
  double hdr_gain_ch1;             // Channel 1 Gain (Conversion Gain Low, Exposure High)
  double hdr_gain_ch2;             // Channel 2 Gain (Conversion Gain High, Exposure Low)
  double hdr_gain_ch3;             // Channel 3 Gain (Conversion Gain Low, Exposure Low)
  double hdr_exposure_ch0;         // Channel 0 Exposure Time (microseconds)
  double hdr_exposure_ch2;         // Channel 2 Exposure Time (microseconds)
  
  // AltaView tone mapping parameters (for TDR054S)
  bool use_altaview;
  int altaview_knee_point_1;       // Knee Point 1 (0-4095)
  int altaview_knee_point_2;       // Knee Point 2 (0-4095)
  double altaview_gamma;           // Gamma correction (0.1-10.0, default ~2.2)
  int altaview_highlights;         // Highlights adjustment (-100 to 100)
  int altaview_shadows;            // Shadows adjustment (-100 to 100)
  
  // Bit depth display offset for 24-bit HDR viewing (e.g., 20.10 shows bits 20-11)
  double bit_depth_offset;
  
  // Frame rate control
  double fps;
  
  // Trigger
  bool trigger_mode;
  
  // PTP (Precision Time Protocol) for multi-camera synchronization
  bool ptp_enable;
  int64_t action_device_key;
  int64_t action_group_key;
  int64_t action_group_mask;
  
  // Compression
  bool compressed;
  std::string compression_format;
  int jpeg_quality;
  
  // QoS
  std::string qos_history;
  int qos_history_depth;
  std::string qos_reliability;
};

class ArenaCameraNode : public rclcpp::Node
{
public:
  ArenaCameraNode() : Node("arena_camera_node")
  {
    setvbuf(stdout, NULL, _IONBF, BUFSIZ);
    log_info(std::string("Creating \"") + this->get_name() + "\" node");
    
    parse_parameters_();
    initialize_system_();
    
    log_info(std::string("Created \"") + this->get_name() + "\" node with " +
             std::to_string(camera_configs_.size()) + " camera(s)");
  }

  ~ArenaCameraNode()
  {
    log_info(std::string("Destroying \"") + this->get_name() + "\" node");
    cleanup_devices_();
  }

  void log_debug(std::string msg) { RCLCPP_DEBUG(this->get_logger(), msg.c_str()); }
  void log_info(std::string msg) { RCLCPP_INFO(this->get_logger(), msg.c_str()); }
  void log_warn(std::string msg) { RCLCPP_WARN(this->get_logger(), msg.c_str()); }
  void log_err(std::string msg) { RCLCPP_ERROR(this->get_logger(), msg.c_str()); }

private:
  std::shared_ptr<Arena::ISystem> m_pSystem_;
  std::vector<std::shared_ptr<Arena::IDevice>> devices_;
  std::vector<CameraConfig> camera_configs_;
  
  std::vector<rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr> image_publishers_;
  std::vector<rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr> compressed_publishers_;
  std::vector<rclcpp::TimerBase::SharedPtr> image_timers_;
  
  rclcpp::TimerBase::SharedPtr wait_for_device_timer_;
  bool devices_initialized_;
  
  // Thread management
  std::vector<std::shared_ptr<std::thread>> publishing_threads_;
  std::shared_ptr<std::thread> action_command_thread_;
  std::atomic<bool> keep_running_;
  
  // Methods
  void parse_parameters_();
  void initialize_system_();
  void wait_for_devices_timer_callback_();
  void initialize_devices_();
  void cleanup_devices_();
  
  // Per-camera methods
  void assign_ip_address_(const CameraConfig& config, Arena::IDevice* device);
  void configure_device_(Arena::IDevice* device, const CameraConfig& config, size_t);
  void set_binning_(Arena::IDevice* device, const CameraConfig& config);
  void set_roi_(Arena::IDevice* device, const CameraConfig& config);
  void configure_trigger_mode_(Arena::IDevice* device, const CameraConfig& config);
  void set_gain_(Arena::IDevice* device, const CameraConfig& config);
  void set_pixelformat_(Arena::IDevice* device, CameraConfig& config);
  void enumerate_pixel_formats_(Arena::IDevice* device);
  void set_exposure_(Arena::IDevice* device, const CameraConfig& config);
  void set_frame_rate_(Arena::IDevice* device, const CameraConfig& config);
  void set_inter_packet_delay_(Arena::IDevice* device, const CameraConfig& config, size_t camera_index);
  double get_bytes_per_pixel_(const std::string& pfnc);
  // HDR-specific methods
  void configure_hdr_camera_(Arena::IDevice* device, const CameraConfig& config);
  void configure_altaview_(Arena::IDevice* device, const CameraConfig& config);
  bool is_hdr_camera_(Arena::IDevice* device);
  
  void publish_images_loop_(size_t camera_index);
  void publish_single_image_(size_t camera_index, Arena::IImage* pImage);
  
  
  void msg_from_arena_image_(Arena::IImage* pImage,
                            sensor_msgs::msg::Image& image_msg,
                            const CameraConfig& config);
  
};
