#include "ArenaCameraNode.h"
#include <algorithm>
#include <cctype>
#include <cstring>
#include <stdexcept>
#include <thread>
#include <cv_bridge/cv_bridge.hpp>
#include <opencv2/opencv.hpp>

// Arena SDK helpers
#include "light_arena/deviceinfo_helper.h"
#include "rclcpp_adapter/pixelformat_translation.h"
#include "rclcpp_adapter/quilty_of_service_translation.cpp"

void ArenaCameraNode::parse_parameters_()
{
    try {
        // Get number of cameras
        int num_cameras = this->declare_parameter("num_cameras", 1);

        log_info("Configuring " + std::to_string(num_cameras) + " camera(s)");

        // Parse configuration for each camera
        for (int i = 0; i < num_cameras; i++) {
            CameraConfig config;
            std::string camera_prefix = "camera_" + std::to_string(i) + ".";

            // Required parameters
            config.serial = this->declare_parameter(camera_prefix + "serial", "");
            config.topic = this->declare_parameter(camera_prefix + "topic",
                                                   "/camera_" + std::to_string(i) + "/image_raw");

            // Camera Type
            config.camera_type = this->declare_parameter(camera_prefix + "camera_type", "Normal");

            // IP Configuration
            config.force_ip = this->declare_parameter(camera_prefix + "force_ip", false);
            config.ip_address = this->declare_parameter(camera_prefix + "ip_address", "169.254.0.10");
            config.subnet_mask = this->declare_parameter(camera_prefix + "subnet_mask", "255.255.0.0");
            config.default_gateway = this->declare_parameter(camera_prefix + "default_gateway", "0.0.0.0");

            // Image dimensions
            config.width = this->declare_parameter(camera_prefix + "width", 1920);
            config.height = this->declare_parameter(camera_prefix + "height", 1200);

            // Binning
            config.binning_x = this->declare_parameter(camera_prefix + "binning_x", 1);
            config.binning_y = this->declare_parameter(camera_prefix + "binning_y", 1);

            // ROI
            config.use_roi = this->declare_parameter(camera_prefix + "use_roi", false);
            config.offset_x = this->declare_parameter(camera_prefix + "offset_x", 0);
            config.offset_y = this->declare_parameter(camera_prefix + "offset_y", 0);
            config.roi_width = this->declare_parameter(camera_prefix + "roi_width", 1920);
            config.roi_height = this->declare_parameter(camera_prefix + "roi_height", 1200);

            // Image parameters
            config.pixelformat_ros = this->declare_parameter(camera_prefix + "pixelformat", "rgb8");
            config.gain = this->declare_parameter(camera_prefix + "gain", 1.0);
            config.exposure_time = this->declare_parameter(camera_prefix + "exposure_time", 300.0);
            config.set_exposure_time = this->declare_parameter(camera_prefix + "set_exposure_time", false);

            // HDR-specific parameters
            //config.hdr_enable = this->declare_parameter(camera_prefix + "hdr_enable", false);
            config.hdr_enable = false;
            config.hdr_output_mode = this->declare_parameter(camera_prefix + "hdr_output_mode", "HDR");
            config.hdr_gain_ch0 = this->declare_parameter(camera_prefix + "hdr_gain_ch0", 1.0);
            config.hdr_gain_ch1 = this->declare_parameter(camera_prefix + "hdr_gain_ch1", 1.0);
            config.hdr_gain_ch2 = this->declare_parameter(camera_prefix + "hdr_gain_ch2", 1.0);
            config.hdr_gain_ch3 = this->declare_parameter(camera_prefix + "hdr_gain_ch3", 1.0);
            config.hdr_exposure_ch0 = this->declare_parameter(camera_prefix + "hdr_exposure_ch0", 20000.0);
            config.hdr_exposure_ch2 = this->declare_parameter(camera_prefix + "hdr_exposure_ch2", 5000.0);

            // AltaView tone mapping parameters
            config.use_altaview = this->declare_parameter(camera_prefix + "use_altaview", false);
            config.altaview_knee_point_1 = this->declare_parameter(camera_prefix + "altaview_knee_point_1", 1024);
            config.altaview_knee_point_2 = this->declare_parameter(camera_prefix + "altaview_knee_point_2", 2048);
            config.altaview_gamma = this->declare_parameter(camera_prefix + "altaview_gamma", 2.2);
            config.altaview_highlights = this->declare_parameter(camera_prefix + "altaview_highlights", 0);
            config.altaview_shadows = this->declare_parameter(camera_prefix + "altaview_shadows", 0);

            // Bit depth offset
            config.bit_depth_offset = this->declare_parameter(camera_prefix + "bit_depth_offset", 20.10);

            // Frame rate (FPS)
            config.fps = this->declare_parameter(camera_prefix + "fps", 30.0);

            // Trigger mode
            config.trigger_mode = this->declare_parameter(camera_prefix + "trigger_mode", false);

            config.action_device_key = this->declare_parameter(camera_prefix + "action_device_key", 1);
            config.action_group_key = this->declare_parameter(camera_prefix + "action_group_key", 1);
            config.action_group_mask = this->declare_parameter(camera_prefix + "action_group_mask", 1);

            // Compression
            config.compressed = this->declare_parameter(camera_prefix + "compressed", false);
            config.compression_format = this->declare_parameter(camera_prefix + "compression_format", "jpeg");
            config.jpeg_quality = this->declare_parameter(camera_prefix + "jpeg_quality", 80);

            // QoS
            config.qos_history = this->declare_parameter(camera_prefix + "qos_history", "keep_last");
            config.qos_history_depth = this->declare_parameter(camera_prefix + "qos_history_depth", 10);
            config.qos_reliability = this->declare_parameter(camera_prefix + "qos_reliability", "reliable");

            camera_configs_.push_back(config);

            log_info("  Camera " + std::to_string(i) + ": serial=" + config.serial +
                     ", topic=" + config.topic + ", type=" + config.camera_type +
                     ", hdr=" + (config.hdr_enable ? "enabled" : "disabled"));
        }
    } catch (rclcpp::ParameterTypeException& e) {
        log_err("Parameter parsing error: " + std::string(e.what()));
        throw;
    }
}

void ArenaCameraNode::initialize_system_()
{
    using namespace std::chrono_literals;

    // Initialize thread control flag
    keep_running_.store(true);

    // Initialize Arena SDK system
    m_pSystem_ = std::shared_ptr<Arena::ISystem>(nullptr, [=](Arena::ISystem* pSystem) {
        if (pSystem) {
            Arena::CloseSystem(pSystem);
            log_info("Arena System closed");
        }
    });

    m_pSystem_.reset(Arena::OpenSystem());
    log_info("Arena System initialized");

    devices_initialized_ = false;

    // Start timer to wait for devices
    wait_for_device_timer_ = this->create_wall_timer(
        1s, std::bind(&ArenaCameraNode::wait_for_devices_timer_callback_, this));
}

void ArenaCameraNode::wait_for_devices_timer_callback_()
{
    if (!rclcpp::ok()) {
        log_err("Interrupted while waiting for cameras. Exiting.");
        rclcpp::shutdown();
        return;
    }

    // Discover devices
    m_pSystem_->UpdateDevices(100);
    auto device_infos = m_pSystem_->GetDevices();

    if (device_infos.size() < camera_configs_.size()) {
        log_info("Waiting for cameras... Found " + std::to_string(device_infos.size()) +
                 "/" + std::to_string(camera_configs_.size()));
        return;
    }

    // All cameras found
    wait_for_device_timer_->cancel();
    log_info("All cameras discovered. Initializing...");
    initialize_devices_();
}

void ArenaCameraNode::initialize_devices_()
{
    m_pSystem_->UpdateDevices(100);
    auto device_infos = m_pSystem_->GetDevices();

    for (size_t i = 0; i < camera_configs_.size(); i++) {
        auto& config = camera_configs_[i];

        try {
            // Find device by serial number
            int device_index = -1;
            for (size_t j = 0; j < device_infos.size(); j++) {
                std::string device_serial = std::string(device_infos[j].SerialNumber().c_str());
                if (device_serial == config.serial) {
                    device_index = j;
                    break;
                }
            }

            if (device_index == -1) {
                log_err("Camera with serial " + config.serial + " not found!, found " + std::string(device_infos[0].SerialNumber().c_str()) + ", model: " + std::string(device_infos[0].ModelName().c_str()));

                continue;
            }

            // Force IP if required (must be done before creating device)
            if (config.force_ip) {
                assign_ip_address_(config, nullptr);

                // Wait longer for camera to complete network reconfiguration after ForceIP
                log_info("Waiting for camera to reconfigure network (5 seconds)...");
                std::this_thread::sleep_for(std::chrono::seconds(5));

                // Update device list multiple times to ensure camera is rediscovered
                for (int retry = 0; retry < 3; retry++) {
                    m_pSystem_->UpdateDevices(100);
                    device_infos = m_pSystem_->GetDevices();

                    // Try to find the device again with new IP
                    bool found = false;
                    for (size_t j = 0; j < device_infos.size(); j++) {
                        std::string device_serial = std::string(device_infos[j].SerialNumber().c_str());
                        if (device_serial == config.serial) {
                            device_index = j;
                            found = true;
                            log_info("  Camera rediscovered at new IP: " + std::string(device_infos[j].IpAddressStr().c_str()));
                            break;
                        }
                    }

                    if (found) break;

                    if (retry < 2) {
                        log_info("  Retry device discovery (" + std::to_string(retry + 1) + "/3)...");
                        std::this_thread::sleep_for(std::chrono::seconds(2));
                    }
                }
            }

            // Debug info
            auto& device_info = device_infos[device_index];
            log_info("Device info: Serial=" + std::string(device_info.SerialNumber().c_str()) +
                     ", Model=" + std::string(device_info.ModelName().c_str()) +
                     ", IP=" + std::string(device_info.IpAddressStr().c_str()));
            log_info("Creating device connection...");
            // Create device
            auto pDevice = m_pSystem_->CreateDevice(device_infos[device_index]);

            log_info("Device connected successfully");
            auto device_ptr = std::shared_ptr<Arena::IDevice>(pDevice, [=](Arena::IDevice* dev) {
                if (m_pSystem_ && dev) {
                    try {
                        dev->StopStream();
                    } catch (...) {
                        // Stream may already be stopped, ignore error
                    }
                    try {
                        m_pSystem_->DestroyDevice(dev);
                    } catch (...) {
                        // Ignore errors during device destruction
                    }
                }
            });

            devices_.push_back(device_ptr);

            log_info("Created device: " + config.serial);

            // Configure device (skip PTP setup for now)
            configure_device_(pDevice, config, i);
            log_info("configure device done!");
            // Create publishers based on compression settings
            rclcpp::QoS qos(rclcpp::KeepLast(config.qos_history_depth));
            if (config.qos_reliability == "reliable") {
                qos.reliable();
            } else {
                qos.best_effort();
            }

            if (config.compressed) {
                auto compressed_pub = this->create_publisher<sensor_msgs::msg::CompressedImage>(
                    config.topic + "/compressed", qos);
                compressed_publishers_.push_back(compressed_pub);
                image_publishers_.push_back(nullptr); // Placeholder
            } else {
                auto image_pub = this->create_publisher<sensor_msgs::msg::Image>(config.topic, qos);
                image_publishers_.push_back(image_pub);
                compressed_publishers_.push_back(nullptr); // Placeholder
            }


        } catch (const std::exception& e) {
            log_err("Failed to initialize camera " + config.serial + ": " + e.what());
        }
    }
    // Now start streaming on all cameras

    for (size_t i = 0; i < devices_.size(); i++) {
        if (i < camera_configs_.size()) {
            try {
                devices_[i]->StartStream();
                log_info(" Streaming started for camera " + std::to_string(i));
                auto thread_ptr = std::make_shared<std::thread>(&ArenaCameraNode::publish_images_loop_, this, i);
                publishing_threads_.push_back(thread_ptr);
            } catch (const std::exception& e) {
                log_err("Failed to start streaming for camera " + camera_configs_[i].serial + ": " + e.what());
            }
        }
    }

    devices_initialized_ = true;
    log_info("All cameras initialized successfully");
}

void ArenaCameraNode::assign_ip_address_(const CameraConfig& config, Arena::IDevice* /* device */)
{
    try {
        log_info("Forcing IP address for camera " + config.serial);

        // Convert IP address strings to uint64_t
        auto parse_ip = [](const std::string& ip) -> uint64_t {
            uint64_t result = 0;
            std::istringstream iss(ip);
            std::string octet;
            int shift = 24;
            while (std::getline(iss, octet, '.') && shift >= 0) {
                result |= (std::stoull(octet) << shift);
                shift -= 8;
            }
            return result;
        };

        uint64_t ip = parse_ip(config.ip_address);
        uint64_t subnet = parse_ip(config.subnet_mask);
        uint64_t gateway = parse_ip(config.default_gateway);

        // Use Arena SDK ForceIP functionality
        m_pSystem_->UpdateDevices(100);
        auto device_infos = m_pSystem_->GetDevices();

        for (size_t j = 0; j < device_infos.size(); j++) {
            std::string device_serial = std::string(device_infos[j].SerialNumber().c_str());

            if (device_serial == config.serial) {
                // Get MAC address for ForceIP
                std::string mac_str = std::string(device_infos[j].MacAddressStr().c_str());

                // Parse MAC address string to uint64_t
                uint64_t mac = 0;
                std::string mac_clean = mac_str;
                mac_clean.erase(std::remove(mac_clean.begin(), mac_clean.end(), ':'), mac_clean.end());
                mac = std::stoull(mac_clean, nullptr, 16);

                // Force IP using system ForceIP function
                m_pSystem_->ForceIp(mac, ip, subnet, gateway);

                log_info("  IP forced: " + config.ip_address + " for serial " + config.serial);
                return;
            }
        }

        log_warn("Could not find device with serial " + config.serial + " for IP assignment");
    } catch (const std::exception& e) {
        log_err("Failed to force IP for camera " + config.serial + ": " + e.what());
    }
}
void ArenaCameraNode::set_inter_packet_delay_(Arena::IDevice* device,
                                               const CameraConfig& config,
                                               size_t camera_index)
{
    try {
        auto nodemap = device->GetNodeMap();

        int64_t packet_size = 1500;
        try {
            GenApi::CIntegerPtr pNode = nodemap->GetNode("GevSCPSPacketSize");
            if (pNode && GenApi::IsAvailable(pNode)) {
                packet_size = pNode->GetValue();
            }
        } catch (...) {}

     
        // packet_size bytes / (125MB/s) = ns
        const double link_bandwidth_bytes_per_ns = 125.0 / 1000.0; // 
        int64_t packet_tx_time_ns = static_cast<int64_t>(
            static_cast<double>(packet_size) / link_bandwidth_bytes_per_ns);
        // 1500 bytes / (125/1000) = 12000 ns = 12 µs per packet


        double total_data_rate = 0.0;
        for (auto& cfg : camera_configs_) {
            int64_t w = cfg.use_roi ? cfg.roi_width : cfg.width;
            int64_t h = cfg.use_roi ? cfg.roi_height : cfg.height;
            double bpp = get_bytes_per_pixel_(cfg.pixelformat_pfnc);
            total_data_rate += w * h * bpp * cfg.fps;
        }

  
        int64_t w = config.use_roi ? config.roi_width : config.width;
        int64_t h = config.use_roi ? config.roi_height : config.height;
        double bpp = get_bytes_per_pixel_(config.pixelformat_pfnc);
        double my_data_rate = w * h * bpp * config.fps;


        double my_bandwidth_ratio = (total_data_rate > 0) ? (my_data_rate / total_data_rate) : 1.0;


        int64_t inter_packet_delay_ns = 0;
        if (my_bandwidth_ratio < 1.0) {
            inter_packet_delay_ns = static_cast<int64_t>(
                static_cast<double>(packet_tx_time_ns) * (1.0 / my_bandwidth_ratio - 1.0));
        }

        log_info("  Camera " + std::to_string(camera_index) +
                 " bandwidth ratio=" + std::to_string(my_bandwidth_ratio) +
                 " packet_tx=" + std::to_string(packet_tx_time_ns) + "ns" +
                 " calculated delay=" + std::to_string(inter_packet_delay_ns) + "ns");


        GenApi::CIntegerPtr pDelayNode = nodemap->GetNode("GevSCPD");
        if (!pDelayNode || !GenApi::IsAvailable(pDelayNode) || !GenApi::IsWritable(pDelayNode)) {
            log_info("  GevSCPD not configurable, skipping");
            return;
        }

        const int64_t min_delay = pDelayNode->GetMin();
        const int64_t max_delay = pDelayNode->GetMax();
        const int64_t inc_delay = std::max<int64_t>(1, pDelayNode->GetInc());

        int64_t clamped = std::max(min_delay, std::min(max_delay, inter_packet_delay_ns));
        clamped = min_delay + ((clamped - min_delay) / inc_delay) * inc_delay;

        Arena::SetNodeValue<int64_t>(nodemap, "GevSCPD", clamped);
        log_info("  Camera " + std::to_string(camera_index) +
                 " GevSCPD set to " + std::to_string(clamped) + "ns" +
                 " (range: " + std::to_string(min_delay) + "-" + std::to_string(max_delay) + ")");

    } catch (const GenICam::GenericException& ge) {
        log_warn("  Failed to set inter-packet delay: " + std::string(ge.what()));
    } catch (const std::exception& e) {
        log_warn("  Failed to set inter-packet delay: " + std::string(e.what()));
    }
}

double ArenaCameraNode::get_bytes_per_pixel_(const std::string& pfnc)
{
    // 具

    // RGB/BGR 24-bit — 3 bytes/pixel
    if (pfnc.find("RGB8") != std::string::npos ||
        pfnc.find("BGR8") != std::string::npos) {
        return 3.0;
    }
    // HDR RGB12 packed (4.5 bytes/pixel)
    if (pfnc.find("RGB12") != std::string::npos ||
        pfnc.find("BGR12") != std::string::npos) {
        return 4.5;
    }
    // YUV422 (2 bytes/pixel)
    if (pfnc.find("YUV422") != std::string::npos ||
        pfnc.find("YCbCr422") != std::string::npos) {
        return 2.0;
    }
    // YUV411 (1.5 bytes/pixel)
    if (pfnc.find("YUV411") != std::string::npos ||
        pfnc.find("YCbCr411") != std::string::npos) {
        return 1.5;
    }
    // Mono/Bayer 16-bit
    if (pfnc.find("16") != std::string::npos) {
        return 2.0;
    }
    // Mono/Bayer 12-bit packed
    if (pfnc.find("12p") != std::string::npos ||
        pfnc.find("12Packed") != std::string::npos) {
        return 1.5;
    }
    // Mono/Bayer 12-bit unpacked
    if (pfnc.find("12") != std::string::npos) {
        return 2.0;
    }
    // Mono/Bayer 10-bit packed
    if (pfnc.find("10p") != std::string::npos ||
        pfnc.find("10Packed") != std::string::npos) {
        return 1.25;
    }
    // Mono/Bayer 8-bit
    if (pfnc.find("8") != std::string::npos) {
        return 1.0;
    }

    return 1.0;
}

void ArenaCameraNode::configure_device_(Arena::IDevice* device, const CameraConfig& config, size_t camera_index)
{
    auto nodemap = device->GetNodeMap();

    Arena::SetNodeValue<GenICam::gcstring>(nodemap, "UserSetSelector", "Default");
    Arena::ExecuteNode(nodemap, "UserSetLoad");

    enumerate_pixel_formats_(device);

    bool is_hdr = is_hdr_camera_(device);
    if (is_hdr && config.hdr_enable) {
        log_info("HDR camera detected, configuring HDR mode");
        configure_hdr_camera_(device, config);
    } else if (config.hdr_enable && !is_hdr) {
        log_warn("HDR mode requested but camera does not support HDR");
    }

    auto& mutable_config = const_cast<CameraConfig&>(config);
    set_pixelformat_(device, mutable_config);
    set_binning_(device, config);
    set_roi_(device, config);
    configure_trigger_mode_(device, config);

    if (!config.hdr_enable) {
        set_gain_(device, config);
    }

    if (config.compressed) {
        std::string compressed_pixel_format = "QOI_RGB8";
        Arena::SetNodeValue<GenICam::gcstring>(device->GetNodeMap(), "PixelFormat",
                                               compressed_pixel_format.c_str());
        log_info("PixelFormat set to " + compressed_pixel_format + " for hardware compression");
    }

    if (!config.hdr_enable) {
        set_exposure_(device, config);
    }

    set_frame_rate_(device, config);

    // first set network parameters, let packet size negotiation complete first, then calculate inter-packet delay
    auto stream_nodemap = device->GetTLStreamNodeMap();
    Arena::SetNodeValue<bool>(stream_nodemap, "StreamAutoNegotiatePacketSize", true);
    Arena::SetNodeValue<bool>(stream_nodemap, "StreamPacketResendEnable", true);

    try {
        GenApi::CEnumerationPtr pBufferModeNode = stream_nodemap->GetNode("StreamBufferCountMode");
        GenApi::CIntegerPtr pBufferCountNode = stream_nodemap->GetNode("StreamBufferCountManual");

        if (pBufferModeNode && GenApi::IsAvailable(pBufferModeNode) &&
            GenApi::IsWritable(pBufferModeNode) &&
            pBufferCountNode && GenApi::IsAvailable(pBufferCountNode) &&
            GenApi::IsWritable(pBufferCountNode)) {

            Arena::SetNodeValue<GenICam::gcstring>(stream_nodemap, "StreamBufferCountMode", "Manual");
            int64_t buffer_count = is_hdr ? 32 : 16;
            Arena::SetNodeValue<int64_t>(stream_nodemap, "StreamBufferCountManual", buffer_count);
            log_info("  Stream buffer count set to " + std::to_string(buffer_count));
        } else {
            log_info("  StreamBufferCount not configurable on this device, skipping");
        }
    } catch (const GenICam::GenericException& ge) {
        log_warn("  Could not set stream buffer count: " + std::string(ge.what()));
    } catch (const std::exception& e) {
        log_warn("  Could not set stream buffer count: " + std::string(e.what()));
    }

    // all formats/resolutions configured before calculating delay, at this point pixelformat_pfnc is correctly assigned and can be used for data rate calculation
    set_inter_packet_delay_(device, config, camera_index);

    log_info("Device configured: " + config.serial);
}




void ArenaCameraNode::set_binning_(Arena::IDevice* device, const CameraConfig& config)
{
    try {
        auto nodemap = device->GetNodeMap();

        if (config.binning_x > 1 || config.binning_y > 1) {
            // Check if current pixel format is compatible with binning
            // RGB8, BGR8, and other color-processed formats do NOT support binning
            // Only Bayer formats and mono formats support binning
            GenICam::gcstring format_gcstring = Arena::GetNodeValue<GenICam::gcstring>(nodemap, "PixelFormat");
            std::string current_format = std::string(format_gcstring.c_str());
            bool is_color_processed = (/*current_format.find("RGB") != std::string::npos ||
                                       current_format.find("BGR") != std::string::npos ||*/
                                       current_format.find("YUV") != std::string::npos);

            if (is_color_processed) {
                log_warn("WARNING: Binning requested but current pixel format (" + current_format +
                         ") does not support binning on color cameras!");
                log_warn("  Binning is only supported with Bayer formats (e.g., BayerRG8) or Mono formats.");
                log_warn("  Please change pixelformat in config to a Bayer format to use binning.");
                log_warn("  Skipping binning configuration.");
                return;
            }

            GenApi::CIntegerPtr pBinningVerticalNode = nullptr;
            GenApi::CIntegerPtr pBinningHorizontalNode = nullptr;

            // For Bayer formats, use Sensor binning (Digital binning doesn't support > 1x1 with Bayer)
            // For processed formats, use Digital binning
            bool use_sensor_binning = (current_format.find("Bayer") != std::string::npos ||
                                       current_format.find("Mono") != std::string::npos);

            if (use_sensor_binning) {
                // Try Sensor binning for Bayer/Mono formats
                try {
                    GenApi::CEnumerationPtr pBinningSelectorNode = nodemap->GetNode("BinningSelector");
                    if (pBinningSelectorNode && GenApi::IsAvailable(pBinningSelectorNode)) {
                        GenApi::CEnumEntryPtr binningSensorEntry = pBinningSelectorNode->GetEntryByName("Sensor");
                        if (binningSensorEntry && GenApi::IsAvailable(binningSensorEntry)) {
                            Arena::SetNodeValue<GenICam::gcstring>(nodemap, "BinningSelector", "Sensor");
                            log_info("  BinningSelector set to Sensor (required for Bayer/Mono formats)");

                            // Try to get binning nodes
                            pBinningVerticalNode = nodemap->GetNode("BinningVertical");
                            pBinningHorizontalNode = nodemap->GetNode("BinningHorizontal");
                        }
                    }
                } catch (const std::exception& e) {
                    log_warn("  Sensor binning not available: " + std::string(e.what()));
                }
            } else {
                // Try Digital binning for processed formats (RGB, BGR, etc.)
                try {
                    GenApi::CEnumerationPtr pBinningSelectorNode = nodemap->GetNode("BinningSelector");
                    if (pBinningSelectorNode && GenApi::IsAvailable(pBinningSelectorNode)) {
                        GenApi::CEnumEntryPtr binningDigitalEntry = pBinningSelectorNode->GetEntryByName("Digital");
                        if (binningDigitalEntry && GenApi::IsAvailable(binningDigitalEntry)) {
                            Arena::SetNodeValue<GenICam::gcstring>(nodemap, "BinningSelector", "Digital");
                            log_info("  BinningSelector set to Digital");

                            // Try to get binning nodes
                            pBinningVerticalNode = nodemap->GetNode("BinningVertical");
                            pBinningHorizontalNode = nodemap->GetNode("BinningHorizontal");
                        }
                    }
                } catch (const std::exception& e) {
                    log_info("  Digital binning not available: " + std::string(e.what()));
                }
            }

            if (!pBinningVerticalNode || !GenApi::IsAvailable(pBinningVerticalNode) ||
                !pBinningHorizontalNode || !GenApi::IsAvailable(pBinningHorizontalNode)) {
                log_warn("  Binning not supported: BinningVertical or BinningHorizontal not available");
                return;
            }

            // Set binning values FIRST (before setting mode)
            // This is the correct sequence per Arena SDK examples
            try {
                // Check if binning nodes are writable
                if (!GenApi::IsWritable(pBinningHorizontalNode) || !GenApi::IsWritable(pBinningVerticalNode)) {
                    log_warn("  Binning nodes are not writable");
                    return;
                }

                // Get valid range and increment for binning
                int64_t maxBinH = pBinningHorizontalNode->GetMax();
                int64_t maxBinV = pBinningVerticalNode->GetMax();
                int64_t minBinH = pBinningHorizontalNode->GetMin();
                int64_t minBinV = pBinningVerticalNode->GetMin();
                int64_t incBinH = pBinningHorizontalNode->GetInc();
                int64_t incBinV = pBinningVerticalNode->GetInc();

                log_info("  Binning range: H[" + std::to_string(minBinH) + "-" + std::to_string(maxBinH) +
                         " inc:" + std::to_string(incBinH) + "], V[" + std::to_string(minBinV) + "-" +
                         std::to_string(maxBinV) + " inc:" + std::to_string(incBinV) + "]");

                // Clamp binning values to valid range and ensure they meet increment requirement
                int64_t binning_x = std::min(std::max(static_cast<int64_t>(config.binning_x), minBinH), maxBinH);
                int64_t binning_y = std::min(std::max(static_cast<int64_t>(config.binning_y), minBinV), maxBinV);

                // Adjust to nearest valid value based on increment
                if (incBinH > 0) {
                    binning_x = minBinH + ((binning_x - minBinH) / incBinH) * incBinH;
                }
                if (incBinV > 0) {
                    binning_y = minBinV + ((binning_y - minBinV) / incBinV) * incBinV;
                }

                if (binning_x != config.binning_x || binning_y != config.binning_y) {
                    log_warn("  Requested binning " + std::to_string(config.binning_x) + "x" +
                             std::to_string(config.binning_y) + " clamped to " +
                             std::to_string(binning_x) + "x" + std::to_string(binning_y));
                }

                Arena::SetNodeValue<int64_t>(nodemap, "BinningHorizontal", binning_x);
                Arena::SetNodeValue<int64_t>(nodemap, "BinningVertical", binning_y);
                log_info("  Binning set to " + std::to_string(binning_x) + "x" + std::to_string(binning_y));

                // Only try to set binning mode if NOT using Sensor binning
                // Sensor binning is done in hardware and doesn't support mode configuration
                if (!use_sensor_binning) {
                    // Set binning mode for Digital/ISP binning (Sum gives brighter images compared to Average)
                    try {
                        GenApi::CEnumerationPtr pBinningVerticalModeNode = nodemap->GetNode("BinningVerticalMode");
                        GenApi::CEnumerationPtr pBinningHorizontalModeNode = nodemap->GetNode("BinningHorizontalMode");

                        bool can_set_mode = false;
                        if (pBinningVerticalModeNode && GenApi::IsAvailable(pBinningVerticalModeNode) &&
                            GenApi::IsWritable(pBinningVerticalModeNode) &&
                            pBinningHorizontalModeNode && GenApi::IsAvailable(pBinningHorizontalModeNode) &&
                            GenApi::IsWritable(pBinningHorizontalModeNode)) {
                            can_set_mode = true;
                        }

                        if (can_set_mode) {
                            Arena::SetNodeValue<GenICam::gcstring>(nodemap, "BinningVerticalMode", "Sum");
                            Arena::SetNodeValue<GenICam::gcstring>(nodemap, "BinningHorizontalMode", "Sum");
                            log_info("  Binning mode set to Sum");
                        } else {
                            log_info("  Binning mode not available for Digital binning");
                        }
                    } catch (const std::exception& mode_e) {
                        log_warn("  Could not set binning mode: " + std::string(mode_e.what()));
                    }
                } else {
                    log_info("  Sensor binning active (mode configuration not applicable)");
                }
            } catch (const std::exception& inner_e) {
                log_warn("  Failed to set binning values: " + std::string(inner_e.what()));
            }
        }
    } catch (const std::exception& e) {
        log_warn("  Failed to set binning: " + std::string(e.what()));
    }
}

void ArenaCameraNode::set_roi_(Arena::IDevice* device, const CameraConfig& config)
{
    try {
        auto nodemap = device->GetNodeMap();

        // Get the valid range and increment for Width and Height
        GenApi::CIntegerPtr pWidthNode = nodemap->GetNode("Width");
        GenApi::CIntegerPtr pHeightNode = nodemap->GetNode("Height");

        if (!pWidthNode || !pHeightNode || !GenApi::IsAvailable(pWidthNode) || !GenApi::IsAvailable(pHeightNode)) {
            log_warn("  Width or Height nodes not available");
            return;
        }

        int64_t widthMin = pWidthNode->GetMin();
        int64_t widthMax = pWidthNode->GetMax();
        int64_t widthInc = pWidthNode->GetInc();
        int64_t heightMin = pHeightNode->GetMin();
        int64_t heightMax = pHeightNode->GetMax();
        int64_t heightInc = pHeightNode->GetInc();

        if (config.use_roi) {
            // Set offset first (must be set before size)
            Arena::SetNodeValue<int64_t>(nodemap, "OffsetX", config.offset_x);
            Arena::SetNodeValue<int64_t>(nodemap, "OffsetY", config.offset_y);

            // Validate and adjust ROI size to meet constraints
            int64_t width = std::min(std::max(static_cast<int64_t>(config.roi_width), widthMin), widthMax);
            int64_t height = std::min(std::max(static_cast<int64_t>(config.roi_height), heightMin), heightMax);

            // Adjust to nearest valid value based on increment
            if (widthInc > 0) {
                width = widthMin + ((width - widthMin) / widthInc) * widthInc;
            }
            if (heightInc > 0) {
                height = heightMin + ((height - heightMin) / heightInc) * heightInc;
            }

            if (width != static_cast<int64_t>(config.roi_width) || height != static_cast<int64_t>(config.roi_height)) {
                log_warn("  Requested ROI size " + std::to_string(config.roi_width) + "x" +
                         std::to_string(config.roi_height) + " adjusted to " +
                         std::to_string(width) + "x" + std::to_string(height) +
                         " (range: " + std::to_string(widthMin) + "-" + std::to_string(widthMax) +
                         " inc:" + std::to_string(widthInc) + " x " +
                         std::to_string(heightMin) + "-" + std::to_string(heightMax) +
                         " inc:" + std::to_string(heightInc) + ")");
            }

            // Set ROI size
            Arena::SetNodeValue<int64_t>(nodemap, "Width", width);
            Arena::SetNodeValue<int64_t>(nodemap, "Height", height);

            log_info("  ROI set to (" + std::to_string(config.offset_x) + "," +
                     std::to_string(config.offset_y) + ") " +
                     std::to_string(width) + "x" + std::to_string(height));
        } else {
            // Validate and adjust image size to meet constraints
            int64_t width = std::min(std::max(static_cast<int64_t>(config.width), widthMin), widthMax);
            int64_t height = std::min(std::max(static_cast<int64_t>(config.height), heightMin), heightMax);

            // Adjust to nearest valid value based on increment
            if (widthInc > 0) {
                width = widthMin + ((width - widthMin) / widthInc) * widthInc;
            }
            if (heightInc > 0) {
                height = heightMin + ((height - heightMin) / heightInc) * heightInc;
            }

            if (width != static_cast<int64_t>(config.width) || height != static_cast<int64_t>(config.height)) {
                log_warn("  Requested image size " + std::to_string(config.width) + "x" +
                         std::to_string(config.height) + " adjusted to " +
                         std::to_string(width) + "x" + std::to_string(height) +
                         " (range: " + std::to_string(widthMin) + "-" + std::to_string(widthMax) +
                         " inc:" + std::to_string(widthInc) + " x " +
                         std::to_string(heightMin) + "-" + std::to_string(heightMax) +
                         " inc:" + std::to_string(heightInc) + ")");
            }

            // Use validated resolution
            Arena::SetNodeValue<int64_t>(nodemap, "Width", width);
            Arena::SetNodeValue<int64_t>(nodemap, "Height", height);
            log_info("  Image size set to " + std::to_string(width) + "x" +
                     std::to_string(height));
        }
    } catch (const std::exception& e) {
        log_warn("  Failed to set ROI: " + std::string(e.what()));
    }
}

void ArenaCameraNode::configure_trigger_mode_(Arena::IDevice* device, const CameraConfig& config)
{
    auto nodemap = device->GetNodeMap();
    try {
        // First completely disable trigger mode
        Arena::SetNodeValue<GenICam::gcstring>(nodemap, "TriggerMode", "Off");

        // Configure Line2 as input
        Arena::SetNodeValue<GenICam::gcstring>(nodemap, "LineSelector", "Line2");
        Arena::SetNodeValue<GenICam::gcstring>(nodemap, "LineMode", "Input");

        // Configure trigger parameters (configure while trigger mode is off)
        Arena::SetNodeValue<GenICam::gcstring>(nodemap, "TriggerSelector", "FrameStart");
        Arena::SetNodeValue<GenICam::gcstring>(nodemap, "TriggerSource", "Line2");
        Arena::SetNodeValue<GenICam::gcstring>(nodemap, "TriggerActivation", "RisingEdge");

        // Enable or keep trigger mode disabled based on config
        if (config.trigger_mode) {
            // For hardware trigger, set acquisition mode to Continuous
            // The camera will wait for external trigger signals
            Arena::SetNodeValue<GenICam::gcstring>(nodemap, "AcquisitionMode", "Continuous");
            
            // Enable trigger overlap for better performance (if supported)
            try {
                Arena::SetNodeValue<GenICam::gcstring>(nodemap, "TriggerOverlap", "Off");
                //log_info("TriggerOverlap set to ReadOut for better performance");
            } catch (...) {
                // TriggerOverlap may not be available on all cameras
            }

            Arena::SetNodeValue<GenICam::gcstring>(nodemap, "TriggerMode", "On");
            log_info("Hardware trigger enabled (Source: Line2, Activation: RisingEdge)");
        } else {
            log_info("Trigger mode disabled (will run in continuous mode)");
        }
    } catch (const GenICam::GenericException& ge) {
        log_warn("GenICam exception configuring trigger: " + std::string(ge.what()));
    } catch (const std::exception& e) {
        log_warn("Failed to configure trigger mode: " + std::string(e.what()));
    }
}

void ArenaCameraNode::set_gain_(Arena::IDevice* device, const CameraConfig& config)
{
    try {
        auto nodemap = device->GetNodeMap();
        Arena::SetNodeValue<double>(nodemap, "Gain", config.gain);
        log_info("  Gain set to " + std::to_string(config.gain));
    } catch (const std::exception& e) {
        log_warn("  Failed to set gain: " + std::string(e.what()));
    }
}
void ArenaCameraNode::enumerate_pixel_formats_(Arena::IDevice* device)
{
    auto nodemap = device->GetNodeMap();
    GenApi::CEnumerationPtr pPixelFormat = nodemap->GetNode("PixelFormat");
    if (!pPixelFormat || !GenApi::IsAvailable(pPixelFormat)) {
        log_warn("PixelFormat node not available");
        return;
    }

    GenApi::NodeList_t entries;
    pPixelFormat->GetEntries(entries);

    std::string formats = "Supported PixelFormats: ";
    for (auto& entry : entries) {
        GenApi::CEnumEntryPtr enumEntry(entry);
        if (enumEntry && GenApi::IsAvailable(enumEntry)) {
            formats += std::string(enumEntry->GetSymbolic().c_str()) + " ";
        }
    }
    log_info(formats);
}

void ArenaCameraNode::set_pixelformat_(Arena::IDevice* device, CameraConfig& config)
{
    try {
        auto nodemap = device->GetNodeMap();

        auto trim_copy = [](const std::string& value) {
            auto first = std::find_if_not(value.begin(), value.end(), [](unsigned char ch) {
                return std::isspace(ch) != 0;
            });
            auto last = std::find_if_not(value.rbegin(), value.rend(), [](unsigned char ch) {
                return std::isspace(ch) != 0;
            }).base();
            if (first >= last) {
                return std::string();
            }
            return std::string(first, last);
        };

        auto to_lower_copy = [](std::string value) {
            std::transform(value.begin(), value.end(), value.begin(), [](unsigned char ch) {
                return static_cast<char>(std::tolower(ch));
            });
            return value;
        };

        auto is_camera_pixel_format_supported = [&](const std::string& pixel_format) {
            GenApi::CEnumerationPtr pPixelFormat = nodemap->GetNode("PixelFormat");
            if (!pPixelFormat || !GenApi::IsAvailable(pPixelFormat)) {
                return false;
            }

            GenApi::NodeList_t entries;
            pPixelFormat->GetEntries(entries);
            for (auto& entry : entries) {
                GenApi::CEnumEntryPtr enumEntry(entry);
                if (enumEntry && GenApi::IsAvailable(enumEntry)) {
                    if (std::string(enumEntry->GetSymbolic().c_str()) == pixel_format) {
                        return true;
                    }
                }
            }
            return false;
        };

        if (!config.pixelformat_ros.empty()) {
            std::string requested_format = trim_copy(config.pixelformat_ros);
            std::string requested_lower = to_lower_copy(requested_format);

            auto ros_to_pfnc_it = K_ROS2_PIXELFORMAT_TO_PFNC.find(requested_format);
            if (ros_to_pfnc_it == K_ROS2_PIXELFORMAT_TO_PFNC.end()) {
                ros_to_pfnc_it = K_ROS2_PIXELFORMAT_TO_PFNC.find(requested_lower);
            }

            if (ros_to_pfnc_it != K_ROS2_PIXELFORMAT_TO_PFNC.end()) {
                config.pixelformat_ros = ros_to_pfnc_it->first;
                config.pixelformat_pfnc = ros_to_pfnc_it->second;
            } else {
                if (!is_camera_pixel_format_supported(requested_format)) {
                    throw std::invalid_argument("Pixel format not supported: " + config.pixelformat_ros +
                                                " (expected ROS encoding like bayer_rggb8 or PFNC like BayerRG8)");
                }

                config.pixelformat_pfnc = requested_format;
                auto pfnc_to_ros_it = K_PFNC_TO_ROS2_PIXELFORMAT.find(config.pixelformat_pfnc);
                if (pfnc_to_ros_it != K_PFNC_TO_ROS2_PIXELFORMAT.end()) {
                    config.pixelformat_ros = pfnc_to_ros_it->second;
                }
            }

            Arena::SetNodeValue<GenICam::gcstring>(nodemap, "PixelFormat",
                                                   config.pixelformat_pfnc.c_str());
            log_info("  Pixel format set to " + config.pixelformat_pfnc);
        } else {
            config.pixelformat_pfnc = Arena::GetNodeValue<GenICam::gcstring>(nodemap, "PixelFormat");
            config.pixelformat_ros = K_PFNC_TO_ROS2_PIXELFORMAT[config.pixelformat_pfnc];
        }
    } catch (const std::exception& e) {
        log_warn("  Failed to set pixel format: " + std::string(e.what()));
    }
}

void ArenaCameraNode::set_exposure_(Arena::IDevice* device, const CameraConfig& config)
{
    if (config.set_exposure_time) {
        try {
            auto nodemap = device->GetNodeMap();

            // Check if current pixel format is a processed format
            // Processed formats (RGB8, BGR8, YUV) typically use ISP with automatic exposure
            GenICam::gcstring format_gcstring = Arena::GetNodeValue<GenICam::gcstring>(nodemap, "PixelFormat");
            std::string current_format = std::string(format_gcstring.c_str());
            bool is_processed_format = (/*current_format.find("RGB") != std::string::npos ||
                                        current_format.find("BGR") != std::string::npos ||*/
                                        current_format.find("YUV") != std::string::npos ||
                                        current_format.find("YCbCr") != std::string::npos);

            if (is_processed_format) {
                log_warn("  Manual exposure control not recommended for processed format (" + current_format + ")");
                log_warn("  Processed formats typically use ISP with automatic exposure control");
                log_warn("  Skipping manual exposure time configuration");
                return;
            }
            
            Arena::SetNodeValue<GenICam::gcstring>(nodemap, "ExposureAuto", "Off");
            Arena::SetNodeValue<double>(nodemap, "ExposureTime", config.exposure_time);
            log_info("  Exposure time set to " + std::to_string(config.exposure_time) + " us");
        } catch (const std::exception& e) {
            log_warn("  Failed to set exposure: " + std::string(e.what()));
        }
    }
    else {
          auto nodemap = device->GetNodeMap();
          Arena::SetNodeValue<GenICam::gcstring>(nodemap, "ExposureAuto", "Continuous");
          Arena::SetNodeValue<int64_t>(nodemap, "TargetBrightness", 70);
          }
}

void ArenaCameraNode::set_frame_rate_(Arena::IDevice* device, const CameraConfig& config)
{
    try {
        auto nodemap = device->GetNodeMap();

        // Enable AcquisitionFrameRateEnable first
        GenApi::CNodePtr pFrameRateEnableNode = nodemap->GetNode("AcquisitionFrameRateEnable");
        if (pFrameRateEnableNode && GenApi::IsAvailable(pFrameRateEnableNode)) {
            Arena::SetNodeValue<bool>(nodemap, "AcquisitionFrameRateEnable", true);
        }

        // Get the max frame rate
        GenApi::CFloatPtr pFrameRateNode = nodemap->GetNode("AcquisitionFrameRate");
        if (!pFrameRateNode || !GenApi::IsAvailable(pFrameRateNode)) {
            log_warn("  AcquisitionFrameRate node not available");
            return;
        }

        double max_fps = pFrameRateNode->GetMax();
        double min_fps = pFrameRateNode->GetMin();

        // Use the lower value between requested FPS and max FPS
        double target_fps = std::min(config.fps, max_fps);
        target_fps = std::max(target_fps, min_fps);

        if (target_fps != config.fps) {
            log_info("  Requested FPS " + std::to_string(config.fps) + " adjusted to " +
                     std::to_string(target_fps) + " (range: " + std::to_string(min_fps) +
                     "-" + std::to_string(max_fps) + ")");
        }

        Arena::SetNodeValue<double>(nodemap, "AcquisitionFrameRate", target_fps);
        log_info("  Frame rate set to " + std::to_string(target_fps) + " FPS");
    } catch (const std::exception& e) {
        log_warn("  Failed to set frame rate: " + std::string(e.what()));
    }
}
void ArenaCameraNode::publish_images_loop_(size_t camera_index)
{
    auto& config = camera_configs_[camera_index];
    auto device = devices_[camera_index];
    log_info("publish_images_loop_ started for camera " + config.serial);
   

    // Increase timeout for hardware trigger mode - may need to wait longer for external signal
    //constexpr int kTimeoutMs = 5000;  // 5 seconds timeout for hardware trigger
    int kTimeoutMs;
    if (config.trigger_mode) {
        kTimeoutMs = 5000;
        } 
    else {
        // fps min 0.1, 10000ms 
        int frame_interval_ms = static_cast<int>(1000.0 / config.fps);
        bool camera_is_hdr = (config.camera_type == "HDR_AltaView" || 
                            config.camera_type == "HDR");
        int multiplier = camera_is_hdr ? 8 : 3;
        kTimeoutMs = std::max(frame_interval_ms * multiplier, 500);
        }
    while (rclcpp::ok() && keep_running_.load())
    {
        Arena::IImage* pImage = nullptr;

        try
        {
            // For hardware trigger mode:
            // - No need to call TransferStart/TransferStop
            // - Just wait for the image after external trigger signal arrives
            // - GetImage will block until trigger is received and image is ready

            // Acquire compressed image
            if (config.compressed)
            {
                auto pCompressedImage = device->GetCompressedImage(kTimeoutMs);
                if (!pCompressedImage)
                {
                    log_warn("Failed to get compressed image from camera " + config.serial);
                    continue;
                }
                pImage = Arena::ImageFactory::DecompressImage(pCompressedImage);
                if (!pImage)
                {
                    log_warn("Failed to decompress image from camera " + config.serial);
                    device->RequeueBuffer(pCompressedImage);
                    continue;
                }

                // Publish image
                publish_single_image_(camera_index, pImage);

                Arena::ImageFactory::Destroy(pImage);
                pImage = nullptr;

                device->RequeueBuffer(pCompressedImage);
            }
            else
            {
                //auto t1 = std::chrono::steady_clock::now();
                pImage = device->GetImage(kTimeoutMs);
                //auto t2 = std::chrono::steady_clock::now();
                //auto wait_ms = std::chrono::duration_cast<std::chrono::milliseconds>(t2-t1).count();
                //log_info("Camera " + config.serial + " GetImage took " + std::to_string(wait_ms) + "ms");
                /*if (!pImage)
                {
                    log_warn("Failed to get image from camera " + config.serial);
                    continue;
                }*/
                /*if (wait_ms == 0) {
                    device->RequeueBuffer(pImage);
                    pImage = nullptr;
                    continue;
                }*/
                publish_single_image_(camera_index, pImage);

                device->RequeueBuffer(pImage);
                pImage = nullptr;
            }

            // Note: For hardware trigger, do NOT call TransferStop after each frame
            // TransferStop would halt the transfer and require re-arming, causing low FPS
            // The camera automatically re-arms for the next trigger when using hardware trigger mode

            if (!keep_running_.load())
            {
                break;
            }
        }
        catch (const GenICam::GenericException& ge)
        {
            if (pImage)
            {
                device->RequeueBuffer(pImage);
                pImage = nullptr;
            }
            log_warn("GenICam exception in publish loop: " + std::string(ge.what()));
            std::this_thread::sleep_for(std::chrono::milliseconds(200));
        }
        catch (const std::exception& e)
        {
            if (pImage)
            {
                device->RequeueBuffer(pImage);
                pImage = nullptr;
            }
            log_warn("Std exception in publish loop: " + std::string(e.what()));
            std::this_thread::sleep_for(std::chrono::milliseconds(200));
        }
        catch (...)
        {
            if (pImage)
            {
                device->RequeueBuffer(pImage);
                pImage = nullptr;
            }
            log_warn("Unknown exception in publish loop for camera " + config.serial);
            std::this_thread::sleep_for(std::chrono::milliseconds(500));
        }
    }

    log_info("Publishing thread for camera " + config.serial + " terminated");
}


void ArenaCameraNode::publish_single_image_(size_t camera_index, Arena::IImage* pImage)
{
    auto& config = camera_configs_[camera_index];
    try {
        sensor_msgs::msg::Image image_msg;

        std::string pfnc = config.pixelformat_pfnc;
        if (pfnc.find("Bayer") != std::string::npos) {
            int w = pImage->GetWidth();
            int h = pImage->GetHeight();
            cv::Mat bayer(h, w, CV_8UC1, (void*)pImage->GetData());
            cv::Mat rgb;

            
            // BayerRG -> COLOR_BayerRG2BGR BGR，encoding use bgr8
            // BayerBG -> COLOR_BayerBG2BGR BGR，encoding use bgr8
            int cv_code = cv::COLOR_BayerRG2BGR; // default to BayerRG
            if (pfnc.find("BayerBG") != std::string::npos) {
                cv_code = cv::COLOR_BayerBG2BGR;
            } else if (pfnc.find("BayerGB") != std::string::npos) {
                cv_code = cv::COLOR_BayerGB2BGR;
            } else if (pfnc.find("BayerGR") != std::string::npos) {
                cv_code = cv::COLOR_BayerGR2BGR;
            }
            cv::cvtColor(bayer, rgb, cv_code);

            image_msg.header.stamp = this->now();
            image_msg.header.frame_id = "camera_" + config.serial;
            image_msg.height = h;
            image_msg.width = w;
            image_msg.encoding = "rgb8";  // 与cv_code输出匹配
            image_msg.is_bigendian = false;
            image_msg.step = w * 3;
            image_msg.data.assign(rgb.data, rgb.data + rgb.total() * rgb.elemSize());
        } else {
            msg_from_arena_image_(pImage, image_msg, config);
        }

        if (image_publishers_[camera_index]) {
            image_publishers_[camera_index]->publish(
                std::make_unique<sensor_msgs::msg::Image>(image_msg));
        }
    } catch (const std::exception& e) {
        log_warn("publish_single_image_ exception for camera " + config.serial + ": " + e.what());
    }
}


void ArenaCameraNode::msg_from_arena_image_(Arena::IImage* pImage,
                                            sensor_msgs::msg::Image& image_msg,
                                            const CameraConfig& config)
{
    // Header
    // Arena timestamps are only useful if the camera/transport is configured to provide them.
    // Fall back to the node clock so ROS consumers always receive a valid stamp.
    /*const uint64_t camera_timestamp_ns = pImage->GetTimestampNs();
    if (camera_timestamp_ns < 0) {
        image_msg.header.stamp.sec = static_cast<uint32_t>(camera_timestamp_ns / 1000000000ULL);
        image_msg.header.stamp.nanosec = static_cast<uint32_t>(camera_timestamp_ns % 1000000000ULL);
    } else {
        const auto ros_now = this->now();
        const auto ros_now_ns = ros_now.nanoseconds();
        image_msg.header.stamp.sec = static_cast<int32_t>(ros_now_ns / 1000000000LL);
        image_msg.header.stamp.nanosec = static_cast<uint32_t>(ros_now_ns % 1000000000LL);
        log_warn("Camera timestamp unavailable for " + config.serial + ", using ROS time instead");
    }*/
    const auto ros_now = this->now();
    const auto ros_now_ns = ros_now.nanoseconds();
    image_msg.header.stamp.sec = static_cast<int32_t>(ros_now_ns / 1000000000LL);
    image_msg.header.stamp.nanosec = static_cast<uint32_t>(ros_now_ns % 1000000000LL);
    image_msg.header.frame_id = "camera_" + config.serial;

    // Dimensions
    image_msg.height = pImage->GetHeight();
    image_msg.width = pImage->GetWidth();

    // Encoding
    image_msg.encoding = config.pixelformat_ros;

    // Endianness
    image_msg.is_bigendian = pImage->GetPixelEndianness() == Arena::EPixelEndianness::PixelEndiannessBig;

    // Step
    auto pixel_length_in_bytes = pImage->GetBitsPerPixel() / 8;
    auto width_length_in_bytes = pImage->GetWidth() * pixel_length_in_bytes;
    image_msg.step = static_cast<sensor_msgs::msg::Image::_step_type>(width_length_in_bytes);

    // Data
    auto image_data_length_in_bytes = width_length_in_bytes * pImage->GetHeight();
    image_msg.data.resize(image_data_length_in_bytes);
    std::memcpy(&image_msg.data[0], pImage->GetData(), image_data_length_in_bytes);
}


bool ArenaCameraNode::is_hdr_camera_(Arena::IDevice* device)
{
    try {
        auto nodemap = device->GetNodeMap();

        // Check if HDR-related nodes exist
        GenApi::CNodePtr pNode = nodemap->GetNode("DeviceModelName");
        if (pNode && GenApi::IsReadable(pNode)) {
            GenApi::CStringPtr pModelName = static_cast<GenApi::CStringPtr>(pNode);
            std::string modelName = pModelName->GetValue().c_str();

            // TRI054S and TDR054S are HDR camera models with IMX490 sensor
            if (modelName.find("TRI054S") != std::string::npos ||
                modelName.find("TDR054S") != std::string::npos) {
                return true;
            }
        }

        // Alternative: Check for HDR-specific features
        GenApi::CNodePtr pHdrNode = nodemap->GetNode("HdrMode");
        if (pHdrNode && GenApi::IsAvailable(pHdrNode)) {
            return true;
        }
    } catch (const std::exception& e) {
        log_warn("Could not determine if camera is HDR: " + std::string(e.what()));
    }

    return false;
}

void ArenaCameraNode::configure_hdr_camera_(Arena::IDevice* device, const CameraConfig& config)
{
    try {
        auto nodemap = device->GetNodeMap();

        log_info("Configuring HDR camera settings");

        // Disable automatic exposure and gain for HDR mode
        Arena::SetNodeValue<GenICam::gcstring>(nodemap, "ExposureAuto", "Off");
        Arena::SetNodeValue<GenICam::gcstring>(nodemap, "GainAuto", "Off");

        // Set HDR output mode
        if (config.hdr_output_mode == "HDR") {
            // 24-bit linear HDR output
            Arena::SetNodeValue<GenICam::gcstring>(nodemap, "HdrMode", "HDR");
            log_info("  HDR Mode: 24-bit Linear HDR");
        } else if (config.hdr_output_mode == "HDRToneMap8") {
            Arena::SetNodeValue<GenICam::gcstring>(nodemap, "HdrMode", "HDRToneMap8");
            log_info("  HDR Mode: 8-bit Tone Mapped");
        } else if (config.hdr_output_mode == "HDRToneMap10") {
            Arena::SetNodeValue<GenICam::gcstring>(nodemap, "HdrMode", "HDRToneMap10");
            log_info("  HDR Mode: 10-bit Tone Mapped");
        } else if (config.hdr_output_mode == "HDRToneMap12") {
            Arena::SetNodeValue<GenICam::gcstring>(nodemap, "HdrMode", "HDRToneMap12");
            log_info("  HDR Mode: 12-bit Tone Mapped");
        }

        // Configure HDR channel gains (if not using auto)
        try {
            Arena::SetNodeValue<int64_t>(nodemap, "HdrChannelSelector", 0);
            Arena::SetNodeValue<double>(nodemap, "HdrGain", config.hdr_gain_ch0);
            log_info("  HDR Channel 0 Gain: " + std::to_string(config.hdr_gain_ch0));

            Arena::SetNodeValue<int64_t>(nodemap, "HdrChannelSelector", 1);
            Arena::SetNodeValue<double>(nodemap, "HdrGain", config.hdr_gain_ch1);
            log_info("  HDR Channel 1 Gain: " + std::to_string(config.hdr_gain_ch1));

            Arena::SetNodeValue<int64_t>(nodemap, "HdrChannelSelector", 2);
            Arena::SetNodeValue<double>(nodemap, "HdrGain", config.hdr_gain_ch2);
            log_info("  HDR Channel 2 Gain: " + std::to_string(config.hdr_gain_ch2));

            Arena::SetNodeValue<int64_t>(nodemap, "HdrChannelSelector", 3);
            Arena::SetNodeValue<double>(nodemap, "HdrGain", config.hdr_gain_ch3);
            log_info("  HDR Channel 3 Gain: " + std::to_string(config.hdr_gain_ch3));
        } catch (const std::exception& e) {
            log_warn("  Could not set HDR channel gains: " + std::string(e.what()));
        }

        // Configure HDR channel exposure times
        try {
            Arena::SetNodeValue<int64_t>(nodemap, "HdrChannelSelector", 0);
            Arena::SetNodeValue<double>(nodemap, "HdrExposureTime", config.hdr_exposure_ch0);
            log_info("  HDR Channel 0 Exposure: " + std::to_string(config.hdr_exposure_ch0) + " us");

            Arena::SetNodeValue<int64_t>(nodemap, "HdrChannelSelector", 2);
            Arena::SetNodeValue<double>(nodemap, "HdrExposureTime", config.hdr_exposure_ch2);
            log_info("  HDR Channel 2 Exposure: " + std::to_string(config.hdr_exposure_ch2) + " us");
        } catch (const std::exception& e) {
            log_warn("  Could not set HDR channel exposures: " + std::string(e.what()));
        }

        // Configure AltaView tone mapping if enabled
        if (config.use_altaview && config.camera_type == "HDR_AltaView") {
            configure_altaview_(device, config);
        }
    } catch (const std::exception& e) {
        log_err("Failed to configure HDR camera: " + std::string(e.what()));
        throw;
    }
}

void ArenaCameraNode::configure_altaview_(Arena::IDevice* device, const CameraConfig& config)
{
    try {
        auto nodemap = device->GetNodeMap();

        log_info("Configuring AltaView tone mapping");

        // Enable AltaView if available
        try {
            Arena::SetNodeValue<bool>(nodemap, "AltaViewEnable", true);
            log_info("  AltaView enabled");
        } catch (const std::exception& e) {
            log_warn("  AltaView not available: " + std::string(e.what()));
            return;
        }

        // Set knee points for tone curve
        try {
            Arena::SetNodeValue<int64_t>(nodemap, "AltaViewKneePoint1", config.altaview_knee_point_1);
            Arena::SetNodeValue<int64_t>(nodemap, "AltaViewKneePoint2", config.altaview_knee_point_2);
            log_info("  Knee Points: " + std::to_string(config.altaview_knee_point_1) +
                     ", " + std::to_string(config.altaview_knee_point_2));
        } catch (const std::exception& e) {
            log_warn("  Could not set knee points: " + std::string(e.what()));
        }

        // Set gamma correction
        try {
            Arena::SetNodeValue<double>(nodemap, "AltaViewGamma", config.altaview_gamma);
            log_info("  Gamma: " + std::to_string(config.altaview_gamma));
        } catch (const std::exception& e) {
            log_warn("  Could not set gamma: " + std::string(e.what()));
        }

        // Set highlights and shadows adjustments
        try {
            Arena::SetNodeValue<int64_t>(nodemap, "AltaViewHighlights", config.altaview_highlights);
            Arena::SetNodeValue<int64_t>(nodemap, "AltaViewShadows", config.altaview_shadows);
            log_info("  Highlights: " + std::to_string(config.altaview_highlights) +
                     ", Shadows: " + std::to_string(config.altaview_shadows));
        } catch (const std::exception& e) {
            log_warn("  Could not set highlights/shadows: " + std::string(e.what()));
        }
    } catch (const std::exception& e) {
        log_err("Failed to configure AltaView: " + std::string(e.what()));
    }
}

void ArenaCameraNode::cleanup_devices_()
{
    log_info("Cleaning up devices...");

    // Signal all threads to stop
    keep_running_.store(false);

    // Wait for action command thread to finish
    if (action_command_thread_ && action_command_thread_->joinable()) {
        log_info("Waiting for action command thread to terminate...");
        action_command_thread_->join();
        action_command_thread_.reset();
        log_info("Action command thread terminated");
    }

    // Wait for all publishing threads to finish
    log_info("Waiting for publishing threads to terminate...");
    for (auto& thread_ptr : publishing_threads_) {
        if (thread_ptr && thread_ptr->joinable()) {
            thread_ptr->join();
        }
    }
    publishing_threads_.clear();
    log_info("All publishing threads terminated");

    // Now safely stop devices
    for (size_t i = 0; i < devices_.size(); i++) {
        if (devices_[i]) {
            try {
                // Stop the stream
                devices_[i]->StopStream();
                log_info("  Device " + std::to_string(i) + " stream stopped");
            } catch (const std::exception& e) {
                log_warn("  Error stopping device " + std::to_string(i) + ": " + std::string(e.what()));
            } catch (...) {
                log_warn("  Unknown error stopping device " + std::to_string(i));
            }
        }
    }

    // Clear devices before system destruction
    devices_.clear();
    log_info("Device cleanup complete");

    // Give a small delay to ensure all resources are released
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
}
