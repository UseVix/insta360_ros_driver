#include <ins_realtime_stitcher.h>
#include <ins_stitcher.h>

#include <rclcpp/rclcpp.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include "insta360_ros_driver/msg/camera_preview_info.hpp"
#include "insta360_ros_driver/msg/exposure_data.hpp"
#include "insta360_ros_driver/msg/camera_compressed_stream_data.hpp"

#include <geometry_msgs/msg/quaternion_stamped.hpp>

#include "decoded_frame_list.hpp"
#include "decoder_delay_patch.hpp"
#include "h264_header_patch.hpp"
#include "stabilization_patch.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstring>
#include <deque>
#include <fstream>
#include <map>
#include <mutex>
#include <memory>
#include <string>
#include <thread>
#include <vector>

namespace arvrender {
struct Quat {
    float x;
    float y;
    float z;
    float w;
};

class SequenceStabilizer {
public:
    Quat GetStabilizerQuaternion(double timestamp);
    Quat GetDirectionalQuaternion(double timestamp);
};
}

class MediaSdkStitcherNode : public rclcpp::Node
{
public:
    MediaSdkStitcherNode()
        : Node("media_sdk_stitcher")
    {
        declare_parameter("input_video_topic", "/dual_fisheye/image/compressed_stream");
        declare_parameter("input_imu_topic", "/imu/data_raw");
        declare_parameter("output_topic", "/equirectangular/image");
        declare_parameter("orientation_topic", "/equirectangular/flowstate_orientation");
        declare_parameter("exposure_data_topic", "/camera/exposure_data");
        declare_parameter("camera_preview_info_topic", "/insta360/camera_preview_info");
        declare_parameter("output_width", 1920);
        declare_parameter("output_height", 960);
        declare_parameter("stitch_type", "dynamicstitch");
        declare_parameter("enable_flowstate", true);
        declare_parameter("enable_direction_lock", false);
        declare_parameter("enable_deflicker", false);
        declare_parameter("enable_defringe", false);
        // "sdk": the SDK's stabilization rotation is applied to the output (FlowState / direction lock).
        // "none": no rotation is applied; the equirectangular image stays fixed to the camera.
        declare_parameter("disable_stabilization", true);
        // Frames handed to MediaSDK that have not come out yet (see note_fed / note_out).
        // backlog_csv_path: one row per frame going in and per frame coming out; empty disables.
        // backlog_report_period_s: summary in the log every so many seconds; 0 disables.
        declare_parameter("backlog_csv_path", "");
        declare_parameter("backlog_report_period_s", 5.0);
        // Read once: max_waiting_frames here, gpu_decoder_max_held_frames when MediaSDK is configured.
        declare_parameter("max_waiting_frames", 2, read_only_int(
            "Most decoded frames that may stay waiting inside MediaSDK after it has taken the frame for "
            "the current packet; the oldest beyond that are thrown out", 0, 100));
        declare_parameter("gpu_decoder_max_held_frames", 2, read_only_int(
            "Most decoded frames MediaSDK's GPU decoder may hold back before handing one out "
            "(MediaSDK's own value is 4)", 0, insta360_ros_driver::kSdkMaxHeldFrames));
        max_waiting_ = static_cast<size_t>(get_parameter("max_waiting_frames").as_int());

        ins::InitEnv();
        ins::SetModelFileRootDir(MEDIA_SDK_MODEL_DIR);
        ins::SetLogLevel(ins::InsLogLevel::WARNING);
        stitcher_ = std::make_shared<ins::RealTimeStitcher>();

        output_pub_ = create_publisher<sensor_msgs::msg::Image>(
            get_parameter("output_topic").as_string(), rclcpp::SensorDataQoS());
        orientation_pub_ = create_publisher<geometry_msgs::msg::QuaternionStamped>(
            get_parameter("orientation_topic").as_string(), rclcpp::QoS(1).reliable());
        // Use RELIABLE QoS(10) to match publisher and prevent packet drops
        video_sub_ = create_subscription<insta360_ros_driver::msg::CameraCompressedStreamData>(
            get_parameter("input_video_topic").as_string(), rclcpp::QoS(10),
            [this](insta360_ros_driver::msg::CameraCompressedStreamData::SharedPtr msg,
                   const rclcpp::MessageInfo& info) { video_callback(msg, info); });
        imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
            get_parameter("input_imu_topic").as_string(), rclcpp::SensorDataQoS(),
            std::bind(&MediaSdkStitcherNode::imu_callback, this, std::placeholders::_1));
        exposure_sub_ = create_subscription<insta360_ros_driver::msg::ExposureData>(
            get_parameter("exposure_data_topic").as_string(), rclcpp::SystemDefaultsQoS(),
            std::bind(&MediaSdkStitcherNode::exposure_callback, this, std::placeholders::_1));
        rclcpp::QoS metadata_qos(1);
        metadata_qos.reliable().transient_local();
        metadata_sub_ = create_subscription<insta360_ros_driver::msg::CameraPreviewInfo>(
            get_parameter("camera_preview_info_topic").as_string(), metadata_qos,
            std::bind(&MediaSdkStitcherNode::metadata_callback, this, std::placeholders::_1));
        setup_backlog();
        preallocate_frames(get_parameter("output_width").as_int(), get_parameter("output_height").as_int());
        publish_thread_ = std::thread([this]() { publish_loop(); });
        RCLCPP_INFO(get_logger(), "Waiting for camera preview metadata");
    }

    ~MediaSdkStitcherNode() override
    {
        // Stop publishing first: a stitch callback waiting for a free image then returns, so
        // CancelStitch() cannot wait on it.
        {
            std::lock_guard<std::mutex> lock(frame_mutex_);
            stop_publishing_ = true;
        }
        frame_queued_cv_.notify_all();
        frame_freed_cv_.notify_all();
        if (publish_thread_.joinable()) {
            publish_thread_.join();
        }
        if (stitcher_) {
            stitcher_->CancelStitch();
        }
        std::lock_guard<std::mutex> lock(backlog_mutex_);
        if (backlog_csv_.is_open()) {
            backlog_csv_.flush();
        }
    }

private:
    // An integer parameter that cannot change after startup, with a description and a range ROS checks.
    static rcl_interfaces::msg::ParameterDescriptor read_only_int(const std::string& description,
                                                                 int64_t min, int64_t max)
    {
        rcl_interfaces::msg::ParameterDescriptor descriptor;
        descriptor.description = description;
        descriptor.read_only = true;
        rcl_interfaces::msg::IntegerRange range;
        range.from_value = min;
        range.to_value = max;
        range.step = 1;
        descriptor.integer_range.push_back(range);
        return descriptor;
    }

    static int64_t stamp_to_ms(const builtin_interfaces::msg::Time& stamp)
    {
        return static_cast<int64_t>(stamp.sec) * 1000LL + stamp.nanosec / 1000000;
    }

    void metadata_callback(const insta360_ros_driver::msg::CameraPreviewInfo::SharedPtr msg)
    {
        if (configured_) {
            return;
        }
        configure_stitcher(*msg);
        stitcher_->StartStitch();
        configured_ = true;
        RCLCPP_INFO(get_logger(), "MediaSDK configured automatically for %s", msg->camera_name.c_str());
    }

    void configure_stitcher(const insta360_ros_driver::msg::CameraPreviewInfo& preview)
    {
        ins::CameraInfo camera_info;
        camera_info.cameraName = preview.camera_name;
        const auto decode_type = preview.decode_type;
        camera_info.decode_type = decode_type == "h265"
            ? ins::VideoDecodeType::kH265 : ins::VideoDecodeType::kH264;
        if (camera_info.decode_type == ins::VideoDecodeType::kH264) {
            std::string error;
            if (insta360_ros_driver::install_h264_header_patch(error)) {
                RCLCPP_INFO(get_logger(), "H.264 header patch installed, so MediaSDK can open the hardware decoder");
            } else {
                RCLCPP_ERROR(get_logger(),
                    "H.264 header patch not installed (%s). MediaSDK will decode on the CPU.", error.c_str());
            }
        }
        const auto max_held = static_cast<int>(get_parameter("gpu_decoder_max_held_frames").as_int());
        std::string delay_error;
        if (insta360_ros_driver::install_decoder_delay_patch(max_held, delay_error)) {
            RCLCPP_INFO(get_logger(), "GPU decoder holds back at most %d decoded frames (MediaSDK's own limit is %d)",
                        max_held, insta360_ros_driver::kSdkMaxHeldFrames);
        } else {
            RCLCPP_ERROR(get_logger(), "GPU decoder limit not set (%s). It may hold back up to %d frames.",
                         delay_error.c_str(), insta360_ros_driver::kSdkMaxHeldFrames);
        }
        std::string limit_error;
        if (!decoded_frames_.attach(stitcher_.get(), limit_error)) {
            RCLCPP_ERROR(get_logger(),
                "Delay limit not active (%s). The stitching delay can grow if the decoder is held up.", limit_error.c_str());
        }
        h265_ = camera_info.decode_type == ins::VideoDecodeType::kH265;
        camera_info.SetCalibration(
            preview.camera_offset,
            preview.crop_src_width, preview.crop_src_height,
            preview.crop_dst_width, preview.crop_dst_height,
            preview.crop_offset_x, preview.crop_offset_y);
        // Gyro delay and rolling-shutter sweep time, passed through unchanged. CameraSDK 2.2.4 fills
        // them as the camera's gyro_timestamp / rolling_shutter_time options (ms) x 1e6, and
        // MediaSDK 3.2.0 multiplies them by 1e-6 to get ms (the header's "microseconds" is wrong):
        // gyro_timestamp -> SequenceStabilizer::SetDelayTimeMs(value*1e-6 - 1),
        // sweep_timestamp -> SequenceStabilizer::SetSweepTimeMs(value*1e-6).
        // Values <= 0 are ignored, and both only take effect with FlowState enabled.
        camera_info.gyro_timestamp = preview.delay_timestamp;
        camera_info.sweep_timestamp = preview.sweep_time;
        stitcher_->SetCameraInfo(camera_info);

        const auto stitch_type = get_parameter("stitch_type").as_string();
        if (stitch_type == "template") {
            stitcher_->SetStitchType(ins::STITCH_TYPE::TEMPLATE);
        } else if (stitch_type == "optflow") {
            stitcher_->SetStitchType(ins::STITCH_TYPE::OPTFLOW);
        } else if (stitch_type == "aistitch") {
            stitcher_->SetStitchType(ins::STITCH_TYPE::AIFLOW);
        } else {
            stitcher_->SetStitchType(ins::STITCH_TYPE::DYNAMICSTITCH);
        }
        stitcher_->SetOutputSize(
            get_parameter("output_width").as_int(),
            get_parameter("output_height").as_int());
        
        bool disable_stabilization = get_parameter("disable_stabilization").as_bool();
        if (disable_stabilization ) {
            std::string error;
            const bool installed = insta360_ros_driver::install_patch(error);
            if (installed) {
                stabilization_disabled_ = true;
                RCLCPP_INFO(get_logger(),
                    "stabilization SDK stabilization rotation disabled, output stays fixed to the camera. "
                    "%s still publishes the stabilizer quaternion (camera attitude), not the applied rotation (identity).",
                    get_parameter("orientation_topic").as_string().c_str());
            } else {
                RCLCPP_ERROR(get_logger(),
                    "stabilization could not disable the SDK stabilization rotation (%s). "
                    "Falling back to SDK stabilization; output images ARE stabilized.", error.c_str());
            }
        } 

        bool flowstate = get_parameter("enable_flowstate").as_bool();
        if (!flowstate) {
            // The stabilizer object must exist even when its rotation is not applied:
            // libMediaSDK dereferences it for every frame and crashes without it.
             RCLCPP_WARN(get_logger(),
                "MediaSDK RealTimeStitcher requires FlowState stabilization enabled to avoid a null stabilizer crash in libMediaSDK.");
        }
        stitcher_->EnableFlowState(flowstate);
        stitcher_->EnableDirectionLock(get_parameter("enable_direction_lock").as_bool());
        stitcher_->EnableDeflicker(get_parameter("enable_deflicker").as_bool());
        stitcher_->EnableDefringe(get_parameter("enable_defringe").as_bool());
        stitcher_->SetStitchRealTimeDataCallback(
            [this](uint8_t* data[4], int linesize[4], int width, int height,
                   int format, int64_t timestamp) {
                publish_frame(data, linesize, width, height, format, timestamp);
            });
        stitcher_->SetStitchStateCallback(
            [this](int error, const char* info) {
                RCLCPP_ERROR(get_logger(), "MediaSDK stitch error %d: %s", error,
                             info ? info : "unknown");
            });
    }

    // --- Startup ----------------------------------------------------------------------------
    // MediaSDK lets only one decoded frame through per packet, so every packet that is fed while no
    // decoded frame is ready stays as delay for the whole run. At startup that would happen twice:
    //  - The decoder opens only when the first keyframe arrives, because it needs the stream's
    //    header from it. So the first keyframe is fed alone, and the video follows from the next one.
    //    If the decoder takes longer to open than that, limit_delay() clears what piled up.
    //  - When the first decoded frames come through, the renderer starts and blocks one
    //    HandleVideoData call. The packets that queue up meanwhile would then be fed faster than
    //    they can be decoded, so they are skipped, again up to the next keyframe.
    // Returns whether to feed this packet.
    bool startup_lets_through(const uint8_t* data, size_t size)
    {
        const auto now = std::chrono::steady_clock::now();
        switch (startup_) {
        case Startup::kFirstKeyframe:
            if (!is_keyframe_packet(data, size)) {
                return false;
            }
            startup_ = Startup::kDecoderOpening;
            first_keyframe_time_ = now;
            RCLCPP_INFO(get_logger(),
                "Startup: first keyframe given to MediaSDK to open its decoder; skipping video until the next keyframe");
            return true;
        case Startup::kDecoderOpening:
            if (!is_keyframe_packet(data, size)) {
                return false;
            }
            startup_ = Startup::kRendererStarting;
            return true;
        case Startup::kRendererStarting:
            if (!picture_out_) {
                return true;
            }
            break;  // the renderer started without blocking a call
        case Startup::kRendererStarted:
            if (!is_keyframe_packet(data, size)) {
                return false;
            }
            break;
        case Startup::kDone:
            return true;
        }
        startup_ = Startup::kDone;
        RCLCPP_INFO(get_logger(), "Startup: done, feeding all video from now on, %.1f s after the first keyframe",
                    std::chrono::duration<double>(now - first_keyframe_time_).count());
        return true;
    }

    void startup_note_call(int64_t call_ns)
    {
        if (startup_ == Startup::kRendererStarting && call_ns > kBlockedCallNs) {
            startup_ = Startup::kRendererStarted;
            RCLCPP_INFO(get_logger(),
                "Startup: MediaSDK's renderer started and blocked a call for %.0f ms; skipping video until the next keyframe",
                call_ns * 1e-6);
        }
    }

    // The camera's keyframe packets start with the stream's header: the SPS for H.264, the VPS for
    // H.265. MediaSDK makes the same check before it opens its decoder.
    bool is_keyframe_packet(const uint8_t* data, size_t size) const
    {
        if (size < 5 || data[0] != 0 || data[1] != 0) {
            return false;
        }
        const size_t nal = data[2] == 1 ? 3 : (data[2] == 0 && data[3] == 1) ? 4 : 0;  // after the start code
        if (nal == 0) {
            return false;
        }
        return h265_ ? ((data[nal] >> 1) & 0x3f) == 32 : (data[nal] & 0x1f) == 7;
    }

    // --- Delay limit ------------------------------------------------------------------------
    // MediaSDK lets one decoded frame through per packet. If none is ready when a packet arrives,
    // because the decoder is held up, the SDK falls one packet further behind for good. So right after
    // each packet is fed, once MediaSDK has taken that packet's frame out of the list, the decoded
    // frames still waiting beyond max_waiting_frames are thrown out, oldest first, instead of shown.
    // That also clears what piles up while the decoder opens.
    // Only decoded pictures are thrown out, never packets. The decoder keeps its own reference to
    // every frame that later ones are built on, so keyframes, reference frames and throwaway frames
    // can all be removed here without breaking the frames after them. The frames the decoder holds
    // back (gpu_decoder_max_held_frames) are not in this list.
    // At least 1 is needed because the camera sends its packets in pairs, about 1 ms apart: after the
    // first packet of a pair has taken its frame, one must still be waiting for the second. The default
    // of 2 keeps one more in reserve for uneven decoding, at one frame time (33 ms) more delay. If
    // MediaSDK decodes on the CPU, a keyframe can take longer than two frame times to decode, and then
    // frames around it are lost.
    void limit_delay()
    {
        if (!decoded_frames_.attached()) {
            return;
        }
        const size_t waiting = decoded_frames_.waiting();
        if (waiting > max_waiting_) {
            decoded_frames_.remove_oldest(waiting - max_waiting_);
            thrown_out_ += waiting - max_waiting_;
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                "Delay limit: more than %zu decoded frames were waiting, threw out the oldest (%zu so far)",
                max_waiting_, thrown_out_);
        }
    }

    void video_callback(const insta360_ros_driver::msg::CameraCompressedStreamData::SharedPtr msg,
                        const rclcpp::MessageInfo& info)
    {
        if (!configured_ || !startup_lets_through(msg->data.data.data(), msg->data.data.size())) {
            return;
        }
        const int64_t stamp_ms = stamp_to_ms(msg->data.header.stamp);
        // Recorded before the call, so a frame cannot come out before it is counted in.
        const int64_t fed_ns = wall_ns();
        const size_t backlog = note_fed(stamp_ms, fed_ns);
        // MediaSDK silently drops packets unless the stream type is one of the camera's
        // own values: 0x20 is a single stream carrying both lenses, which is what the
        // driver publishes (0x21/0x22 are the two halves of a dual-stream camera).
        // TODO check if the units are right. There is inconsistency between comments in headers and what reverse engineering of sdk makes you think.
        stitcher_->HandleVideoData(
            msg->data.data.data(), msg->data.data.size(), stamp_ms,
            msg->stream_type, msg->stream_index);
        const int64_t call_ns = wall_ns() - fed_ns;
        limit_delay();  // MediaSDK has taken this packet's frame out of the list by now
        note_fed_done(stamp_ms, fed_ns, backlog, info.get_rmw_message_info().source_timestamp, call_ns);
        startup_note_call(call_ns);
    }

    // --- MediaSDK backlog -------------------------------------------------------------------
    // MediaSDK queues packets inside HandleVideoData and stitches them on its own thread; its
    // API cannot report or limit that queue. So the backlog is counted from outside: a frame
    // is in the SDK from HandleVideoData until it comes out through the stitch callback.
    // Output stamps only rise, so when a frame comes out, older frames still waiting were
    // dropped by the SDK and are no longer counted.
    //
    // CSV columns (times in ns on the host system clock, the clock rmw publish times use):
    //   host_time_ns     in: just before HandleVideoData; out: when the SDK called back
    //   event            in | out
    //   stamp_ms         camera timestamp of the frame
    //   backlog          frames in the SDK after this event (an "in" row counts its own frame)
    //   publish_time_ns  in: when the driver published the frame (empty if the RMW gives none)
    //   handle_us        in: how long HandleVideoData took (shows whether it blocks)
    //   sdk_ms           out: time from HandleVideoData to the callback for this frame
    //   dropped          out: older frames given up as dropped by the SDK at this output

    static int64_t wall_ns()
    {
        return std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::system_clock::now().time_since_epoch()).count();
    }

    void setup_backlog()
    {
        const auto csv_path = get_parameter("backlog_csv_path").as_string();
        const double report_s = get_parameter("backlog_report_period_s").as_double();
        report_backlog_ = report_s > 0.0;
        if (!csv_path.empty()) {
            backlog_csv_.open(csv_path);
            if (backlog_csv_) {
                backlog_csv_ << "host_time_ns,event,stamp_ms,backlog,publish_time_ns,handle_us,sdk_ms,dropped\n";
                RCLCPP_INFO(get_logger(), "[backlog] writing MediaSDK backlog per frame to %s", csv_path.c_str());
            } else {
                RCLCPP_ERROR(get_logger(), "[backlog] cannot open backlog_csv_path %s; not writing it", csv_path.c_str());
            }
        }
        if (report_backlog_ || backlog_csv_.is_open()) {
            backlog_timer_ = create_wall_timer(
                std::chrono::duration_cast<std::chrono::nanoseconds>(
                    std::chrono::duration<double>(report_backlog_ ? report_s : 5.0)),
                [this]() { report_backlog(); });
        }
    }

    size_t note_fed(int64_t stamp_ms, int64_t fed_ns)
    {
        std::lock_guard<std::mutex> lock(backlog_mutex_);
        in_sdk_.emplace(stamp_ms, fed_ns);  // a repeated stamp keeps its first time
        ++win_.fed;
        win_.max_backlog = std::max(win_.max_backlog, in_sdk_.size());
        return in_sdk_.size();
    }

    void note_fed_done(int64_t stamp_ms, int64_t fed_ns, size_t backlog, int64_t publish_ns, int64_t handle_ns)
    {
        std::lock_guard<std::mutex> lock(backlog_mutex_);
        win_.max_handle_ms = std::max(win_.max_handle_ms, handle_ns * 1e-6);
        if (publish_ns > 0) {
            win_.ros_ms_sum += (fed_ns - publish_ns) * 1e-6;
            ++win_.ros_n;
        }
        if (backlog_csv_.is_open()) {
            backlog_csv_ << fed_ns << ",in," << stamp_ms << "," << backlog << ",";
            if (publish_ns > 0) {
                backlog_csv_ << publish_ns;
            }
            backlog_csv_ << "," << handle_ns / 1000 << ",,\n";
        }
    }

    void note_out(int64_t stamp_ms)
    {
        const int64_t out_ns = wall_ns();
        std::lock_guard<std::mutex> lock(backlog_mutex_);
        int64_t sdk_ns = -1;
        size_t dropped = 0;
        const auto end = in_sdk_.upper_bound(stamp_ms);
        for (auto it = in_sdk_.begin(); it != end; ++it) {
            if (it->first == stamp_ms) {
                sdk_ns = out_ns - it->second;
            } else {
                ++dropped;
            }
        }
        in_sdk_.erase(in_sdk_.begin(), end);
        ++win_.out;
        win_.dropped += dropped;
        if (sdk_ns >= 0) {
            win_.sdk_ms_sum += sdk_ns * 1e-6;
            win_.sdk_ms_max = std::max(win_.sdk_ms_max, sdk_ns * 1e-6);
            ++win_.sdk_n;
        }
        if (backlog_csv_.is_open()) {
            backlog_csv_ << out_ns << ",out," << stamp_ms << "," << in_sdk_.size() << ",,,";
            if (sdk_ns >= 0) {
                backlog_csv_ << sdk_ns / 1000 / 1000.0;
            }
            backlog_csv_ << "," << dropped << "\n";
        }
    }

    void report_backlog()
    {
        std::lock_guard<std::mutex> lock(backlog_mutex_);
        if (backlog_csv_.is_open()) {
            backlog_csv_.flush();
        }
        if (report_backlog_) {
            RCLCPP_INFO(get_logger(),
                "[backlog] frames in MediaSDK: now %zu, max %zu | time in SDK ms: mean %.1f, max %.1f | "
                "driver publish -> callback ms: mean %.1f | in %lu, out %lu, dropped by SDK %lu | "
                "HandleVideoData max %.2f ms",
                in_sdk_.size(), win_.max_backlog,
                win_.sdk_n ? win_.sdk_ms_sum / win_.sdk_n : 0.0, win_.sdk_ms_max,
                win_.ros_n ? win_.ros_ms_sum / win_.ros_n : 0.0,
                static_cast<unsigned long>(win_.fed), static_cast<unsigned long>(win_.out),
                static_cast<unsigned long>(win_.dropped), win_.max_handle_ms);
        }
        win_ = BacklogWindow{};
        win_.max_backlog = in_sdk_.size();
    }

    void imu_callback(const sensor_msgs::msg::Imu::SharedPtr msg)
    {
        if (!configured_) {
            return;
        }
        ins::GyroData gyro{};
        // Both video and gyro timestamps must be aligned in milliseconds
        gyro.timestamp = stamp_to_ms(msg->header.stamp);
        gyro.ax = msg->linear_acceleration.x / 9.80665;
        gyro.ay = msg->linear_acceleration.y / 9.80665;
        gyro.az = msg->linear_acceleration.z / 9.80665;
        gyro.gx = msg->angular_velocity.x;
        gyro.gy = msg->angular_velocity.y;
        gyro.gz = msg->angular_velocity.z;
        stitcher_->HandleGyroData(std::vector<ins::GyroData>{gyro});
    }

    void exposure_callback(const insta360_ros_driver::msg::ExposureData::SharedPtr msg)
    {
        if (!configured_) {
            return;
        }
        ins::ExposureData exposure{};
        // Exposure timestamp is already provided in milliseconds by camera SDK
        exposure.timestamp = msg->timestamp;
        exposure.exposure_time = msg->exposure_time;
        stitcher_->HandleExposureData(exposure);
    }

    // --- Stitched image publishing -----------------------------------------------------------
    // MediaSDK calls publish_frame() on its own thread and waits for it to return, and its
    // buffer is only valid until then. So the callback makes the one copy that cannot be
    // avoided, into a preallocated image, and queues it; publish_loop() publishes queued
    // images in order on its own thread and hands them back. Images are reused, so no frame
    // allocates, zero-fills or page-faults, and publishing by const reference makes no further
    // copy in rclcpp (intra-process is off; the middleware still serializes once). Every frame
    // is published: if all images are queued, the callback waits until one is free.

    static constexpr size_t kFrameImages = 4;

    void preallocate_frames(int64_t width, int64_t height)
    {
        std::lock_guard<std::mutex> lock(frame_mutex_);
        for (size_t i = 0; i < kFrameImages; ++i) {
            auto img = std::make_unique<sensor_msgs::msg::Image>();
            img->header.frame_id = "camera_frame";
            img->encoding = "rgba8";
            size_image(*img, static_cast<int>(width), static_cast<int>(height));
            free_frames_.push_back(std::move(img));
        }
    }

    // Allocates and touches the pixel buffer; only at startup, or if MediaSDK's output size
    // differs from output_width x output_height.
    static void size_image(sensor_msgs::msg::Image& img, int width, int height)
    {
        img.width = width;
        img.height = height;
        img.step = static_cast<uint32_t>(width) * 4;
        img.data.resize(static_cast<size_t>(img.step) * height);
    }

    void publish_frame(uint8_t* data[4], int linesize[4], int width, int height,
                       int format, int64_t timestamp)
    {
        note_out(timestamp);
        if (!data[0] || width <= 0 || height <= 0) {
            return;
        }
        picture_out_ = true;
        std::lock_guard<std::mutex> callback_lock(publish_mutex_);
        std::unique_ptr<sensor_msgs::msg::Image> img;
        {
            std::unique_lock<std::mutex> lock(frame_mutex_);
            frame_freed_cv_.wait(lock, [this]() { return !free_frames_.empty() || stop_publishing_; });
            if (stop_publishing_) {
                return;
            }
            img = std::move(free_frames_.back());
            free_frames_.pop_back();
        }
        fill_image(*img, data[0], linesize[0], width, height, format, timestamp);
        {
            std::lock_guard<std::mutex> lock(frame_mutex_);
            queued_frames_.push_back(std::move(img));
        }
        frame_queued_cv_.notify_one();
        publish_orientation(timestamp);
    }

    static void fill_image(sensor_msgs::msg::Image& img, const uint8_t* src, int src_stride,
                           int width, int height, int format, int64_t timestamp)
    {
        img.header.stamp.sec = static_cast<int32_t>(timestamp / 1000);
        img.header.stamp.nanosec = static_cast<uint32_t>((timestamp % 1000) * 1000000);
        if (img.width != static_cast<uint32_t>(width) || img.height != static_cast<uint32_t>(height)) {
            size_image(img, width, height);
        }
        const char* encoding = format == 0 ? "rgba8" : "bgra8";
        if (img.encoding != encoding) {
            img.encoding = encoding;
        }
        if (src_stride == static_cast<int>(img.step)) {
            std::memcpy(img.data.data(), src, img.data.size());
        } else {
            for (int row = 0; row < height; ++row) {
                std::memcpy(&img.data[row * img.step], src + row * src_stride, img.step);
            }
        }
        // Copy with horizontal flip: reverse pixel order (4 bytes each) within each row,
        // keeping channel order inside a pixel intact. src_stride may include padding,
        // so the last valid pixel of a source row is at (width - 1) * 4, not src_stride - 4.
        /*
        constexpr int pixel_byte_size = 4;
        for (int row = 0; row < height; ++row) {
            const uint8_t* src_row = src + row * src_stride;
            uint8_t* dst_row = &img.data[row * img.step];
            for (int x = 0; x < width; ++x) {
                std::memcpy(dst_row + x * pixel_byte_size, src_row + (width - 1 - x) * pixel_byte_size, pixel_byte_size);
            }
        }
            */
    }

    void publish_loop()
    {
        for (;;) {
            std::unique_ptr<sensor_msgs::msg::Image> img;
            {
                std::unique_lock<std::mutex> lock(frame_mutex_);
                frame_queued_cv_.wait(lock, [this]() { return !queued_frames_.empty() || stop_publishing_; });
                if (stop_publishing_) {
                    return;
                }
                img = std::move(queued_frames_.front());
                queued_frames_.pop_front();
            }
            try {
                output_pub_->publish(*img);
            } catch (const std::exception& error) {
                if (rclcpp::ok()) {
                    RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000,
                                          "Publishing the stitched image failed: %s", error.what());
                }
            }
            {
                std::lock_guard<std::mutex> lock(frame_mutex_);
                free_frames_.push_back(std::move(img));
            }
            frame_freed_cv_.notify_one();
        }
    }

    // Extract internal FlowState stabilization quaternion if available
    void publish_orientation(int64_t timestamp)
    {
        if (!stitcher_) {
            return;
        }
        void* stitcher_raw = stitcher_.get();
        void* imp = *reinterpret_cast<void**>(stitcher_raw);
        if (!imp) {
            return;
        }
        auto* stabilizer = *reinterpret_cast<arvrender::SequenceStabilizer**>(
            reinterpret_cast<char*>(imp) + 0x298);  // MediaSDK 3.2.0 (0x260 in 3.1.1)
        if (!stabilizer) {
            return;
        }
        try {
            auto q = stabilizer->GetStabilizerQuaternion(static_cast<double>(timestamp));
            geometry_msgs::msg::QuaternionStamped quat_msg;
            quat_msg.header.stamp.sec = static_cast<int32_t>(timestamp / 1000);
            quat_msg.header.stamp.nanosec = static_cast<uint32_t>((timestamp % 1000) * 1000000);
            quat_msg.header.frame_id = "camera_frame";
            quat_msg.quaternion.x = q.x;
            quat_msg.quaternion.y = q.y;
            quat_msg.quaternion.z = q.z;
            quat_msg.quaternion.w = q.w;
            orientation_pub_->publish(quat_msg);
        } catch (...) {
            // Stabilizer might not have enough samples yet
        }
    }

    std::shared_ptr<ins::RealTimeStitcher> stitcher_;
    bool configured_ = false;
    bool h265_ = false;
    enum class Startup { kFirstKeyframe, kDecoderOpening, kRendererStarting, kRendererStarted, kDone };
    Startup startup_ = Startup::kFirstKeyframe;
    std::chrono::steady_clock::time_point first_keyframe_time_;
    std::atomic<bool> picture_out_{false};  // set on MediaSDK's thread when the first picture comes out
    // Calls normally take well under 5 ms; on the target machine the renderer's start blocks one for over 100 ms.
    static constexpr int64_t kBlockedCallNs = 50'000'000;
    insta360_ros_driver::DecodedFrameList decoded_frames_;
    size_t max_waiting_ = 0;  // max_waiting_frames
    size_t thrown_out_ = 0;
    bool stabilization_disabled_ = false;
    bool patch_checked_ = false;
    int frames_published_ = 0;
    rclcpp::Subscription<insta360_ros_driver::msg::CameraCompressedStreamData>::SharedPtr video_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
    rclcpp::Subscription<insta360_ros_driver::msg::ExposureData>::SharedPtr exposure_sub_;
    rclcpp::Subscription<insta360_ros_driver::msg::CameraPreviewInfo>::SharedPtr metadata_sub_;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr output_pub_;
    rclcpp::Publisher<geometry_msgs::msg::QuaternionStamped>::SharedPtr orientation_pub_;
    std::mutex publish_mutex_;  // keeps frames in order if MediaSDK calls back from two threads

    // Images move between these lists by pointer; their pixels are never copied again.
    std::vector<std::unique_ptr<sensor_msgs::msg::Image>> free_frames_;  // ready to be filled
    std::deque<std::unique_ptr<sensor_msgs::msg::Image>> queued_frames_;  // waiting to be published
    std::mutex frame_mutex_;
    std::condition_variable frame_queued_cv_, frame_freed_cv_;
    bool stop_publishing_ = false;
    std::thread publish_thread_;

    struct BacklogWindow {
        uint64_t fed = 0, out = 0, dropped = 0, sdk_n = 0, ros_n = 0;
        size_t max_backlog = 0;
        double sdk_ms_sum = 0, sdk_ms_max = 0, ros_ms_sum = 0, max_handle_ms = 0;
    };
    std::mutex backlog_mutex_;  // the SDK calls back on its own thread
    std::map<int64_t, int64_t> in_sdk_;  // camera stamp ms -> host time fed, ns
    BacklogWindow win_;
    bool report_backlog_ = false;
    std::ofstream backlog_csv_;
    rclcpp::TimerBase::SharedPtr backlog_timer_;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    try {
        rclcpp::spin(std::make_shared<MediaSdkStitcherNode>());
    } catch (const std::exception& error) {
        fprintf(stderr, "MediaSDK stitcher failed: %s\n", error.what());
    }
    rclcpp::shutdown();
    return 0;
}
