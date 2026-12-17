// topic_chain_latency: measures how long a frame takes to get from one topic of a pipeline to the
// next, without trusting any time written into the messages.
//
// header.stamp is used only as a frame ID: every stage of this pipeline copies the camera stamp
// from its input to its output, so the same stamp on two topics means the same frame. The time
// for each topic is the publish time the middleware records (rmw source_timestamp, host system
// clock). If the RMW leaves it at 0, the monitor's receive time is used instead.
//
// Messages are taken serialized and never deserialized, so watching large images costs one copy.
// Any message type whose first field is a std_msgs/Header (directly or nested, such as
// CameraCompressedStreamData.data.header) works, as long as it is listed in kTypes below.
//
// The pipeline may branch: 'previous' names, for each topic, the topic it is made from (empty:
// the one before it in 'topics'). Every topic but the first must come after its previous topic.
//
// Usage:
//   ros2 run insta360_ros_driver topic_chain_latency --ros-args -p topics:="['/dual_fisheye/image/compressed_stream', '/dual_fisheye/image', '/equirectangular/image']"

#include <algorithm>
#include <cinttypes>
#include <cstring>
#include <fstream>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

#include <geometry_msgs/msg/quaternion_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/serialized_message.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include "insta360_ros_driver/msg/camera_compressed_stream_data.hpp"

namespace
{

using SerializedCallback =
  std::function<void(const rclcpp::SerializedMessage &, const rclcpp::MessageInfo &)>;
using SubscribeFn = std::function<rclcpp::SubscriptionBase::SharedPtr(
    rclcpp::Node &, const std::string &, const rclcpp::QoS &, SerializedCallback)>;

template<typename MsgT>
SubscribeFn subscriber_for()
{
  return [](rclcpp::Node & node, const std::string & topic, const rclcpp::QoS & qos,
           SerializedCallback cb) -> rclcpp::SubscriptionBase::SharedPtr {
      return node.create_subscription<MsgT>(topic, qos, cb);
    };
}

// Types that start with a std_msgs/Header. Add a line here to watch another one.
const std::unordered_map<std::string, SubscribeFn> kTypes = {
  {"sensor_msgs/msg/Image", subscriber_for<sensor_msgs::msg::Image>()},
  {"sensor_msgs/msg/CompressedImage", subscriber_for<sensor_msgs::msg::CompressedImage>()},
  {"sensor_msgs/msg/Imu", subscriber_for<sensor_msgs::msg::Imu>()},
  {"geometry_msgs/msg/QuaternionStamped", subscriber_for<geometry_msgs::msg::QuaternionStamped>()},
  {"insta360_ros_driver/msg/CameraCompressedStreamData",
    subscriber_for<insta360_ros_driver::msg::CameraCompressedStreamData>()},
};

// Reads header.stamp from CDR: a 4-byte encapsulation header, then int32 sec, uint32 nanosec.
bool read_stamp_ns(const rclcpp::SerializedMessage & msg, int64_t & stamp_ns)
{
  const auto & raw = msg.get_rcl_serialized_message();
  if (raw.buffer_length < 12 || raw.buffer[0] != 0x00 || raw.buffer[1] > 0x01) {
    return false;
  }
  const bool little_endian = raw.buffer[1] == 0x01;
  auto read_u32 = [&](size_t off) {
      const uint8_t * p = raw.buffer + off;
      return little_endian ?
             (uint32_t(p[0]) | uint32_t(p[1]) << 8 | uint32_t(p[2]) << 16 | uint32_t(p[3]) << 24) :
             (uint32_t(p[3]) | uint32_t(p[2]) << 8 | uint32_t(p[1]) << 16 | uint32_t(p[0]) << 24);
    };
  const int32_t sec = static_cast<int32_t>(read_u32(4));
  const uint32_t nanosec = read_u32(8);
  stamp_ns = int64_t(sec) * 1000000000LL + nanosec;
  return true;
}

struct Window
{
  std::vector<double> ms;
  void add(double v) {ms.push_back(v);}
  std::string summary()
  {
    if (ms.empty()) {
      return "no matched frames";
    }
    std::sort(ms.begin(), ms.end());
    double sum = 0;
    for (double v : ms) {
      sum += v;
    }
    auto pct = [&](double p) {return ms[std::min(ms.size() - 1, size_t(p * (ms.size() - 1) + 0.5))];};
    char buf[160];
    std::snprintf(buf, sizeof(buf), "n=%4zu mean %7.1f  min %7.1f  p50 %7.1f  p95 %7.1f  max %7.1f ms",
      ms.size(), sum / ms.size(), ms.front(), pct(0.5), pct(0.95), ms.back());
    return buf;
  }
};

}  // namespace

class TopicChainLatency : public rclcpp::Node
{
public:
  TopicChainLatency()
  : Node("topic_chain_latency")
  {
    topics_ = declare_parameter<std::vector<std::string>>("topics", std::vector<std::string>{});
    const double report_period_s = declare_parameter<double>("report_period_s", 5.0);
    const std::string time_source = declare_parameter<std::string>("time_source", "publish");
    max_pending_ = static_cast<size_t>(std::max<int64_t>(1,
      declare_parameter<int64_t>("max_pending_frames", 900)));
    const std::string csv_path = declare_parameter<std::string>("csv_path", "");
    qos_depth_ = static_cast<size_t>(std::max<int64_t>(1, declare_parameter<int64_t>("qos_depth", 10)));

    const auto previous = declare_parameter<std::vector<std::string>>("previous", std::vector<std::string>{});
    if (topics_.size() < 2) {
      throw std::runtime_error("parameter 'topics' needs at least two topics, in pipeline order");
    }
    if (!previous.empty() && previous.size() != topics_.size()) {
      throw std::runtime_error("parameter 'previous' must be empty or have one entry per topic");
    }
    parent_.assign(topics_.size(), 0);
    for (size_t i = 1; i < topics_.size(); ++i) {
      parent_[i] = i - 1;
      if (!previous.empty() && !previous[i].empty()) {
        auto p = std::find(topics_.begin(), topics_.begin() + i, previous[i]);
        if (p == topics_.begin() + i) {
          throw std::runtime_error("previous topic " + previous[i] + " of " + topics_[i] +
                  " must be listed in 'topics' before it");
        }
        parent_[i] = static_cast<size_t>(p - topics_.begin());
      }
    }
    if (time_source != "publish" && time_source != "receive") {
      throw std::runtime_error("parameter 'time_source' must be 'publish' or 'receive'");
    }
    use_publish_time_ = time_source == "publish";

    const size_t n = topics_.size();
    subs_.resize(n);
    hop_.resize(n);
    total_.resize(n);
    lost_.assign(n, 0);
    unmatched_.assign(n, 0);
    received_.assign(n, 0);
    fallback_.assign(n, 0);
    duplicates_.assign(n, 0);
    checked_up_to_.assign(n, INT64_MIN);

    if (!csv_path.empty()) {
      csv_.open(csv_path);
      if (!csv_) {
        throw std::runtime_error("cannot open csv_path " + csv_path);
      }
      csv_ << "stamp_ns";
      for (const auto & t : topics_) {
        csv_ << "," << t << "_ns";
      }
      csv_ << "\n";
      RCLCPP_INFO(get_logger(), "Writing per-frame times (ns, host system clock) to %s", csv_path.c_str());
    }

    RCLCPP_INFO(get_logger(), "stage 0: %s", topics_[0].c_str());
    for (size_t i = 1; i < n; ++i) {
      RCLCPP_INFO(get_logger(), "stage %zu: %s (from %s)", i, topics_[i].c_str(), topics_[parent_[i]].c_str());
    }
    RCLCPP_INFO(get_logger(), "time source: %s", use_publish_time_ ?
      "publish time (rmw source_timestamp), receive time if the RMW does not give it" :
      "receive time in this node");

    discovery_timer_ = create_wall_timer(std::chrono::seconds(1), [this]() {subscribe_pending();});
    report_timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(report_period_s)),
      [this]() {report();});
    subscribe_pending();
  }

  ~TopicChainLatency() override
  {
    while (!frames_.empty()) {
      finish(frames_.begin());
    }
  }

private:
  struct Frame
  {
    std::vector<int64_t> t;  // ns per stage, 0 = not seen
  };

  void subscribe_pending()
  {
    const auto graph = get_topic_names_and_types();
    bool all = true;
    for (size_t i = 0; i < topics_.size(); ++i) {
      if (subs_[i]) {
        continue;
      }
      auto it = graph.find(topics_[i]);
      if (it == graph.end() || it->second.empty()) {
        all = false;
        continue;
      }
      const std::string & type = it->second.front();
      auto factory = kTypes.find(type);
      if (factory == kTypes.end()) {
        RCLCPP_ERROR_ONCE(get_logger(), "%s has type %s, which is not in kTypes of %s",
          topics_[i].c_str(), type.c_str(), __FILE__);
        all = false;
        continue;
      }
      // Best effort matches both reliable and best-effort publishers and never makes a
      // reliable publisher wait for this node.
      subs_[i] = factory->second(*this, topics_[i], rclcpp::QoS(qos_depth_).best_effort(),
          [this, i](const rclcpp::SerializedMessage & msg, const rclcpp::MessageInfo & info) {
            on_message(i, msg, info);
          });
      RCLCPP_INFO(get_logger(), "subscribed to %s [%s]", topics_[i].c_str(), type.c_str());
    }
    if (all) {
      discovery_timer_->cancel();
    }
  }

  void on_message(size_t stage, const rclcpp::SerializedMessage & msg, const rclcpp::MessageInfo & info)
  {
    const auto & rmw_info = info.get_rmw_message_info();
    int64_t t = use_publish_time_ ? rmw_info.source_timestamp : 0;
    if (t == 0) {
      t = rmw_info.received_timestamp;
      if (t == 0) {
        t = std::chrono::duration_cast<std::chrono::nanoseconds>(
          std::chrono::system_clock::now().time_since_epoch()).count();
      }
      if (use_publish_time_) {
        ++fallback_[stage];
      }
    }

    int64_t stamp;
    if (!read_stamp_ns(msg, stamp)) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000,
        "%s: cannot read header.stamp (not CDR?)", topics_[stage].c_str());
      return;
    }
    ++received_[stage];

    auto it = frames_.find(stamp);
    if (it == frames_.end()) {
      it = frames_.emplace(stamp, Frame{std::vector<int64_t>(topics_.size(), 0)}).first;
    }
    Frame & f = it->second;
    if (f.t[stage] != 0) {
      ++duplicates_[stage];  // same stamp again on this topic: keep the first
      return;
    }
    f.t[stage] = t;

    if (stage > 0) {
      const size_t prev = parent_[stage];
      if (f.t[prev] != 0) {
        hop_[stage].add((t - f.t[prev]) * 1e-6);
      } else {
        ++unmatched_[stage];
      }
      if (f.t[0] != 0) {
        total_[stage].add((t - f.t[0]) * 1e-6);
      }
    }

    if (stage > 0) {
      // Stamps rise on every topic, so a frame older than this one that reached the previous
      // stage but not this one will never arrive here.
      auto from = frames_.lower_bound(checked_up_to_[stage]);
      for (auto old = from; old != it; ++old) {
        if (old->second.t[parent_[stage]] != 0 && old->second.t[stage] == 0) {
          ++lost_[stage];
        }
      }
      checked_up_to_[stage] = std::max(checked_up_to_[stage], stamp);
    }

    bool complete = true;  // reached every topic that is being published
    for (size_t i = 0; i < f.t.size(); ++i) {
      complete = complete && (f.t[i] != 0 || !subs_[i]);
    }
    if (complete) {
      finish(it);
    }
    while (frames_.size() > max_pending_) {
      finish(frames_.begin());
    }
  }

  // Counts a frame that reached a stage but not the next one as lost there, then forgets it.
  // A topic not subscribed yet (its node not running) counts no losses.
  void finish(std::map<int64_t, Frame>::iterator it)
  {
    const Frame & f = it->second;
    for (size_t i = 1; i < f.t.size(); ++i) {
      if (subs_[i] && f.t[parent_[i]] != 0 && f.t[i] == 0 && it->first >= checked_up_to_[i]) {
        ++lost_[i];
      }
    }
    if (csv_.is_open()) {
      csv_ << it->first;
      for (int64_t v : f.t) {
        csv_ << ",";
        if (v != 0) {
          csv_ << v;
        }
      }
      csv_ << "\n";
    }
    frames_.erase(it);
  }

  void report()
  {
    std::string out = "per-stage delay (frames matched by header.stamp, times from " +
      std::string(use_publish_time_ ? "publish" : "receive") + "):";
    for (size_t i = 0; i < topics_.size(); ++i) {
      char line[512];
      if (!subs_[i]) {
        std::snprintf(line, sizeof(line), "\n  [%zu] %s  not published", i, topics_[i].c_str());
      } else if (i == 0) {
        std::snprintf(line, sizeof(line), "\n  [0] %s  received %" PRIu64,
          topics_[0].c_str(), received_[0]);
      } else {
        std::snprintf(line, sizeof(line),
          "\n  [%zu] %s -> %s\n        hop:   %s\n        total: %s\n        received %" PRIu64
          ", lost after previous stage %" PRIu64 ", no previous-stage match %" PRIu64,
          i, topics_[parent_[i]].c_str(), topics_[i].c_str(), hop_[i].summary().c_str(),
          total_[i].summary().c_str(), received_[i], lost_[i], unmatched_[i]);
      }
      out += line;
      if (fallback_[i] > 0) {
        out += "  (receive time used for " + std::to_string(fallback_[i]) + ": RMW gave no publish time)";
      }
      if (duplicates_[i] > 0) {
        out += "  (" + std::to_string(duplicates_[i]) + " repeated stamps ignored)";
      }
      hop_[i].ms.clear();
      total_[i].ms.clear();
      lost_[i] = unmatched_[i] = received_[i] = fallback_[i] = duplicates_[i] = 0;
    }
    RCLCPP_INFO(get_logger(), "%s", out.c_str());
    if (csv_.is_open()) {
      csv_.flush();
    }
  }

  std::vector<std::string> topics_;
  std::vector<size_t> parent_;  // per stage: index of the stage it is made from
  bool use_publish_time_ = true;
  size_t max_pending_ = 900;
  size_t qos_depth_ = 10;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subs_;
  std::map<int64_t, Frame> frames_;  // by header.stamp, oldest first
  std::vector<Window> hop_, total_;
  std::vector<int64_t> checked_up_to_;  // per stage: older frames already checked for loss
  std::vector<uint64_t> lost_, unmatched_, received_, fallback_, duplicates_;
  std::ofstream csv_;
  rclcpp::TimerBase::SharedPtr discovery_timer_, report_timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TopicChainLatency>());
  rclcpp::shutdown();
  return 0;
}
