// C++ port of ramms_tools/streaming/sender.py's StreamSender -- TCP client
// that sends camera frames TO UE's RMSS streaming server. Only the two
// send paths rammp_ui_bridge_node.py actually uses are ported:
// send_image (MessageType::kImageData) and send_depth_uint16
// (MessageType::kFrameDepth, unit="mm") -- see that file's
// _forward_scene_camera_color/_depth/_forward_engine_overlay_color, and
// camera_stream_node.cpp's fisheye cameras.
#ifndef RAMMP_UI_BRIDGE_STREAMING__STREAM_SENDER_HPP_
#define RAMMP_UI_BRIDGE_STREAMING__STREAM_SENDER_HPP_

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <map>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include <nlohmann/json.hpp>

#include "rammp_ui_bridge_streaming/rmss_protocol.hpp"

namespace rammp_ui_bridge_streaming
{

/// Optional per-frame stream metadata, mirrors send_image/send_depth_uint16's
/// keyword args in sender.py.
struct StreamMeta
{
  std::optional<std::string> group;
  std::optional<std::string> role;
  std::optional<std::string> stream_id;
  std::optional<std::string> name;

  /// Camera intrinsics (§7) -- fx/fy/cx/cy, pulled from the matching
  /// sensor_msgs/CameraInfo.K (same four indices as the Python/Gen1
  /// prototype bridges: K[0], K[4], K[2], K[5]).
  ///
  /// distortion_model/d: the lens, for an image that is not a plain pinhole
  /// one -- the CameraInfo's own distortion_model and D, sent as
  /// "distortion_model"/"d" only when distortion_model is set. RammsUI reads
  /// them (RammsStreamCameraBridge's ReadLensFromMeta) and projects an
  /// "equidistant" camera (a fisheye: r = f * theta_d) through that model
  /// instead of a pinhole's r = f * tan(theta). Left empty for the scene
  /// camera, whose frames go out exactly as before.
  struct Intrinsics
  {
    double fx{0.0};
    double fy{0.0};
    double cx{0.0};
    double cy{0.0};
    std::string distortion_model;
    std::vector<double> d;
  };

  /// Camera extrinsics (§7) -- this camera's pose relative to some TF root
  /// frame, converted to UE's units/axis convention (centimeters/degrees,
  /// ROS->UE Y-axis flip already applied) -- see tf_to_ue_extrinsics() in
  /// camera_stream_node.cpp.
  struct Extrinsics
  {
    double x{0.0};
    double y{0.0};
    double z{0.0};
    double roll{0.0};
    double pitch{0.0};
    double yaw{0.0};
    std::string space{"relative"};
  };

  std::optional<Intrinsics> intrinsics;
  std::optional<Extrinsics> transform;
};

/// Writes meta's fields into a frame's JSON metadata (group, role, stream_id,
/// name, intrinsics, transform/transform_space), the keys sender.py's
/// send_image/send_depth_uint16 write -- exposed so the metadata the
/// fisheyes go out with can be unit tested.
void apply_stream_meta(nlohmann::json & j, const StreamMeta & meta);

/// The frames waiting to be sent, kept per channel so that no stream can push
/// another's out. Each channel holds at most `per_channel` frames (when full,
/// its own oldest is dropped -- the newest frame always wins), and channels
/// take turns: pop() takes the oldest frame of the channel that has waited
/// longest, and a channel with frames left goes to the back of the line.
///
/// sender.py keeps one queue for every channel and drops the oldest frame of
/// any; with the six fisheyes on the same connection, a burst of them could
/// evict the scene camera's only queued frame, every time. Not thread-safe:
/// StreamSender guards it with its queue mutex.
class FairFrameQueue
{
public:
  explicit FairFrameQueue(std::size_t per_channel = 1);

  /// Queues msg on its header's channel. Returns true when a frame of that
  /// same channel was dropped to make room.
  bool push(StreamMessage msg);
  std::optional<StreamMessage> pop();
  [[nodiscard]] bool empty() const {return turns_.empty();}
  [[nodiscard]] std::size_t size() const;
  void clear();

private:
  std::size_t per_channel_;
  std::map<uint16_t, std::deque<StreamMessage>> frames_;
  std::deque<uint16_t> turns_;  // the channels with frames, each once, in turn order
};

class StreamSender
{
public:
  /// frames_per_channel: how many frames of one channel may wait to be sent
  /// before that channel's oldest is dropped (newest frame always wins); the
  /// channels take turns -- see FairFrameQueue. Unlike sender.py's single
  /// four-frame queue, one stream's frames never evict another's.
  explicit StreamSender(std::string host, uint16_t port, std::size_t frames_per_channel = 1);
  ~StreamSender();

  StreamSender(const StreamSender &) = delete;
  StreamSender & operator=(const StreamSender &) = delete;

  /// Throws std::system_error on failure, same as Python's connect().
  void connect(int timeout_sec = 5);
  void disconnect();
  [[nodiscard]] bool is_connected() const;

  /// Raw image frame, message_type = IMAGE_DATA. fmt is the image's
  /// pixel-format string (e.g. ROS encoding, or "bgra8").
  void send_image(
    uint16_t channel, const uint8_t * data, std::size_t data_len, uint32_t width,
    uint32_t height, const std::string & fmt, const StreamMeta & meta = {});

  /// A JPEG or PNG image sent as it is, message_type = IMAGE_DATA with the
  /// codec's compression flag and fmt "jpeg"/"png" -- what sender.py's
  /// send_image(compression=...) sends. width/height are the image's own size.
  /// RammsStreaming's sink decodes it (off UE's game thread) into the same BGRA8
  /// texture a raw frame makes; an older sink drops it as an unknown format.
  void send_compressed_image(
    uint16_t channel, const uint8_t * data, std::size_t data_len, uint32_t width,
    uint32_t height, Compression codec, const StreamMeta & meta = {});

  /// uint16 depth frame (native camera mm, no conversion), message_type =
  /// FRAME_DEPTH, fmt="16uc1", unit="mm" -- mirrors send_depth_uint16.
  void send_depth_uint16(
    uint16_t channel, const uint8_t * data, std::size_t data_len, uint32_t width,
    uint32_t height, const StreamMeta & meta = {});

private:
  void send_worker();
  void enqueue(StreamMessage msg);
  uint32_t next_seq(uint16_t channel);

  std::string host_;
  uint16_t port_;

  mutable std::mutex sock_mutex_;
  int sock_fd_{-1};

  std::mutex seq_mutex_;
  std::map<uint16_t, uint32_t> seq_by_channel_;

  std::mutex queue_mutex_;
  std::condition_variable queue_cv_;
  FairFrameQueue queue_;
  std::atomic<bool> shutdown_{true};
  std::thread worker_;
};

}  // namespace rammp_ui_bridge_streaming

#endif  // RAMMP_UI_BRIDGE_STREAMING__STREAM_SENDER_HPP_
