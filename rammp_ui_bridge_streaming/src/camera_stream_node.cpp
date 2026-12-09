// camera_stream_node: C++ RMSS camera-streaming node, an independent
// replacement for rammp_ui_bridge's ui_bridge_node's own Python-side
// forwarding of the scene camera base layer and the engine-overlay layer
// (docs/NODE_INTERFACE.md §5.2.A). See that package's README/ENGINE_* docs
// for the full channel/stream_id contract this mirrors byte-for-byte.
//
// This node is its own independent arbitration *server* for the overlay
// camera -- it does NOT depend on ui_bridge_node at all: it subscribes
// directly to the raw engine_overlay_topic (rammp_ui_bridge_interfaces/
// EngineOverlayImage, token included) and hosts its own
// rammp_common_interfaces ~/acquire_control / ~/release_control services,
// exactly the same contract mock_arm_driver/mock_base_driver/ui_bridge_node
// already use for their own arbitrated resources. The Orchestrator pushes
// the same per-execution session token here as it pushes to ui_bridge_node's
// ui_control, so both nodes validate the identical token independently and
// in parallel -- this node has no dependency on ui_bridge_node's own
// ui_control grant or any validated/republished topic. Run ui_bridge_node
// with use_python_camera_streaming:=false alongside this node so neither
// forwards a frame to UE twice (that flag also stops ui_bridge_node from
// subscribing to any camera topic at all -- see its own docstring).
//
// It also forwards the chair's fisheye cameras (fisheye_cameras, default the
// six GMSL fisheyes), each on its own channel from fisheye_channel_base
// (camera/<name>/color), with its lens -- the CameraInfo's equidistant model
// and D, which RammsUI projects through -- and its pose from TF. They publish
// JPEG (sensor_msgs/CompressedImage), sent as it is (fisheye_send_compressed,
// the default): about 110 KB a frame instead of 4 MB of BGRA, which
// RammsStreaming's sink decodes off UE's game thread. With it false -- for a
// RammsUI whose sink cannot decode JPEG -- each camera's thread decodes its
// newest frame to BGRA8 here instead; see FisheyeCamera below.
//
// And the wrist camera's RGB-D (forward_wrist_camera, default true), the same
// way as the scene camera's but on channels of its own
// (wrist_camera_color_channel / wrist_camera_depth_channel, default 3 and 4) as
// camera/wrist/color and camera/wrist/depth in group camera/wrist, so RammsUI
// shows both cameras in 3D at once. The wrist camera moves with the arm, so
// its pose is looked up from TF at each frame's own stamp; see RgbdCamera.
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <random>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/header.hpp>
#include <tf2/exceptions.h>
#include <tf2/time.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <rammp_common_interfaces/srv/acquire_control.hpp>
#include <rammp_common_interfaces/srv/release_control.hpp>
#include <rammp_ui_bridge_interfaces/msg/engine_overlay_image.hpp>

#include "rammp_ui_bridge_streaming/camera_frames.hpp"
#include "rammp_ui_bridge_streaming/stream_sender.hpp"

namespace rammp_ui_bridge_streaming
{

namespace
{
// Same fixed RMSS channel numbers/stream_ids as ui_bridge_node.py -- see
// that file's _SCENE_COLOR_CHANNEL/_SCENE_DEPTH_CHANNEL/_OVERLAY_COLOR_CHANNEL.
constexpr uint16_t kSceneColorChannel = 0;
constexpr uint16_t kSceneDepthChannel = 1;
constexpr uint16_t kOverlayColorChannel = 2;

const char kSceneColorStreamId[] = "camera/scene/color";
const char kSceneDepthStreamId[] = "camera/scene/depth";
const char kOverlayColorStreamId[] = "engine/overlay";
const char kSceneGroup[] = "camera/scene";
const char kOverlayGroup[] = "overlay";

// The wrist camera (the OAK on the arm's sensor puck): its own channels, so its
// frames never replace the scene camera's in the sender's per-channel queue.
// Clear of the scene camera's and the overlay's (0-2) and of the fisheyes' (10+).
constexpr int kDefaultWristColorChannel = 3;
constexpr int kDefaultWristDepthChannel = 4;
const char kWristColorStreamId[] = "camera/wrist/color";
const char kWristDepthStreamId[] = "camera/wrist/depth";
const char kWristGroup[] = "camera/wrist";

// The chair's six GMSL fisheyes (rammp-deployments' sheppy-manifest.yaml):
// /<name>/image_raw/compressed and /<name>/camera_info, frames <name> and
// <name>_optical_frame. Each goes out on its own channel, from
// fisheye_channel_base in this order, as camera/<name>/color in group
// camera/<name> -- the ids ramms-tools' bag player gives the same cameras.
const std::vector<std::string> kDefaultFisheyeCameras{
  "fisheye_front_left", "fisheye_front_right", "fisheye_side_left",
  "fisheye_side_right", "fisheye_rear_left", "fisheye_rear_right"};
constexpr int kDefaultFisheyeChannelBase = 10;

using TokenArray = std::array<uint8_t, 16>;
const TokenArray kZeroToken{};

bool is_uint16_depth_encoding(const std::string & encoding)
{
  return encoding == "16UC1" || encoding == "mono16";
}

// TransformStamped -> UE-space extrinsics: meters->centimeters, Y position
// negated, pitch/yaw negated (UE's Y axis is flipped vs ROS; roll is NOT
// negated) -- same sign convention as ui_bridge_node.py's
// _tf_to_ue_extrinsics / the Gen1 prototype bridge's _tf_to_ue_extrinsics,
// via camera_frames' pose_to_ue_extrinsics (the Z-Y-X Euler extraction it
// uses must stay numerically identical to the Python side's). `optical`: the
// transform is an optical frame's (an image's own frame_id), turned to the
// body frame UE's cameras face along first.
StreamMeta::Extrinsics tf_to_ue_extrinsics(
  const geometry_msgs::msg::TransformStamped & transform, bool optical = false)
{
  const auto & t = transform.transform.translation;
  const auto & q = transform.transform.rotation;
  return pose_to_ue_extrinsics(t.x, t.y, t.z, Quat{q.x, q.y, q.z, q.w}, optical);
}

// The scene camera's intrinsics: K's four values, no lens -- its frames go
// out exactly as before the fisheyes.
StreamMeta::Intrinsics pinhole_intrinsics(double fx, double fy, double cx, double cy)
{
  StreamMeta::Intrinsics intrinsics;
  intrinsics.fx = fx;
  intrinsics.fy = fy;
  intrinsics.cx = cx;
  intrinsics.cy = cy;
  return intrinsics;
}

// Synthetic placeholder intrinsics (§7 fallback) -- a simple pinhole model
// assuming square pixels and the given horizontal FOV, principal point at
// the image center. Only ever used when no real CameraInfo has arrived
// yet; clearly logged as "FAKE" wherever reported (see on_rgbd_depth) so
// it's never mistaken for an actual calibration.
StreamMeta::Intrinsics fake_intrinsics(uint32_t width, uint32_t height, double hfov_deg)
{
  const double hfov_rad = hfov_deg * M_PI / 180.0;
  const double fx = static_cast<double>(width) / (2.0 * std::tan(hfov_rad / 2.0));
  StreamMeta::Intrinsics intrinsics;
  intrinsics.fx = fx;
  intrinsics.fy = fx;  // square pixels assumption
  intrinsics.cx = static_cast<double>(width) / 2.0;
  intrinsics.cy = static_cast<double>(height) / 2.0;
  return intrinsics;
}

// Synthetic placeholder extrinsics (§7 fallback) -- identity pose (camera
// coincident with tf_base_frame_), used only when no real TF transform has
// ever resolved. Same "clearly logged as FAKE" caveat as fake_intrinsics().
StreamMeta::Extrinsics fake_extrinsics()
{
  StreamMeta::Extrinsics extrinsics;
  extrinsics.x = 0.0;
  extrinsics.y = 0.0;
  extrinsics.z = 100.0;
  extrinsics.roll = 0.0;
  extrinsics.pitch = 0.0;
  extrinsics.yaw = 0.0;
  extrinsics.space = "relative";
  return extrinsics;
}

TokenArray mint_token()
{
  // Not cryptographic-grade, just needs to be unguessable enough to tell
  // a stale publisher apart from the current grant -- same expectation as
  // os.urandom(16) on the Python side (ui_bridge_node.py's
  // _on_ui_acquire_control, resource_driver_node.py's TwistResourceDriverNode).
  static thread_local std::random_device rd;
  static thread_local std::mt19937 gen(rd());
  std::uniform_int_distribution<int> dist(0, 255);
  TokenArray token{};
  for (auto & byte : token) {
    byte = static_cast<uint8_t>(dist(gen));
  }
  return token;
}

TokenArray to_array(const std::array<uint8_t, 16> & src)
{
  return src;
}

std::string token_hex_prefix(const TokenArray & token, size_t n = 4)
{
  static const char * kHex = "0123456789abcdef";
  std::string out;
  for (size_t i = 0; i < n && i < token.size(); ++i) {
    out.push_back(kHex[(token[i] >> 4) & 0xF]);
    out.push_back(kHex[token[i] & 0xF]);
  }
  return out;
}

}  // namespace

class CameraStreamNode : public rclcpp::Node
{
public:
  CameraStreamNode()
  : Node("camera_stream_node")
  {
    this->declare_parameter<std::string>("ue_host", "127.0.0.1");
    this->declare_parameter<int>("ue_stream_port", 30030);
    this->declare_parameter<double>("ue_stream_reconnect_period", 3.0);
    this->declare_parameter<std::string>(
      "scene_camera_color_topic", "/scene_camera/color/image_raw");
    this->declare_parameter<std::string>(
      "scene_camera_color_camera_info_topic", "/scene_camera/color/camera_info");
    this->declare_parameter<std::string>(
      "scene_camera_depth_topic", "/scene_camera/depth/image_rect_raw");
    this->declare_parameter<std::string>(
      "scene_camera_depth_camera_info_topic", "/scene_camera/depth/camera_info");
    this->declare_parameter<std::string>("tf_base_frame", "base_link");
    this->declare_parameter<std::string>("scene_camera_tf_frame", "scene_camera");
    // Fallback intrinsics/extrinsics (§7) -- when no real CameraInfo/TF has
    // resolved yet (e.g. a mock/test publisher with no calibration or TF
    // tree), send clearly-synthetic placeholder values instead of omitting
    // the fields entirely, so UE always has *some* 3D-placement metadata to
    // test its reprojection path against. Shared by both the color and
    // depth frames (not depth-only despite the name, kept for launch-file
    // compatibility). Off by default is not an option here -- this is
    // purely a test/dev convenience; disable via
    // use_fake_depth_metadata_fallback:=false once real calibration/TF is
    // wired up, so stale fake data is never mistaken for a real reading.
    this->declare_parameter<bool>("use_fake_depth_metadata_fallback", true);
    this->declare_parameter<double>("fake_intrinsics_hfov_deg", 60.0);
    // Raw, direct subscription -- same shared topic every engine with its
    // own camera publishes to and the one ui_bridge_node also subscribes to
    // (when use_python_camera_streaming is True). This node runs its own
    // independent token check (see on_acquire_control/on_overlay below), not
    // ui_bridge_node's validated republish.
    this->declare_parameter<std::string>(
      "engine_overlay_topic", "/engine_overlay/image_raw");
    // Fisheye cameras -- see FisheyeCamera. Each name's topics are these
    // patterns with {name} replaced; an image topic ending in "compressed" is
    // a sensor_msgs/CompressedImage (JPEG/PNG), any other a raw
    // sensor_msgs/Image. Their frames are sent at most fisheye_max_fps a
    // second each (<= 0: every frame; the cameras run at 30). A compressed
    // frame is sent as it is when fisheye_send_compressed is true (RammsUI's
    // sink decodes it; needs ramms-streaming's JPEG support), else decoded
    // here and sent as BGRA8 scaled by fisheye_scale (1.0: as published,
    // 1280x800), as raw frames always are. A frame is only
    // sent once its CameraInfo has arrived: a fisheye's image without its
    // lens would be projected as a pinhole one, everywhere wrong but the
    // middle.
    this->declare_parameter<bool>("forward_fisheye_cameras", true);
    this->declare_parameter<std::vector<std::string>>("fisheye_cameras", kDefaultFisheyeCameras);
    this->declare_parameter<std::string>("fisheye_image_topic", "/{name}/image_raw/compressed");
    this->declare_parameter<std::string>("fisheye_camera_info_topic", "/{name}/camera_info");
    this->declare_parameter<double>("fisheye_max_fps", 10.0);
    this->declare_parameter<double>("fisheye_scale", 1.0);
    this->declare_parameter<bool>("fisheye_send_compressed", true);
    this->declare_parameter<int>("fisheye_channel_base", kDefaultFisheyeChannelBase);
    // The wrist camera's RGB-D -- see RgbdCamera. Its pose is that of the frame
    // its images are stamped in (an optical frame, the depth registered to the
    // colour) unless wrist_camera_tf_frame names a body frame to use instead,
    // as scene_camera_tf_frame does for the scene camera; either is looked up
    // at the frame's own stamp, since the camera moves with the arm.
    this->declare_parameter<bool>("forward_wrist_camera", true);
    this->declare_parameter<std::string>(
      "wrist_camera_color_topic", "/wrist_camera/color/image_raw");
    this->declare_parameter<std::string>(
      "wrist_camera_color_camera_info_topic", "/wrist_camera/color/camera_info");
    this->declare_parameter<std::string>(
      "wrist_camera_depth_topic", "/wrist_camera/depth/image_rect_raw");
    this->declare_parameter<std::string>(
      "wrist_camera_depth_camera_info_topic", "/wrist_camera/depth/camera_info");
    this->declare_parameter<std::string>("wrist_camera_tf_frame", "");
    this->declare_parameter<int>("wrist_camera_color_channel", kDefaultWristColorChannel);
    this->declare_parameter<int>("wrist_camera_depth_channel", kDefaultWristDepthChannel);

    const auto ue_host = this->get_parameter("ue_host").as_string();
    const auto ue_stream_port =
      static_cast<uint16_t>(this->get_parameter("ue_stream_port").as_int());
    reconnect_period_ = std::chrono::duration<double>(
      this->get_parameter("ue_stream_reconnect_period").as_double());

    sender_ = std::make_unique<StreamSender>(ue_host, ue_stream_port);

    tf_base_frame_ = this->get_parameter("tf_base_frame").as_string();
    use_fake_depth_metadata_fallback_ =
      this->get_parameter("use_fake_depth_metadata_fallback").as_bool();
    fake_intrinsics_hfov_deg_ = this->get_parameter("fake_intrinsics_hfov_deg").as_double();
    // Zero-ROS-node-argument constructor: creates its own internal node +
    // dedicated executor thread, independent of this node's own
    // single-threaded rclcpp::spin() in main().
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    auto qos = rclcpp::QoS(rclcpp::SensorDataQoS());

    // The scene camera: exactly as before the wrist camera -- channels 0/1, the
    // pose of scene_camera_tf_frame (a body frame), the latest one, waited for
    // up to a second.
    scene_ = std::make_unique<RgbdCamera>();
    scene_->name = "scene";
    scene_->display_name = "Scene camera";
    scene_->group = kSceneGroup;
    scene_->color_stream_id = kSceneColorStreamId;
    scene_->depth_stream_id = kSceneDepthStreamId;
    scene_->color_channel = kSceneColorChannel;
    scene_->depth_channel = kSceneDepthChannel;
    scene_->tf_frame = this->get_parameter("scene_camera_tf_frame").as_string();
    scene_->moving = false;
    create_rgbd_camera(
      *scene_, qos, this->get_parameter("scene_camera_color_topic").as_string(),
      this->get_parameter("scene_camera_color_camera_info_topic").as_string(),
      this->get_parameter("scene_camera_depth_topic").as_string(),
      this->get_parameter("scene_camera_depth_camera_info_topic").as_string());

    create_wrist_camera(qos);

    overlay_sub_ = this->create_subscription<rammp_ui_bridge_interfaces::msg::EngineOverlayImage>(
      this->get_parameter("engine_overlay_topic").as_string(), qos,
      [this](rammp_ui_bridge_interfaces::msg::EngineOverlayImage::ConstSharedPtr msg) {
        on_overlay(msg);
      });

    acquire_control_srv_ = this->create_service<rammp_common_interfaces::srv::AcquireControl>(
      "~/acquire_control",
      [this](
        const std::shared_ptr<rammp_common_interfaces::srv::AcquireControl::Request> request,
        std::shared_ptr<rammp_common_interfaces::srv::AcquireControl::Response> response) {
        on_acquire_control(request, response);
      });
    release_control_srv_ = this->create_service<rammp_common_interfaces::srv::ReleaseControl>(
      "~/release_control",
      [this](
        const std::shared_ptr<rammp_common_interfaces::srv::ReleaseControl::Request> request,
        std::shared_ptr<rammp_common_interfaces::srv::ReleaseControl::Response> response) {
        on_release_control(request, response);
      });

    create_fisheye_cameras(qos);

    reconnect_shutdown_ = false;
    reconnect_thread_ = std::thread(&CameraStreamNode::reconnect_loop, this);

    RCLCPP_INFO(
      this->get_logger(),
      "camera_stream_node ready; forwarding scene camera color='%s' depth='%s' "
      "engine overlay='%s' (own acquire_control/release_control arbitration) -> UE %s:%d",
      this->get_parameter("scene_camera_color_topic").as_string().c_str(),
      this->get_parameter("scene_camera_depth_topic").as_string().c_str(),
      this->get_parameter("engine_overlay_topic").as_string().c_str(),
      ue_host.c_str(), static_cast<int>(ue_stream_port));
  }

  ~CameraStreamNode() override
  {
    stop_fisheye_workers();
    reconnect_shutdown_ = true;
    if (reconnect_thread_.joinable()) {
      reconnect_thread_.join();
    }
  }

private:
  // --------------------------------------------------------------------
  // Overlay-camera arbitration server (NODE_INTERFACE.md §3.3.1): this
  // node's own ~/acquire_control / ~/release_control, the same contract
  // mock_arm_driver/mock_base_driver/ui_bridge_node's own ui_control use.
  // SEIZE semantics -- a new acquire_control call always succeeds and
  // immediately invalidates whatever token was previously granted, no
  // explicit release needed first (see resource_driver_node.py's
  // TwistResourceDriverNode, the Python reference for this pattern).
  // --------------------------------------------------------------------
  void on_acquire_control(
    const std::shared_ptr<rammp_common_interfaces::srv::AcquireControl::Request> & request,
    const std::shared_ptr<rammp_common_interfaces::srv::AcquireControl::Response> & response)
  {
    TokenArray granted_token;
    bool minted_fresh = false;
    uint64_t generation;
    {
      std::lock_guard<std::mutex> lock(control_mutex_);
      TokenArray requested_token = to_array(request->token);
      if (requested_token != kZeroToken) {
        // AcquireControl.srv's "pre-generated key" field -- the Orchestrator
        // shares one session token across every resource linked to an
        // execution rather than asking each to mint its own; honor it.
        token_ = requested_token;
      } else {
        token_ = mint_token();
        minted_fresh = true;
      }
      owner_id_ = request->owner_id;
      ++generation_;
      granted_token = token_;
      generation = generation_;
    }
    response->accepted = true;
    response->token = granted_token;
    response->generation = generation;
    response->message = "granted to '" + request->owner_id + "'";
    RCLCPP_INFO(
      this->get_logger(),
      "overlay control acquired by '%s' (%s token %s..., generation %lu)",
      request->owner_id.c_str(),
      minted_fresh ? "minted a new" : "using orchestrator-supplied",
      token_hex_prefix(granted_token).c_str(),
      static_cast<unsigned long>(generation));
  }

  void on_release_control(
    const std::shared_ptr<rammp_common_interfaces::srv::ReleaseControl::Request> & request,
    const std::shared_ptr<rammp_common_interfaces::srv::ReleaseControl::Response> & response)
  {
    std::string released_owner;
    bool released = false;
    {
      std::lock_guard<std::mutex> lock(control_mutex_);
      if (to_array(request->token) == token_ && !owner_id_.empty()) {
        released_owner = owner_id_;
        owner_id_.clear();
        token_ = kZeroToken;
        released = true;
      } else {
        ++rejected_count_;
      }
    }
    response->released = released;
    response->message = released ? "" : "token mismatch or already released";
    if (released) {
      RCLCPP_INFO(this->get_logger(), "overlay control released by '%s'", released_owner.c_str());
    }
  }

  // --------------------------------------------------------------------
  // RGB-D cameras: the scene camera and the wrist camera. Each forwards its
  // colour and its depth on two channels of its own, in group camera/<name>,
  // with the intrinsics of each image's own CameraInfo and the camera's pose
  // relative to tf_base_frame_ (§7), so RammsUI can reproject the pixels into
  // the chair's world -- and, both being sent, show both in 3D at once.
  //
  // The pose: of tf_frame (a body frame, as scene_camera_tf_frame is), or with
  // tf_frame empty of the frame each image is stamped in (its header.frame_id,
  // an optical frame, turned to the body frame UE's cameras face along). A
  // camera that does not move (the scene camera, on its mount) takes the
  // latest pose; a moving one (the wrist camera, on the arm) the pose at the
  // frame's own stamp, or the latest when TF has not caught up with the frame
  // yet, so a frame is never held back waiting for TF.
  // --------------------------------------------------------------------
  struct RgbdCamera
  {
    std::string name;           // "scene", "wrist": the logs' name for it
    std::string display_name;   // "Scene camera": the name RammsUI shows
    std::string group;
    std::string color_stream_id;
    std::string depth_stream_id;
    uint16_t color_channel{0};
    uint16_t depth_channel{1};
    std::string tf_frame;       // empty: each image's own (optical) frame_id
    bool moving{false};

    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr color_sub;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr depth_sub;
    rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr color_info_sub;
    rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr depth_info_sub;

    std::mutex info_mutex;
    sensor_msgs::msg::CameraInfo::ConstSharedPtr color_info;
    sensor_msgs::msg::CameraInfo::ConstSharedPtr depth_info;

    std::mutex extrinsics_mutex;
    std::optional<StreamMeta::Extrinsics> last_extrinsics;

    // Per-stream frame counters, logged (first frame + every 100th) so a
    // frame's exact outgoing header/metadata can be checked against what UE
    // actually receives when diagnosing a "connected but UE renders nothing"
    // report.
    std::atomic<uint64_t> color_frames{0};
    std::atomic<uint64_t> depth_frames{0};
  };

  void create_rgbd_camera(
    RgbdCamera & cam, const rclcpp::QoS & qos, const std::string & color_topic,
    const std::string & color_info_topic, const std::string & depth_topic,
    const std::string & depth_info_topic)
  {
    RgbdCamera * raw_cam = &cam;
    cam.color_sub = this->create_subscription<sensor_msgs::msg::Image>(
      color_topic, qos,
      [this, raw_cam](sensor_msgs::msg::Image::ConstSharedPtr msg) {on_rgbd_color(*raw_cam, msg);});
    cam.depth_sub = this->create_subscription<sensor_msgs::msg::Image>(
      depth_topic, qos,
      [this, raw_cam](sensor_msgs::msg::Image::ConstSharedPtr msg) {on_rgbd_depth(*raw_cam, msg);});
    cam.depth_info_sub = this->create_subscription<sensor_msgs::msg::CameraInfo>(
      depth_info_topic, qos,
      [raw_cam](sensor_msgs::msg::CameraInfo::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> lock(raw_cam->info_mutex);
        raw_cam->depth_info = msg;
      });
    cam.color_info_sub = this->create_subscription<sensor_msgs::msg::CameraInfo>(
      color_info_topic, qos,
      [raw_cam](sensor_msgs::msg::CameraInfo::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> lock(raw_cam->info_mutex);
        raw_cam->color_info = msg;
      });
  }

  void create_wrist_camera(const rclcpp::QoS & qos)
  {
    if (!this->get_parameter("forward_wrist_camera").as_bool()) {
      RCLCPP_INFO(this->get_logger(), "wrist camera: not forwarded (forward_wrist_camera is false)");
      return;
    }
    const int64_t color_channel = this->get_parameter("wrist_camera_color_channel").as_int();
    const int64_t depth_channel = this->get_parameter("wrist_camera_depth_channel").as_int();
    const auto clash = rgbd_channel_problem(
      color_channel, depth_channel, kOverlayColorChannel + 1);
    if (!clash.empty()) {
      RCLCPP_ERROR(
        this->get_logger(), "wrist camera: %s; the wrist camera is not forwarded", clash.c_str());
      return;
    }
    wrist_ = std::make_unique<RgbdCamera>();
    wrist_->name = "wrist";
    wrist_->display_name = "Wrist camera";
    wrist_->group = kWristGroup;
    wrist_->color_stream_id = kWristColorStreamId;
    wrist_->depth_stream_id = kWristDepthStreamId;
    wrist_->color_channel = static_cast<uint16_t>(color_channel);
    wrist_->depth_channel = static_cast<uint16_t>(depth_channel);
    wrist_->tf_frame = this->get_parameter("wrist_camera_tf_frame").as_string();
    wrist_->moving = true;
    const auto color_topic = this->get_parameter("wrist_camera_color_topic").as_string();
    const auto depth_topic = this->get_parameter("wrist_camera_depth_topic").as_string();
    create_rgbd_camera(
      *wrist_, qos, color_topic,
      this->get_parameter("wrist_camera_color_camera_info_topic").as_string(), depth_topic,
      this->get_parameter("wrist_camera_depth_camera_info_topic").as_string());
    RCLCPP_INFO(
      this->get_logger(),
      "wrist camera: color='%s' -> channel %u '%s', depth='%s' -> channel %u '%s', pose of %s "
      "at each frame's stamp",
      color_topic.c_str(), wrist_->color_channel, wrist_->color_stream_id.c_str(),
      depth_topic.c_str(), wrist_->depth_channel, wrist_->depth_stream_id.c_str(),
      wrist_->tf_frame.empty() ? "each image's frame_id" : ("'" + wrist_->tf_frame + "'").c_str());
  }

  void on_rgbd_color(RgbdCamera & cam, const sensor_msgs::msg::Image::ConstSharedPtr & msg)
  {
    // Same best-effort intrinsics/extrinsics attachment as on_rgbd_depth
    // (§7): the color frame's own CameraInfo (not the depth one) for
    // intrinsics, and the camera's TF pose for extrinsics, so UE can
    // reproject color pixels into world space too.
    std::optional<StreamMeta::Intrinsics> intrinsics;
    bool intrinsics_is_fake = false;
    {
      std::lock_guard<std::mutex> lock(cam.info_mutex);
      if (cam.color_info) {
        const auto & k = cam.color_info->k;
        intrinsics = pinhole_intrinsics(k[0], k[4], k[2], k[5]);
      }
    }
    std::optional<StreamMeta::Extrinsics> transform = lookup_rgbd_extrinsics(cam, msg->header);
    bool transform_is_fake = false;
    if (use_fake_depth_metadata_fallback_) {
      if (!intrinsics) {
        intrinsics = fake_intrinsics(msg->width, msg->height, fake_intrinsics_hfov_deg_);
        intrinsics_is_fake = true;
      }
      if (!transform) {
        transform = fake_extrinsics();
        transform_is_fake = true;
      }
    }

    const uint64_t frame_num = ++cam.color_frames;
    if (frame_num == 1 || frame_num % 100 == 0) {
      RCLCPP_INFO(
        this->get_logger(),
        "%s color frame #%lu: channel=%u stream_id='%s' group='%s' %ux%u fmt='%s' "
        "data_bytes=%zu intrinsics=%s transform=%s connected=%s",
        cam.name.c_str(), static_cast<unsigned long>(frame_num), cam.color_channel,
        cam.color_stream_id.c_str(), cam.group.c_str(), msg->width, msg->height,
        msg->encoding.c_str(), msg->data.size(),
        intrinsics ? (intrinsics_is_fake ? "FAKE" : "present") : "MISSING",
        transform ? (transform_is_fake ? "FAKE" : "present") : "MISSING",
        sender_->is_connected() ? "true" : "false");
      log_metadata(intrinsics, transform);
    }
    if (!sender_->is_connected()) {
      return;
    }

    StreamMeta meta;
    meta.group = cam.group;
    meta.role = "color";
    meta.stream_id = cam.color_stream_id;
    meta.name = cam.display_name;
    meta.intrinsics = intrinsics;
    meta.transform = transform;
    try {
      sender_->send_image(
        cam.color_channel, msg->data.data(), msg->data.size(), msg->width, msg->height,
        msg->encoding, meta);
    } catch (const std::exception & exc) {
      RCLCPP_WARN(
        this->get_logger(), "failed to forward %s camera color frame to UE: %s", cam.name.c_str(),
        exc.what());
    }
  }

  void on_rgbd_depth(RgbdCamera & cam, const sensor_msgs::msg::Image::ConstSharedPtr & msg)
  {
    // §7: attach this depth frame's own intrinsics (from its CameraInfo)
    // and the camera's extrinsics (TF pose relative to tf_base_frame_)
    // so UE can reproject depth pixels into world space. Both are
    // best-effort -- a frame is still forwarded (bare depth, no 3D
    // placement) if either hasn't resolved yet.
    std::optional<StreamMeta::Intrinsics> intrinsics;
    bool intrinsics_is_fake = false;
    {
      std::lock_guard<std::mutex> lock(cam.info_mutex);
      if (cam.depth_info) {
        const auto & k = cam.depth_info->k;
        intrinsics = pinhole_intrinsics(k[0], k[4], k[2], k[5]);
      }
    }
    std::optional<StreamMeta::Extrinsics> transform = lookup_rgbd_extrinsics(cam, msg->header);
    bool transform_is_fake = false;
    if (use_fake_depth_metadata_fallback_) {
      if (!intrinsics) {
        intrinsics = fake_intrinsics(msg->width, msg->height, fake_intrinsics_hfov_deg_);
        intrinsics_is_fake = true;
      }
      if (!transform) {
        transform = fake_extrinsics();
        transform_is_fake = true;
      }
    }

    const uint64_t frame_num = ++cam.depth_frames;
    if (frame_num == 1 || frame_num % 100 == 0) {
      RCLCPP_INFO(
        this->get_logger(),
        "%s depth frame #%lu: channel=%u stream_id='%s' group='%s' %ux%u encoding='%s' "
        "data_bytes=%zu intrinsics=%s transform=%s connected=%s",
        cam.name.c_str(), static_cast<unsigned long>(frame_num), cam.depth_channel,
        cam.depth_stream_id.c_str(), cam.group.c_str(), msg->width, msg->height,
        msg->encoding.c_str(), msg->data.size(),
        intrinsics ? (intrinsics_is_fake ? "FAKE" : "present") : "MISSING",
        transform ? (transform_is_fake ? "FAKE" : "present") : "MISSING",
        sender_->is_connected() ? "true" : "false");
      log_metadata(intrinsics, transform);
    }

    if (!sender_->is_connected()) {
      return;
    }

    StreamMeta meta;
    meta.group = cam.group;
    meta.role = "depth";
    meta.stream_id = cam.depth_stream_id;
    meta.name = cam.display_name + " depth";
    meta.intrinsics = intrinsics;
    meta.transform = transform;
    try {
      if (is_uint16_depth_encoding(msg->encoding)) {
        sender_->send_depth_uint16(
          cam.depth_channel, msg->data.data(), msg->data.size(), msg->width, msg->height, meta);
      } else {
        // Non-uint16-mm encodings (e.g. 32FC1 metres): passthrough as
        // generic image data, same as ui_bridge_node.py's else branch.
        sender_->send_image(
          cam.depth_channel, msg->data.data(), msg->data.size(), msg->width, msg->height,
          msg->encoding, meta);
      }
    } catch (const std::exception & exc) {
      RCLCPP_WARN(
        this->get_logger(), "failed to forward %s camera depth frame to UE: %s", cam.name.c_str(),
        exc.what());
    }
  }

  void log_metadata(
    const std::optional<StreamMeta::Intrinsics> & intrinsics,
    const std::optional<StreamMeta::Extrinsics> & transform)
  {
    if (intrinsics) {
      RCLCPP_INFO(
        this->get_logger(), "  intrinsics: fx=%.3f fy=%.3f cx=%.3f cy=%.3f",
        intrinsics->fx, intrinsics->fy, intrinsics->cx, intrinsics->cy);
    }
    if (transform) {
      RCLCPP_INFO(
        this->get_logger(),
        "  transform (%s): x=%.3f y=%.3f z=%.3f roll=%.3f pitch=%.3f yaw=%.3f",
        transform->space.c_str(), transform->x, transform->y, transform->z,
        transform->roll, transform->pitch, transform->yaw);
    }
  }

  /// The camera's pose relative to tf_base_frame_, converted to the UE-metadata
  /// shape via tf_to_ue_extrinsics() -- see RgbdCamera for which frame and when.
  /// Returns the last successfully-resolved pose (or nullopt if there's never
  /// been one) rather than nullopt on a transient lookup failure -- e.g. the
  /// camera's static transform not having been broadcast yet right after
  /// startup -- same "keep stale rather than drop" convention the Gen1
  /// prototype bridge's own camera-extrinsics lookup used.
  std::optional<StreamMeta::Extrinsics> lookup_rgbd_extrinsics(
    RgbdCamera & cam, const std_msgs::msg::Header & header)
  {
    const bool optical = cam.tf_frame.empty();
    const std::string & frame = optical ? header.frame_id : cam.tf_frame;
    if (frame.empty()) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 5000,
        "%s camera: its images have no frame_id and no tf frame is set; sent without a new pose",
        cam.name.c_str());
      std::lock_guard<std::mutex> lock(cam.extrinsics_mutex);
      return cam.last_extrinsics;
    }
    try {
      geometry_msgs::msg::TransformStamped transform;
      if (cam.moving) {
        try {
          transform = tf_buffer_->lookupTransform(
            tf_base_frame_, frame, tf2_ros::fromMsg(header.stamp), tf2::durationFromSec(0.0));
        } catch (const tf2::ExtrapolationException &) {
          // The frame is newer (or older) than the TF buffer holds: the latest
          // pose, rather than holding the frame back for TF.
          transform = tf_buffer_->lookupTransform(
            tf_base_frame_, frame, tf2::TimePointZero, tf2::durationFromSec(0.0));
        }
      } else {
        transform = tf_buffer_->lookupTransform(
          tf_base_frame_, frame, tf2::TimePointZero, tf2::durationFromSec(1.0));
      }
      std::lock_guard<std::mutex> lock(cam.extrinsics_mutex);
      cam.last_extrinsics = tf_to_ue_extrinsics(transform, optical);
      return cam.last_extrinsics;
    } catch (const tf2::TransformException & exc) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 5000,
        "TF2 lookup failed for '%s' -> '%s': %s",
        tf_base_frame_.c_str(), frame.c_str(), exc.what());
      std::lock_guard<std::mutex> lock(cam.extrinsics_mutex);
      return cam.last_extrinsics;
    }
  }

  void on_overlay(
    const rammp_ui_bridge_interfaces::msg::EngineOverlayImage::ConstSharedPtr & msg)
  {
    bool granted;
    uint64_t rejected = 0;
    {
      std::lock_guard<std::mutex> lock(control_mutex_);
      granted = !owner_id_.empty() && to_array(msg->token) == token_;
      if (!granted) {
        rejected = ++rejected_count_;
      }
    }
    if (!granted) {
      if (rejected == 1 || rejected % 100 == 0) {
        RCLCPP_WARN(
          this->get_logger(),
          "engine overlay frame dropped: token doesn't match the current overlay "
          "control grant (rejected #%lu)",
          static_cast<unsigned long>(rejected));
      }
      return;
    }

    const auto & image = msg->image;
    const uint64_t frame_num = ++overlay_frame_count_;
    if (frame_num == 1 || frame_num % 100 == 0) {
      RCLCPP_INFO(
        this->get_logger(),
        "overlay frame #%lu: channel=%u stream_id='%s' group='%s' %ux%u fmt='%s' "
        "data_bytes=%zu connected=%s",
        static_cast<unsigned long>(frame_num), kOverlayColorChannel, kOverlayColorStreamId,
        kOverlayGroup, image.width, image.height, image.encoding.c_str(), image.data.size(),
        sender_->is_connected() ? "true" : "false");
    }
    if (!sender_->is_connected()) {
      return;
    }
    StreamMeta meta;
    meta.group = kOverlayGroup;
    meta.role = "color";
    meta.stream_id = kOverlayColorStreamId;
    meta.name = "Engine overlay camera";
    try {
      sender_->send_image(
        kOverlayColorChannel, image.data.data(), image.data.size(), image.width, image.height,
        image.encoding, meta);
    } catch (const std::exception & exc) {
      RCLCPP_WARN(
        this->get_logger(), "failed to forward engine overlay frame to UE: %s", exc.what());
    }
  }

  // --------------------------------------------------------------------
  // Fisheye cameras. Each has its own subscriptions and a worker thread: the
  // subscription callback (on the executor, alongside the scene camera and
  // the overlay) only keeps the newest frame that passes the camera's
  // fisheye_max_fps, and the worker decodes it to BGRA8, attaches the lens
  // and pose, and hands it to the sender. A frame that arrives while the
  // previous one is still waiting replaces it, so a slow decode drops frames
  // rather than falling behind. Decoding a 1280x800 JPEG takes a few ms; six
  // of them on the executor thread would hold up the scene camera.
  // --------------------------------------------------------------------
  struct FisheyeCamera
  {
    std::string name;
    std::string display_name;
    std::string stream_id;
    std::string group;
    uint16_t channel{0};
    std::string image_topic;
    std::string info_topic;
    bool compressed{true};

    rclcpp::Subscription<sensor_msgs::msg::CompressedImage>::SharedPtr compressed_sub;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr raw_sub;
    rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_sub;

    // Guarded by mutex: written by the subscription callbacks, taken by the worker.
    std::mutex mutex;
    std::condition_variable wake;
    FrameThrottle throttle;
    sensor_msgs::msg::CompressedImage::ConstSharedPtr pending_compressed;
    sensor_msgs::msg::Image::ConstSharedPtr pending_raw;
    sensor_msgs::msg::CameraInfo::ConstSharedPtr info;
    uint64_t replaced{0};  // frames dropped for a newer one before the worker took them

    // The worker's own.
    std::thread worker;
    std::optional<StreamMeta::Extrinsics> last_extrinsics;
    uint64_t sent{0};
    std::string last_problem;  // so each problem is logged once, not every frame
  };

  void create_fisheye_cameras(const rclcpp::QoS & qos)
  {
    if (!this->get_parameter("forward_fisheye_cameras").as_bool()) {
      RCLCPP_INFO(this->get_logger(), "fisheye cameras: not forwarded (forward_fisheye_cameras is false)");
      return;
    }
    fisheye_scale_ = this->get_parameter("fisheye_scale").as_double();
    if (!(fisheye_scale_ > 0.0) || !std::isfinite(fisheye_scale_)) {
      RCLCPP_WARN(
        this->get_logger(), "fisheye_scale %f is not a number greater than 0; using 1.0",
        fisheye_scale_);
      fisheye_scale_ = 1.0;
    }
    fisheye_send_compressed_ = this->get_parameter("fisheye_send_compressed").as_bool();
    const double max_fps = this->get_parameter("fisheye_max_fps").as_double();
    const auto image_pattern = this->get_parameter("fisheye_image_topic").as_string();
    const auto info_pattern = this->get_parameter("fisheye_camera_info_topic").as_string();
    const auto names = this->get_parameter("fisheye_cameras").as_string_array();
    const int64_t channel_base = this->get_parameter("fisheye_channel_base").as_int();

    std::vector<std::string> wanted;
    for (const auto & name : names) {
      if (!name.empty()) {
        wanted.push_back(name);
      }
    }
    if (channel_base < 0 || channel_base + static_cast<int64_t>(wanted.size()) > 65536) {
      RCLCPP_ERROR(
        this->get_logger(), "fisheye_channel_base %ld leaves no room for %zu channels; "
        "fisheye cameras are not forwarded", static_cast<long>(channel_base), wanted.size());
      return;
    }
    if (channel_base <= kOverlayColorChannel && !wanted.empty()) {
      // Frames wait per channel (FairFrameQueue), so a fisheye on channel 0-2
      // would replace the scene camera's or overlay's queued frames.
      RCLCPP_ERROR(
        this->get_logger(), "fisheye_channel_base %ld would put fisheyes on the scene camera's "
        "and overlay's channels (0-2); fisheye cameras are not forwarded",
        static_cast<long>(channel_base));
      return;
    }
    if (wrist_ && (channel_in_run(wrist_->color_channel, channel_base, wanted.size()) ||
      channel_in_run(wrist_->depth_channel, channel_base, wanted.size())))
    {
      // Same reason: a shared channel would make the two cameras replace each other's frames.
      RCLCPP_ERROR(
        this->get_logger(), "fisheye channels %ld-%ld take the wrist camera's (%u, %u); fisheye "
        "cameras are not forwarded", static_cast<long>(channel_base),
        static_cast<long>(channel_base + static_cast<int64_t>(wanted.size()) - 1),
        wrist_->color_channel, wrist_->depth_channel);
      return;
    }

    for (std::size_t i = 0; i < wanted.size(); ++i) {
      auto cam = std::make_unique<FisheyeCamera>();
      cam->name = wanted[i];
      cam->display_name = display_name_for(cam->name);
      cam->stream_id = "camera/" + cam->name + "/color";
      cam->group = "camera/" + cam->name;
      cam->channel = static_cast<uint16_t>(channel_base + static_cast<int64_t>(i));
      cam->image_topic = expand_camera_topic(image_pattern, cam->name);
      cam->info_topic = expand_camera_topic(info_pattern, cam->name);
      const std::string suffix = "compressed";
      cam->compressed = cam->image_topic.size() >= suffix.size() &&
        cam->image_topic.compare(
        cam->image_topic.size() - suffix.size(), suffix.size(), suffix) == 0;
      cam->throttle = FrameThrottle(max_fps);

      FisheyeCamera * raw_cam = cam.get();
      if (cam->compressed) {
        cam->compressed_sub = this->create_subscription<sensor_msgs::msg::CompressedImage>(
          cam->image_topic, qos,
          [this, raw_cam](sensor_msgs::msg::CompressedImage::ConstSharedPtr msg) {
            on_fisheye_frame(*raw_cam, std::move(msg), nullptr);
          });
      } else {
        cam->raw_sub = this->create_subscription<sensor_msgs::msg::Image>(
          cam->image_topic, qos,
          [this, raw_cam](sensor_msgs::msg::Image::ConstSharedPtr msg) {
            on_fisheye_frame(*raw_cam, nullptr, std::move(msg));
          });
      }
      cam->info_sub = this->create_subscription<sensor_msgs::msg::CameraInfo>(
        cam->info_topic, qos,
        [raw_cam](sensor_msgs::msg::CameraInfo::ConstSharedPtr msg) {
          std::lock_guard<std::mutex> lock(raw_cam->mutex);
          raw_cam->info = std::move(msg);
        });
      cam->worker = std::thread(&CameraStreamNode::fisheye_worker, this, raw_cam);

      RCLCPP_INFO(
        this->get_logger(), "fisheye %s: '%s' (%s) + '%s' -> channel %u stream_id='%s'",
        cam->name.c_str(), cam->image_topic.c_str(), cam->compressed ? "compressed" : "raw",
        cam->info_topic.c_str(), cam->channel, cam->stream_id.c_str());
      fisheyes_.push_back(std::move(cam));
    }
    if (!fisheyes_.empty()) {
      RCLCPP_INFO(
        this->get_logger(), "fisheye cameras: %zu, at most %.1f fps each (0 = every frame); %s",
        fisheyes_.size(), max_fps, fisheye_send_compressed_ ?
        "compressed frames sent as they are (RammsUI decodes them), raw ones as bgra8" :
        "decoded here, sent as bgra8");
      if (fisheye_send_compressed_ && fisheye_scale_ != 1.0) {
        RCLCPP_WARN(
          this->get_logger(), "fisheye_scale %.3f applies only to frames decoded here: compressed "
          "frames go out at their own size (fisheye_send_compressed is true)", fisheye_scale_);
      }
    }
  }

  void on_fisheye_frame(
    FisheyeCamera & cam, sensor_msgs::msg::CompressedImage::ConstSharedPtr compressed,
    sensor_msgs::msg::Image::ConstSharedPtr raw)
  {
    std::lock_guard<std::mutex> lock(cam.mutex);
    if (!cam.throttle.accept(FrameThrottle::Clock::now())) {
      return;
    }
    if (cam.pending_compressed || cam.pending_raw) {
      ++cam.replaced;
    }
    cam.pending_compressed = std::move(compressed);
    cam.pending_raw = std::move(raw);
    cam.wake.notify_one();
  }

  void fisheye_worker(FisheyeCamera * cam)
  {
    while (true) {
      sensor_msgs::msg::CompressedImage::ConstSharedPtr compressed;
      sensor_msgs::msg::Image::ConstSharedPtr raw;
      sensor_msgs::msg::CameraInfo::ConstSharedPtr info;
      uint64_t replaced = 0;
      {
        std::unique_lock<std::mutex> lock(cam->mutex);
        cam->wake.wait(
          lock, [this, cam] {
            return fisheye_shutdown_.load() || cam->pending_compressed || cam->pending_raw;
          });
        if (fisheye_shutdown_.load()) {
          return;
        }
        compressed = std::move(cam->pending_compressed);
        cam->pending_compressed.reset();
        raw = std::move(cam->pending_raw);
        cam->pending_raw.reset();
        info = cam->info;
        replaced = cam->replaced;
      }
      try {
        forward_fisheye(*cam, compressed, raw, info, replaced);
      } catch (const std::exception & exc) {
        fisheye_problem(*cam, std::string("failed to forward a frame: ") + exc.what());
      }
    }
  }

  /// Logs a camera's problem once (until a different one, or a sent frame).
  void fisheye_problem(FisheyeCamera & cam, const std::string & problem)
  {
    if (problem != cam.last_problem) {
      RCLCPP_WARN(this->get_logger(), "fisheye %s: %s", cam.name.c_str(), problem.c_str());
      cam.last_problem = problem;
    }
  }

  void forward_fisheye(
    FisheyeCamera & cam, const sensor_msgs::msg::CompressedImage::ConstSharedPtr & compressed,
    const sensor_msgs::msg::Image::ConstSharedPtr & raw,
    const sensor_msgs::msg::CameraInfo::ConstSharedPtr & info, uint64_t replaced)
  {
    if (!sender_->is_connected()) {
      return;  // nothing to decode for
    }
    if (!info) {
      fisheye_problem(
        cam, "no CameraInfo on '" + cam.info_topic + "' yet; its frames wait for it (without "
        "its lens RammsUI would project the fisheye as a pinhole)");
      return;
    }
    if (compressed && fisheye_send_compressed_) {
      forward_fisheye_compressed(cam, *compressed, *info, replaced);
      return;
    }
    const DecodeResult decoded = compressed ?
      decode_compressed_to_bgra(
      compressed->format, compressed->data.data(), compressed->data.size(), fisheye_scale_) :
      convert_raw_to_bgra(
      raw->encoding, raw->data.data(), raw->data.size(), raw->width, raw->height, raw->step,
      fisheye_scale_);
    if (!decoded.image) {
      fisheye_problem(cam, decoded.error + "; not sent");
      return;
    }
    const BgraImage & image = *decoded.image;

    std::array<double, 9> k{};
    std::copy(info->k.begin(), info->k.end(), k.begin());
    const auto intrinsics = scaled_intrinsics(
      k, info->d, info->distortion_model, info->width, info->height, image.width, image.height);
    if (!intrinsics) {
      fisheye_problem(
        cam, "its CameraInfo (" + std::to_string(info->width) + "x" +
        std::to_string(info->height) + ", fx " + std::to_string(info->k[0]) +
        ") does not describe its " + std::to_string(image.width) + "x" +
        std::to_string(image.height) + " frames; not sent");
      return;
    }

    const auto & header = compressed ? compressed->header : raw->header;
    const StreamMeta meta = fisheye_meta(cam, header, *intrinsics);
    sender_->send_image(
      cam.channel, image.data.data(), image.data.size(), image.width, image.height, "bgra8", meta);
    fisheye_sent(cam, "bgra8", image.width, image.height, *intrinsics, replaced);
  }

  /// A compressed frame sent as it is: its size read from its own header bytes
  /// (no decode), the intrinsics checked against and scaled to that size.
  void forward_fisheye_compressed(
    FisheyeCamera & cam, const sensor_msgs::msg::CompressedImage & frame,
    const sensor_msgs::msg::CameraInfo & info, uint64_t replaced)
  {
    const auto image = read_compressed_image_info(frame.data.data(), frame.data.size());
    if (!image) {
      fisheye_problem(cam, "a '" + frame.format + "' frame that is not a JPEG or PNG image; not sent");
      return;
    }
    std::array<double, 9> k{};
    std::copy(info.k.begin(), info.k.end(), k.begin());
    const auto intrinsics = scaled_intrinsics(
      k, info.d, info.distortion_model, info.width, info.height, image->width, image->height);
    if (!intrinsics) {
      fisheye_problem(
        cam, "its CameraInfo (" + std::to_string(info.width) + "x" + std::to_string(info.height) +
        ", fx " + std::to_string(info.k[0]) + ") does not describe its " +
        std::to_string(image->width) + "x" + std::to_string(image->height) + " frames; not sent");
      return;
    }
    const StreamMeta meta = fisheye_meta(cam, frame.header, *intrinsics);
    sender_->send_compressed_image(
      cam.channel, frame.data.data(), frame.data.size(), image->width, image->height, image->codec,
      meta);
    fisheye_sent(
      cam, image->codec == Compression::kPng ? "png" : "jpeg", image->width, image->height,
      *intrinsics, replaced);
  }

  /// The frame's metadata: ids, the lens, and the pose of the frame it is
  /// stamped in -- an optical one (REP 103), turned to the body frame. TF is
  /// not waited for: the mounts are static, and a frame with none goes out
  /// without a pose rather than holding up the camera.
  StreamMeta fisheye_meta(
    FisheyeCamera & cam, const std_msgs::msg::Header & header,
    const StreamMeta::Intrinsics & intrinsics)
  {
    const std::string frame = header.frame_id.empty() ? cam.name + "_optical_frame" : header.frame_id;
    try {
      const auto transform = tf_buffer_->lookupTransform(
        tf_base_frame_, frame, tf2::TimePointZero, tf2::durationFromSec(0.0));
      cam.last_extrinsics = tf_to_ue_extrinsics(transform, true);
    } catch (const tf2::TransformException & exc) {
      if (!cam.last_extrinsics) {
        fisheye_problem(
          cam, "no pose for '" + frame + "' in '" + tf_base_frame_ + "' (" + exc.what() +
          "); sent without one, so RammsUI does not project it");
      }
    }
    StreamMeta meta;
    meta.group = cam.group;
    meta.role = "color";
    meta.stream_id = cam.stream_id;
    meta.name = cam.display_name;
    meta.intrinsics = intrinsics;
    meta.transform = cam.last_extrinsics;
    return meta;
  }

  void fisheye_sent(
    FisheyeCamera & cam, const char * fmt, uint32_t width, uint32_t height,
    const StreamMeta::Intrinsics & intrinsics, uint64_t replaced)
  {
    ++cam.sent;
    if (cam.last_extrinsics) {
      cam.last_problem.clear();
    }
    if (cam.sent == 1 || cam.sent % 300 == 0) {
      RCLCPP_INFO(
        this->get_logger(),
        "fisheye %s frame #%lu: channel=%u stream_id='%s' %ux%u %s lens=%s "
        "fx=%.2f fy=%.2f cx=%.2f cy=%.2f pose=%s (replaced before sending: %lu)",
        cam.name.c_str(), static_cast<unsigned long>(cam.sent), cam.channel,
        cam.stream_id.c_str(), width, height, fmt,
        intrinsics.distortion_model.empty() ? "pinhole" : intrinsics.distortion_model.c_str(),
        intrinsics.fx, intrinsics.fy, intrinsics.cx, intrinsics.cy,
        cam.last_extrinsics ? "present" : "MISSING", static_cast<unsigned long>(replaced));
      if (cam.last_extrinsics) {
        const auto & t = *cam.last_extrinsics;
        RCLCPP_INFO(
          this->get_logger(),
          "  transform (%s): x=%.3f y=%.3f z=%.3f roll=%.3f pitch=%.3f yaw=%.3f",
          t.space.c_str(), t.x, t.y, t.z, t.roll, t.pitch, t.yaw);
      }
    }
  }

  void stop_fisheye_workers()
  {
    fisheye_shutdown_ = true;
    for (auto & cam : fisheyes_) {
      {
        // Taken so a worker between checking the flag and waiting cannot miss the wake-up.
        std::lock_guard<std::mutex> lock(cam->mutex);
      }
      cam->wake.notify_all();
    }
    for (auto & cam : fisheyes_) {
      if (cam->worker.joinable()) {
        cam->worker.join();
      }
    }
  }

  void reconnect_loop()
  {
    while (!reconnect_shutdown_.load()) {
      if (!sender_->is_connected()) {
        try {
          sender_->connect();
          RCLCPP_INFO(this->get_logger(), "connected to UE streaming server");
        } catch (const std::exception & exc) {
          RCLCPP_DEBUG(
            this->get_logger(), "UE streaming server connect failed: %s", exc.what());
        }
      }
      // Wake up promptly on shutdown instead of sleeping the full period.
      auto deadline = std::chrono::steady_clock::now() +
        std::chrono::duration_cast<std::chrono::steady_clock::duration>(reconnect_period_);
      while (!reconnect_shutdown_.load() && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
      }
    }
  }

  std::unique_ptr<StreamSender> sender_;
  std::chrono::duration<double> reconnect_period_{3.0};
  std::atomic<bool> reconnect_shutdown_{true};
  std::thread reconnect_thread_;

  // The RGB-D cameras (RgbdCamera); wrist_ is null when it is not forwarded.
  std::unique_ptr<RgbdCamera> scene_;
  std::unique_ptr<RgbdCamera> wrist_;
  rclcpp::Subscription<rammp_ui_bridge_interfaces::msg::EngineOverlayImage>::SharedPtr
    overlay_sub_;

  // §7 depth intrinsics/extrinsics state.
  std::string tf_base_frame_;
  bool use_fake_depth_metadata_fallback_{true};
  double fake_intrinsics_hfov_deg_{60.0};
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  // Logged like the RGB-D cameras' (RgbdCamera::color_frames).
  std::atomic<uint64_t> overlay_frame_count_{0};

  std::vector<std::unique_ptr<FisheyeCamera>> fisheyes_;
  std::atomic<bool> fisheye_shutdown_{false};
  double fisheye_scale_{1.0};
  bool fisheye_send_compressed_{true};

  rclcpp::Service<rammp_common_interfaces::srv::AcquireControl>::SharedPtr acquire_control_srv_;
  rclcpp::Service<rammp_common_interfaces::srv::ReleaseControl>::SharedPtr release_control_srv_;

  // Overlay-control arbitration state, guarded by control_mutex_ -- mutated
  // from the acquire_control/release_control service callbacks and read
  // from the overlay subscription callback, all of which run on the same
  // single-threaded default executor (see main()) but kept behind a mutex
  // for robustness against any future multi-threaded executor change.
  std::mutex control_mutex_;
  TokenArray token_{};
  std::string owner_id_;
  uint64_t generation_{0};
  uint64_t rejected_count_{0};
};

}  // namespace rammp_ui_bridge_streaming

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<rammp_ui_bridge_streaming::CameraStreamNode>());
  rclcpp::shutdown();
  return 0;
}
