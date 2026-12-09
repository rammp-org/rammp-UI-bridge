// What camera_stream_node does to a camera's frame and calibration before it
// goes to UE, kept free of ROS so it can be unit tested on its own: decoding a
// sensor_msgs/CompressedImage (or converting a raw Image) to BGRA8, the
// intrinsics (with the lens model) that go with the decoded size, and a TF pose
// as UE extrinsics -- from a camera's body frame or, with the optical-to-body
// correction, from the optical frame its images are stamped in.
//
// The fisheyes are why this exists: the chair's six GMSL fisheyes publish
// 1280x800 JPEG at 30 fps on /<name>/image_raw/compressed with an
// "equidistant" (Kannala-Brandt) CameraInfo, and RammsUI's stream sink takes
// raw pixels only -- see camera_stream_node.cpp's FisheyeCamera.
#ifndef RAMMP_UI_BRIDGE_STREAMING__CAMERA_FRAMES_HPP_
#define RAMMP_UI_BRIDGE_STREAMING__CAMERA_FRAMES_HPP_

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "rammp_ui_bridge_streaming/stream_sender.hpp"

namespace rammp_ui_bridge_streaming
{

/// A frame ready to send: tightly packed BGRA8 (width * 4 bytes a row).
struct BgraImage
{
  uint32_t width{0};
  uint32_t height{0};
  std::vector<uint8_t> data;
};

/// The result of decoding or converting a frame: the image, or why there is none.
struct DecodeResult
{
  std::optional<BgraImage> image;
  std::string error;
};

/// A sensor_msgs/CompressedImage's data (JPEG or PNG; `format` is only used in
/// error messages) as BGRA8, resized by `scale` (1.0 = as sent; the size is
/// rounded, at least 1x1).
DecodeResult decode_compressed_to_bgra(
  const std::string & format, const uint8_t * data, std::size_t size, double scale = 1.0);

/// A raw sensor_msgs/Image (bgr8, rgb8, bgra8, rgba8 or mono8, any row step) as
/// BGRA8, resized by `scale`. Any other encoding is an error.
DecodeResult convert_raw_to_bgra(
  const std::string & encoding, const uint8_t * data, std::size_t size, uint32_t width,
  uint32_t height, uint32_t step, double scale = 1.0);

/// What a compressed frame is, read from its header bytes without decoding it.
struct CompressedImageInfo
{
  Compression codec{Compression::kNone};  // kJpeg or kPng
  uint32_t width{0};
  uint32_t height{0};
};

/// A JPEG's size (its first SOF segment: baseline, progressive or any other)
/// or a PNG's (its IHDR), or nullopt for anything else, or a header cut short
/// -- enough to send a frame as it is with the right w/h and intrinsics.
std::optional<CompressedImageInfo> read_compressed_image_info(const uint8_t * data, std::size_t size);

/// Whether a CameraInfo distortion_model is a fisheye one: "equidistant" (ROS's
/// name for Kannala-Brandt), "fisheye" or "kannala_brandt", in any case -- the
/// names RammsUI projects through its equidistant model.
bool is_fisheye_model(const std::string & distortion_model);

/// The intrinsics a frame of `out_width` x `out_height` goes out with, from its
/// CameraInfo (K row-major, D, distortion_model, and the size K is for).
///
/// K is scaled to the frame's size (fx * sx, (cx + 0.5) * sx - 0.5 -- pixel
/// centres at integers, so a half-size image's centre stays its centre); D is
/// left as it is, since both the equidistant and the radial-tangential models
/// apply D to normalised coordinates or angles, not pixels. distortion_model
/// and d are set for a fisheye model, or for any other model with a nonzero D,
/// and left empty for a pinhole (empty, "none", or all-zero D) -- so a
/// plain camera's metadata is unchanged.
///
/// nullopt when K is unset (fx or fy not positive), the CameraInfo has no size,
/// or the frame's aspect ratio is not the CameraInfo's (more than 1% apart): K
/// does not describe that image.
std::optional<StreamMeta::Intrinsics> scaled_intrinsics(
  const std::array<double, 9> & k, const std::vector<double> & d,
  const std::string & distortion_model, uint32_t info_width, uint32_t info_height,
  uint32_t out_width, uint32_t out_height);

/// A quaternion in ROS order (x, y, z, w).
struct Quat
{
  double x{0.0};
  double y{0.0};
  double z{0.0};
  double w{1.0};
};

/// The camera BODY frame's orientation in its OPTICAL frame: right-multiplying
/// an optical frame's orientation by it gives the body frame's (body x forward
/// = optical +z, body y left = optical -x, body z up = optical -y). Its inverse,
/// (-0.5, 0.5, -0.5, 0.5), is the <camera> -> <camera>_optical_frame edge every
/// REP-103 camera driver publishes. Same value as ui_bridge_node.py's
/// _OPTICAL_TO_BODY_QUAT and ramms_tools.ros_ue's OPTICAL_TO_BODY.
constexpr Quat kOpticalToBody{0.5, -0.5, 0.5, 0.5};

/// Hamilton product a * b: rotate by b first, then by a.
Quat quat_multiply(const Quat & a, const Quat & b);

/// Roll, pitch and yaw (degrees) of a ROS quaternion, intrinsic Z-Y-X:
/// R = Rz(yaw) Ry(pitch) Rx(roll). At gimbal lock (pitch +-90) roll is 0 and
/// the rest goes to yaw. The same extraction as ui_bridge_node.py's
/// _quat_to_euler_zyx_deg and the Gen1 prototype bridge.
struct EulerDeg
{
  double roll{0.0};
  double pitch{0.0};
  double yaw{0.0};
};
EulerDeg quat_to_euler_zyx_deg(const Quat & q);

/// A pose in a TF parent (metres, ROS axes) as UE extrinsics: centimetres, the
/// Y position negated, pitch and yaw negated (UE's Y axis is mirrored from
/// ROS's; roll is not), space "relative". `optical`: the pose is an optical
/// frame's (an image's own frame_id), turned to the body frame first, which
/// is the one UE's +X-forward cameras face along.
StreamMeta::Extrinsics pose_to_ue_extrinsics(
  double tx, double ty, double tz, const Quat & rotation, bool optical = false);

/// "/{name}/image_raw/compressed" with {name} replaced (every occurrence).
std::string expand_camera_topic(const std::string & pattern, const std::string & name);

/// "fisheye_front_left" -> "Fisheye front left": the name RammsUI shows.
std::string display_name_for(const std::string & camera_name);

/// Lets a frame through at most `max_fps` times a second (<= 0: every frame).
/// A frame due within 5% of the period is let through, so a 30 fps camera
/// throttled to 10 keeps every third frame rather than drifting to every
/// fourth on jitter.
class FrameThrottle
{
public:
  using Clock = std::chrono::steady_clock;

  explicit FrameThrottle(double max_fps = 0.0);

  /// True (and the frame counted as sent at `now`) when the frame goes out.
  bool accept(Clock::time_point now);

private:
  Clock::duration min_gap_{Clock::duration::zero()};
  std::optional<Clock::time_point> last_;
};

/// Why an RGB-D camera's colour and depth channels cannot be used, or "" when
/// they can: each must be an RMSS channel (0-65535), the two must differ, and
/// neither may be below `first_free` -- the channels the scene camera and the
/// overlay already have (0-2), whose queued frames a shared channel would
/// replace (the sender keeps one frame waiting per channel).
std::string rgbd_channel_problem(int64_t color_channel, int64_t depth_channel, int64_t first_free);

/// Whether `channel` is one of the `count` channels from `base` (the fisheyes').
bool channel_in_run(int64_t channel, int64_t base, std::size_t count);

}  // namespace rammp_ui_bridge_streaming

#endif  // RAMMP_UI_BRIDGE_STREAMING__CAMERA_FRAMES_HPP_
