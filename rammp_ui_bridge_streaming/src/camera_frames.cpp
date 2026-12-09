#include "rammp_ui_bridge_streaming/camera_frames.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <exception>
#include <string>

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

namespace rammp_ui_bridge_streaming
{

namespace
{

std::string lower(std::string text)
{
  std::transform(
    text.begin(), text.end(), text.begin(),
    [](unsigned char c) {return static_cast<char>(std::tolower(c));});
  return text;
}

/// `bgra` (CV_8UC4) resized by `scale` and copied out tightly packed.
DecodeResult finish(const cv::Mat & bgra, double scale)
{
  if (!(scale > 0.0) || !std::isfinite(scale)) {
    return {std::nullopt, "scale must be a number greater than 0"};
  }
  cv::Mat out = bgra;
  if (scale != 1.0) {
    const int width = std::max(1, static_cast<int>(std::lround(bgra.cols * scale)));
    const int height = std::max(1, static_cast<int>(std::lround(bgra.rows * scale)));
    // INTER_AREA when shrinking: it averages, where bilinear would alias.
    cv::resize(
      bgra, out, cv::Size(width, height), 0.0, 0.0,
      scale < 1.0 ? cv::INTER_AREA : cv::INTER_LINEAR);
  }
  if (!out.isContinuous()) {
    out = out.clone();
  }
  BgraImage image;
  image.width = static_cast<uint32_t>(out.cols);
  image.height = static_cast<uint32_t>(out.rows);
  image.data.assign(out.data, out.data + out.total() * out.elemSize());
  return {std::move(image), ""};
}

}  // namespace

DecodeResult decode_compressed_to_bgra(
  const std::string & format, const uint8_t * data, std::size_t size, double scale)
{
  if (data == nullptr || size == 0) {
    return {std::nullopt, "empty compressed frame"};
  }
  try {
    const cv::Mat encoded(1, static_cast<int>(size), CV_8UC1, const_cast<uint8_t *>(data));
    const cv::Mat bgr = cv::imdecode(encoded, cv::IMREAD_COLOR);
    if (bgr.empty()) {
      return {std::nullopt, "could not decode a '" + format + "' frame"};
    }
    cv::Mat bgra;
    cv::cvtColor(bgr, bgra, cv::COLOR_BGR2BGRA);
    return finish(bgra, scale);
  } catch (const std::exception & exc) {
    return {std::nullopt, "could not decode a '" + format + "' frame: " + exc.what()};
  }
}

DecodeResult convert_raw_to_bgra(
  const std::string & encoding, const uint8_t * data, std::size_t size, uint32_t width,
  uint32_t height, uint32_t step, double scale)
{
  const std::string enc = lower(encoding);
  int type = 0;
  int code = -1;  // -1: already BGRA
  if (enc == "bgr8") {
    type = CV_8UC3;
    code = cv::COLOR_BGR2BGRA;
  } else if (enc == "rgb8") {
    type = CV_8UC3;
    code = cv::COLOR_RGB2BGRA;
  } else if (enc == "bgra8") {
    type = CV_8UC4;
  } else if (enc == "rgba8") {
    type = CV_8UC4;
    code = cv::COLOR_RGBA2BGRA;
  } else if (enc == "mono8") {
    type = CV_8UC1;
    code = cv::COLOR_GRAY2BGRA;
  } else {
    return {std::nullopt, "encoding '" + encoding + "' is not sent (bgr8, rgb8, bgra8, rgba8, mono8)"};
  }
  if (width == 0 || height == 0) {
    return {std::nullopt, "empty image"};
  }
  const std::size_t row_bytes = static_cast<std::size_t>(width) * CV_ELEM_SIZE(type);
  if (step < row_bytes || data == nullptr ||
    size < static_cast<std::size_t>(step) * (height - 1) + row_bytes)
  {
    return {std::nullopt, "image data is shorter than " + std::to_string(width) + "x" +
             std::to_string(height) + " " + encoding + " at step " + std::to_string(step)};
  }
  const cv::Mat src(
    static_cast<int>(height), static_cast<int>(width), type, const_cast<uint8_t *>(data), step);
  cv::Mat bgra;
  if (code < 0) {
    bgra = src;
  } else {
    cv::cvtColor(src, bgra, code);
  }
  return finish(bgra, scale);
}

std::optional<CompressedImageInfo> read_compressed_image_info(const uint8_t * data, std::size_t size)
{
  if (data == nullptr) {
    return std::nullopt;
  }
  const auto be16 = [data](std::size_t at) {
      return static_cast<uint32_t>((data[at] << 8) | data[at + 1]);
    };
  // PNG: the signature, then IHDR (length, "IHDR", width, height -- big-endian).
  static const uint8_t kPng[8] = {0x89, 'P', 'N', 'G', 0x0D, 0x0A, 0x1A, 0x0A};
  if (size >= 24 && std::equal(kPng, kPng + 8, data) && std::equal(data + 12, data + 16, "IHDR")) {
    const uint32_t width = (be16(16) << 16) | be16(18);
    const uint32_t height = (be16(20) << 16) | be16(22);
    if (width == 0 || height == 0) {
      return std::nullopt;
    }
    return CompressedImageInfo{Compression::kPng, width, height};
  }
  // JPEG: SOI, then segments (0xFF, marker, big-endian length that counts
  // itself) up to the first start-of-frame, which holds the size.
  if (size < 4 || data[0] != 0xFF || data[1] != 0xD8) {
    return std::nullopt;
  }
  std::size_t at = 2;
  while (at + 4 <= size) {
    if (data[at] != 0xFF) {
      return std::nullopt;
    }
    const uint8_t marker = data[at + 1];
    if (marker == 0xFF) {  // fill byte
      ++at;
      continue;
    }
    if (marker == 0x01 || (marker >= 0xD0 && marker <= 0xD7)) {  // no length
      at += 2;
      continue;
    }
    if (marker == 0xD9 || marker == 0xDA) {  // end, or scan data: no frame header before it
      return std::nullopt;
    }
    const std::size_t length = be16(at + 2);
    const bool start_of_frame = marker >= 0xC0 && marker <= 0xCF &&
      marker != 0xC4 && marker != 0xC8 && marker != 0xCC;
    if (start_of_frame) {
      if (length < 7 || at + 9 > size) {
        return std::nullopt;
      }
      const uint32_t height = be16(at + 5);
      const uint32_t width = be16(at + 7);
      if (width == 0 || height == 0) {
        return std::nullopt;
      }
      return CompressedImageInfo{Compression::kJpeg, width, height};
    }
    if (length < 2) {
      return std::nullopt;
    }
    at += 2 + length;
  }
  return std::nullopt;
}

bool is_fisheye_model(const std::string & distortion_model)
{
  const std::string model = lower(distortion_model);
  return model == "equidistant" || model == "fisheye" || model == "kannala_brandt";
}

std::optional<StreamMeta::Intrinsics> scaled_intrinsics(
  const std::array<double, 9> & k, const std::vector<double> & d,
  const std::string & distortion_model, uint32_t info_width, uint32_t info_height,
  uint32_t out_width, uint32_t out_height)
{
  if (!(k[0] > 0.0) || !(k[4] > 0.0) || info_width == 0 || info_height == 0 ||
    out_width == 0 || out_height == 0)
  {
    return std::nullopt;
  }
  const double sx = static_cast<double>(out_width) / info_width;
  const double sy = static_cast<double>(out_height) / info_height;
  if (std::abs(sx - sy) > 0.01 * std::max(sx, sy)) {
    return std::nullopt;
  }
  StreamMeta::Intrinsics intrinsics;
  intrinsics.fx = k[0] * sx;
  intrinsics.fy = k[4] * sy;
  intrinsics.cx = (k[2] + 0.5) * sx - 0.5;
  intrinsics.cy = (k[5] + 0.5) * sy - 0.5;
  const std::string model = lower(distortion_model);
  const bool any_distortion =
    std::any_of(d.begin(), d.end(), [](double v) {return std::abs(v) > 1e-12;});
  if (is_fisheye_model(model) ||
    (any_distortion && !model.empty() && model != "none" && model != "pinhole"))
  {
    intrinsics.distortion_model = distortion_model;
    intrinsics.d = d;
  }
  return intrinsics;
}

Quat quat_multiply(const Quat & a, const Quat & b)
{
  return {
    a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
    a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
    a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
    a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
  };
}

EulerDeg quat_to_euler_zyx_deg(const Quat & q)
{
  // The rotation-matrix entries Z-Y-X extraction needs.
  const double x = q.x, y = q.y, z = q.z, w = q.w;
  const double r00 = 1.0 - 2.0 * (y * y + z * z);
  const double r01 = 2.0 * (x * y - z * w);
  const double r10 = 2.0 * (x * y + z * w);
  const double r11 = 1.0 - 2.0 * (x * x + z * z);
  const double r20 = 2.0 * (x * z - y * w);
  const double r21 = 2.0 * (y * z + x * w);
  const double r22 = 1.0 - 2.0 * (x * x + y * y);

  constexpr double kEpsilon = 1e-8;
  constexpr double kDeg = 180.0 / M_PI;
  const double sy = -r20;
  EulerDeg euler;
  if (std::abs(sy) >= 1.0 - kEpsilon) {
    // Gimbal lock: pitch is +/-90 degrees and roll/yaw are coupled -- fold the
    // rest of the rotation into yaw, roll 0.
    euler.pitch = std::copysign(M_PI / 2.0, sy) * kDeg;
    euler.yaw = std::atan2(-r01, r11) * kDeg;
  } else {
    euler.pitch = std::asin(sy) * kDeg;
    euler.roll = std::atan2(r21, r22) * kDeg;
    euler.yaw = std::atan2(r10, r00) * kDeg;
  }
  return euler;
}

StreamMeta::Extrinsics pose_to_ue_extrinsics(
  double tx, double ty, double tz, const Quat & rotation, bool optical)
{
  const Quat q = optical ? quat_multiply(rotation, kOpticalToBody) : rotation;
  const EulerDeg euler = quat_to_euler_zyx_deg(q);
  StreamMeta::Extrinsics extrinsics;
  extrinsics.x = tx * 100.0;
  extrinsics.y = -(ty * 100.0);
  extrinsics.z = tz * 100.0;
  extrinsics.roll = euler.roll;
  extrinsics.pitch = -euler.pitch;
  extrinsics.yaw = -euler.yaw;
  extrinsics.space = "relative";
  return extrinsics;
}

std::string expand_camera_topic(const std::string & pattern, const std::string & name)
{
  static const std::string kKey = "{name}";
  std::string out = pattern;
  for (std::size_t at = out.find(kKey); at != std::string::npos;
    at = out.find(kKey, at + name.size()))
  {
    out.replace(at, kKey.size(), name);
  }
  return out;
}

std::string display_name_for(const std::string & camera_name)
{
  std::string out = camera_name;
  std::replace(out.begin(), out.end(), '_', ' ');
  if (!out.empty()) {
    out[0] = static_cast<char>(std::toupper(static_cast<unsigned char>(out[0])));
  }
  return out;
}

FrameThrottle::FrameThrottle(double max_fps)
{
  if (max_fps > 0.0 && std::isfinite(max_fps)) {
    min_gap_ = std::chrono::duration_cast<Clock::duration>(
      std::chrono::duration<double>(0.95 / max_fps));
  }
}

bool FrameThrottle::accept(Clock::time_point now)
{
  if (last_ && now - *last_ < min_gap_) {
    return false;
  }
  last_ = now;
  return true;
}

std::string rgbd_channel_problem(int64_t color_channel, int64_t depth_channel, int64_t first_free)
{
  const auto not_a_channel = [](int64_t c) {return c < 0 || c > 65535;};
  if (not_a_channel(color_channel) || not_a_channel(depth_channel)) {
    return "channels " + std::to_string(color_channel) + " and " + std::to_string(depth_channel) +
           " are not both RMSS channels (0-65535)";
  }
  if (color_channel == depth_channel) {
    return "colour and depth on the same channel (" + std::to_string(color_channel) + ")";
  }
  if (color_channel < first_free || depth_channel < first_free) {
    return "channels " + std::to_string(color_channel) + " and " + std::to_string(depth_channel) +
           " take the scene camera's or the overlay's (0-" + std::to_string(first_free - 1) + ")";
  }
  return "";
}

bool channel_in_run(int64_t channel, int64_t base, std::size_t count)
{
  return channel >= base && channel < base + static_cast<int64_t>(count);
}

}  // namespace rammp_ui_bridge_streaming
