// Unit tests for camera_frames: what camera_stream_node does to a fisheye's
// frame, calibration and pose before it goes to UE. No ROS needed.
#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>

#include "rammp_ui_bridge_streaming/camera_frames.hpp"

namespace rmss = rammp_ui_bridge_streaming;

namespace
{

// The chair's front-left fisheye as its 2026-12-03 calibration solved it
// (rammp-suite-software calibration/fisheye, snorlax_153012_v2): 1280x800,
// equidistant, and the optical frame's pose in base_link.
const std::array<double, 9> kFisheyeK{
  484.66667, 0.0, 639.83333, 0.0, 484.66667, 399.83333, 0.0, 0.0, 1.0};
const std::vector<double> kFisheyeD{0.031329, -0.027551, 0.0027694, 0.0};
const double kBaseFromOptical[3][4] = {
  {0.007548670558314957, 0.1656971711969784, 0.9861477906633063, 0.13149228931175982},
  {0.9999682727777137, -0.0037595485457691258, -0.0070227653162375225, 0.3086133290738315},
  {0.002543818145420873, 0.9861695154749259, -0.16572029367941568, 0.43546217106098734},
};

rmss::Quat quat_from_matrix(const double m[3][4])
{
  // Shepperd's method, the largest of w, x, y, z first.
  const double trace = m[0][0] + m[1][1] + m[2][2];
  rmss::Quat q;
  if (trace > 0.0) {
    const double s = std::sqrt(trace + 1.0) * 2.0;
    q.w = 0.25 * s;
    q.x = (m[2][1] - m[1][2]) / s;
    q.y = (m[0][2] - m[2][0]) / s;
    q.z = (m[1][0] - m[0][1]) / s;
  } else if (m[0][0] > m[1][1] && m[0][0] > m[2][2]) {
    const double s = std::sqrt(1.0 + m[0][0] - m[1][1] - m[2][2]) * 2.0;
    q.w = (m[2][1] - m[1][2]) / s;
    q.x = 0.25 * s;
    q.y = (m[0][1] + m[1][0]) / s;
    q.z = (m[0][2] + m[2][0]) / s;
  } else if (m[1][1] > m[2][2]) {
    const double s = std::sqrt(1.0 + m[1][1] - m[0][0] - m[2][2]) * 2.0;
    q.w = (m[0][2] - m[2][0]) / s;
    q.x = (m[0][1] + m[1][0]) / s;
    q.y = 0.25 * s;
    q.z = (m[1][2] + m[2][1]) / s;
  } else {
    const double s = std::sqrt(1.0 + m[2][2] - m[0][0] - m[1][1]) * 2.0;
    q.w = (m[1][0] - m[0][1]) / s;
    q.x = (m[0][2] + m[2][0]) / s;
    q.y = (m[1][2] + m[2][1]) / s;
    q.z = 0.25 * s;
  }
  return q;
}

std::vector<uint8_t> encode(const cv::Mat & bgr, const char * ext)
{
  std::vector<uint8_t> out;
  EXPECT_TRUE(cv::imencode(ext, bgr, out));
  return out;
}

}  // namespace

// ── decoding ─────────────────────────────────────────────────────────

TEST(CameraFrames, DecodesAJpegToBgraInBlueGreenRedAlphaOrder)
{
  // A pure-red 64x40 frame: JPEG keeps a flat colour within a few levels.
  const cv::Mat red(40, 64, CV_8UC3, cv::Scalar(0, 0, 255));
  const auto jpeg = encode(red, ".jpg");
  const auto result = rmss::decode_compressed_to_bgra("jpeg", jpeg.data(), jpeg.size());
  ASSERT_TRUE(result.image) << result.error;
  ASSERT_EQ(result.image->width, 64u);
  ASSERT_EQ(result.image->height, 40u);
  ASSERT_EQ(result.image->data.size(), 64u * 40u * 4u);
  const uint8_t * px = &result.image->data[(20 * 64 + 32) * 4];
  EXPECT_LE(px[0], 8);    // B
  EXPECT_LE(px[1], 8);    // G
  EXPECT_GE(px[2], 247);  // R
  EXPECT_EQ(px[3], 255);  // A
}

TEST(CameraFrames, DecodesAPngExactly)
{
  cv::Mat bgr(3, 4, CV_8UC3);
  for (int y = 0; y < 3; ++y) {
    for (int x = 0; x < 4; ++x) {
      bgr.at<cv::Vec3b>(y, x) = cv::Vec3b(x * 10, y * 20, 200);
    }
  }
  const auto png = encode(bgr, ".png");
  const auto result = rmss::decode_compressed_to_bgra("png", png.data(), png.size());
  ASSERT_TRUE(result.image) << result.error;
  const uint8_t * px = &result.image->data[(2 * 4 + 3) * 4];
  EXPECT_EQ(px[0], 30);
  EXPECT_EQ(px[1], 40);
  EXPECT_EQ(px[2], 200);
  EXPECT_EQ(px[3], 255);
}

TEST(CameraFrames, ScalesTheDecodedFrame)
{
  const cv::Mat grey(800, 1280, CV_8UC3, cv::Scalar(90, 90, 90));
  const auto jpeg = encode(grey, ".jpg");
  const auto half = rmss::decode_compressed_to_bgra("jpeg", jpeg.data(), jpeg.size(), 0.5);
  ASSERT_TRUE(half.image) << half.error;
  EXPECT_EQ(half.image->width, 640u);
  EXPECT_EQ(half.image->height, 400u);
  EXPECT_EQ(half.image->data.size(), 640u * 400u * 4u);
}

TEST(CameraFrames, ReportsAFrameThatIsNotAnImage)
{
  const std::vector<uint8_t> junk{1, 2, 3, 4, 5};
  const auto result = rmss::decode_compressed_to_bgra("jpeg", junk.data(), junk.size());
  EXPECT_FALSE(result.image);
  EXPECT_NE(result.error.find("could not decode a 'jpeg' frame"), std::string::npos);
  EXPECT_FALSE(rmss::decode_compressed_to_bgra("jpeg", nullptr, 0).image);
  const cv::Mat bgr(2, 2, CV_8UC3, cv::Scalar(1, 2, 3));
  const auto png = encode(bgr, ".png");
  EXPECT_FALSE(rmss::decode_compressed_to_bgra("png", png.data(), png.size(), 0.0).image);
}

TEST(CameraFrames, ConvertsRawEncodingsHonouringTheRowStep)
{
  // 2x2 rgb8 with 2 bytes of padding per row (step 8).
  const std::vector<uint8_t> rgb{
    10, 20, 30, 40, 50, 60, 0, 0,
    70, 80, 90, 100, 110, 120, 0, 0};
  const auto result = rmss::convert_raw_to_bgra("rgb8", rgb.data(), rgb.size(), 2, 2, 8);
  ASSERT_TRUE(result.image) << result.error;
  const std::vector<uint8_t> want{
    30, 20, 10, 255, 60, 50, 40, 255,
    90, 80, 70, 255, 120, 110, 100, 255};
  EXPECT_EQ(result.image->data, want);

  const std::vector<uint8_t> mono{7, 9};
  const auto grey = rmss::convert_raw_to_bgra("mono8", mono.data(), mono.size(), 2, 1, 2);
  ASSERT_TRUE(grey.image) << grey.error;
  EXPECT_EQ(grey.image->data, (std::vector<uint8_t>{7, 7, 7, 255, 9, 9, 9, 255}));

  const std::vector<uint8_t> bgra{1, 2, 3, 4};
  const auto same = rmss::convert_raw_to_bgra("BGRA8", bgra.data(), bgra.size(), 1, 1, 4);
  ASSERT_TRUE(same.image) << same.error;
  EXPECT_EQ(same.image->data, bgra);
}

TEST(CameraFrames, RefusesRawFramesItCannotSend)
{
  const std::vector<uint8_t> data(16, 0);
  const auto depth = rmss::convert_raw_to_bgra("16UC1", data.data(), data.size(), 2, 2, 4);
  EXPECT_FALSE(depth.image);
  EXPECT_NE(depth.error.find("'16UC1' is not sent"), std::string::npos);
  // 2x2 bgr8 needs 12 bytes at step 6; 11 is short.
  EXPECT_FALSE(rmss::convert_raw_to_bgra("bgr8", data.data(), 11, 2, 2, 6).image);
  EXPECT_FALSE(rmss::convert_raw_to_bgra("bgr8", data.data(), data.size(), 2, 2, 5).image);
}

// ── intrinsics ───────────────────────────────────────────────────────

TEST(CameraFrames, AFisheyeGoesOutWithItsLens)
{
  const auto in = rmss::scaled_intrinsics(
    kFisheyeK, kFisheyeD, "equidistant", 1280, 800, 1280, 800);
  ASSERT_TRUE(in);
  EXPECT_DOUBLE_EQ(in->fx, 484.66667);
  EXPECT_DOUBLE_EQ(in->fy, 484.66667);
  EXPECT_DOUBLE_EQ(in->cx, 639.83333);
  EXPECT_DOUBLE_EQ(in->cy, 399.83333);
  EXPECT_EQ(in->distortion_model, "equidistant");
  EXPECT_EQ(in->d, kFisheyeD);
}

TEST(CameraFrames, AScaledFrameGetsAScaledKAndTheSameD)
{
  const auto in = rmss::scaled_intrinsics(
    kFisheyeK, kFisheyeD, "equidistant", 1280, 800, 640, 400);
  ASSERT_TRUE(in);
  EXPECT_DOUBLE_EQ(in->fx, 484.66667 / 2);
  EXPECT_DOUBLE_EQ(in->fy, 484.66667 / 2);
  // Pixel centres at integers: the centre of a 1280-wide row (639.5) is the
  // centre of a 640-wide one (319.5).
  EXPECT_DOUBLE_EQ(in->cx, (639.83333 + 0.5) / 2 - 0.5);
  EXPECT_DOUBLE_EQ(in->cy, (399.83333 + 0.5) / 2 - 0.5);
  EXPECT_EQ(in->d, kFisheyeD);
}

TEST(CameraFrames, APinholeKeepsItsMetadataAsBefore)
{
  const std::array<double, 9> k{600, 0, 320, 0, 600, 240, 0, 0, 1};
  for (const char * model : {"", "plumb_bob", "none"}) {
    const auto in = rmss::scaled_intrinsics(k, {0, 0, 0, 0, 0}, model, 640, 480, 640, 480);
    ASSERT_TRUE(in) << model;
    EXPECT_TRUE(in->distortion_model.empty()) << model;
    EXPECT_TRUE(in->d.empty()) << model;
  }
  const auto distorted = rmss::scaled_intrinsics(
    k, {-0.1, 0.01, 0, 0, 0}, "plumb_bob", 640, 480, 640, 480);
  ASSERT_TRUE(distorted);
  EXPECT_EQ(distorted->distortion_model, "plumb_bob");
  EXPECT_EQ(distorted->d.size(), 5u);
}

TEST(CameraFrames, NoIntrinsicsForAFrameTheCameraInfoDoesNotDescribe)
{
  // Uncalibrated (K all zero), no size, and another aspect ratio.
  EXPECT_FALSE(rmss::scaled_intrinsics({}, {}, "equidistant", 1280, 800, 1280, 800));
  EXPECT_FALSE(rmss::scaled_intrinsics(kFisheyeK, kFisheyeD, "equidistant", 0, 0, 1280, 800));
  EXPECT_FALSE(rmss::scaled_intrinsics(kFisheyeK, kFisheyeD, "equidistant", 1280, 800, 1280, 720));
  // The full sensor's CameraInfo with the 0.667-scaled frames: the same aspect.
  EXPECT_TRUE(rmss::scaled_intrinsics(kFisheyeK, kFisheyeD, "equidistant", 1920, 1200, 1280, 800));
}

TEST(CameraFrames, KnowsTheFisheyeModelNames)
{
  EXPECT_TRUE(rmss::is_fisheye_model("equidistant"));
  EXPECT_TRUE(rmss::is_fisheye_model("Kannala_Brandt"));
  EXPECT_TRUE(rmss::is_fisheye_model("fisheye"));
  EXPECT_FALSE(rmss::is_fisheye_model("plumb_bob"));
  EXPECT_FALSE(rmss::is_fisheye_model(""));
}

TEST(CameraFrames, TheLensReachesTheFrameMetadata)
{
  rmss::StreamMeta meta;
  meta.stream_id = "camera/fisheye_front_left/color";
  meta.intrinsics = rmss::scaled_intrinsics(
    kFisheyeK, kFisheyeD, "equidistant", 1280, 800, 1280, 800);
  nlohmann::json j;
  rmss::apply_stream_meta(j, meta);
  EXPECT_EQ(j["intrinsics"]["distortion_model"], "equidistant");
  EXPECT_EQ(j["intrinsics"]["d"].size(), 4u);
  EXPECT_DOUBLE_EQ(j["intrinsics"]["d"][1].get<double>(), -0.027551);
  EXPECT_DOUBLE_EQ(j["intrinsics"]["fx"].get<double>(), 484.66667);

  // A pinhole's intrinsics carry no lens keys at all, as before.
  rmss::StreamMeta plain;
  rmss::StreamMeta::Intrinsics k;
  k.fx = 600;
  k.fy = 600;
  k.cx = 320;
  k.cy = 240;
  plain.intrinsics = k;
  nlohmann::json p;
  rmss::apply_stream_meta(p, plain);
  EXPECT_FALSE(p["intrinsics"].contains("distortion_model"));
  EXPECT_FALSE(p["intrinsics"].contains("d"));
  EXPECT_EQ(p["intrinsics"].size(), 4u);
}

// ── pose ─────────────────────────────────────────────────────────────

TEST(CameraFrames, ABodyFramePoseIsTheOldConversion)
{
  // Identity rotation: centimetres, Y mirrored, no angles.
  const auto e = rmss::pose_to_ue_extrinsics(1.0, 2.0, 3.0, rmss::Quat{});
  EXPECT_DOUBLE_EQ(e.x, 100.0);
  EXPECT_DOUBLE_EQ(e.y, -200.0);
  EXPECT_DOUBLE_EQ(e.z, 300.0);
  EXPECT_NEAR(e.roll, 0.0, 1e-9);
  EXPECT_NEAR(e.pitch, 0.0, 1e-9);
  EXPECT_NEAR(e.yaw, 0.0, 1e-9);
  EXPECT_EQ(e.space, "relative");
  // Yaw 90 degrees left in ROS is yaw -90 in UE.
  const double h = std::sqrt(0.5);
  EXPECT_NEAR(rmss::pose_to_ue_extrinsics(0, 0, 0, rmss::Quat{0, 0, h, h}).yaw, -90.0, 1e-9);
}

TEST(CameraFrames, AnOpticalFrameIsTurnedToItsBodyFrame)
{
  // The standard body -> optical edge's rotation (-0.5, 0.5, -0.5, 0.5): an
  // optical frame of a camera that faces along base_link's +X is no rotation.
  const auto e = rmss::pose_to_ue_extrinsics(0, 0, 0, rmss::Quat{-0.5, 0.5, -0.5, 0.5}, true);
  EXPECT_NEAR(e.roll, 0.0, 1e-9);
  EXPECT_NEAR(e.pitch, 0.0, 1e-9);
  EXPECT_NEAR(e.yaw, 0.0, 1e-9);
}

TEST(CameraFrames, TheFrontLeftFisheyesOpticalFrameGivesItsSolvedMount)
{
  // The optical frame's pose, turned to the body frame, is the mount the
  // calibration published for base_link -> fisheye_front_left (cameras.yaml).
  const rmss::Quat optical = quat_from_matrix(kBaseFromOptical);
  const rmss::Quat body = rmss::quat_multiply(optical, rmss::kOpticalToBody);
  const rmss::Quat mount{-0.996529676, 0.003655545, 0.083142899, 0.001581329};
  const double dot = body.x * mount.x + body.y * mount.y + body.z * mount.z + body.w * mount.w;
  EXPECT_NEAR(std::abs(dot), 1.0, 1e-6);

  // And as UE extrinsics, what ramms-tools' bag player sent for this camera
  // (ramms_tools.ros_ue.camera_extrinsic), which RammpUI projected in place:
  // the camera upside down (roll ~180), looking 9.5 degrees down.
  const auto e = rmss::pose_to_ue_extrinsics(
    kBaseFromOptical[0][3], kBaseFromOptical[1][3], kBaseFromOptical[2][3], optical, true);
  EXPECT_NEAR(e.x, 13.15, 0.01);
  EXPECT_NEAR(e.y, -30.86, 0.01);
  EXPECT_NEAR(e.z, 43.55, 0.01);
  EXPECT_NEAR(e.roll, -179.85, 0.01);
  EXPECT_NEAR(e.pitch, -9.54, 0.01);
  EXPECT_NEAR(e.yaw, 0.41, 0.01);
}

// ── names and pacing ─────────────────────────────────────────────────

TEST(CameraFrames, ExpandsTopicPatterns)
{
  EXPECT_EQ(
    rmss::expand_camera_topic("/{name}/image_raw/compressed", "fisheye_rear_left"),
    "/fisheye_rear_left/image_raw/compressed");
  EXPECT_EQ(rmss::expand_camera_topic("/{name}/{name}", "a"), "/a/a");
  EXPECT_EQ(rmss::expand_camera_topic("/fixed", "a"), "/fixed");
  EXPECT_EQ(rmss::display_name_for("fisheye_front_left"), "Fisheye front left");
}

TEST(CameraFrames, ThrottlesA30FpsCameraToEveryThirdFrame)
{
  using std::chrono::microseconds;
  rmss::FrameThrottle throttle(10.0);
  const auto t0 = rmss::FrameThrottle::Clock::time_point{};
  int sent = 0;
  for (int i = 0; i < 30; ++i) {
    // 33.3 ms apart, with a millisecond of jitter either way.
    const auto jitter = microseconds((i % 2 == 0) ? 1000 : -1000);
    if (throttle.accept(t0 + microseconds(33333 * i) + jitter)) {
      ++sent;
    }
  }
  EXPECT_EQ(sent, 10);

  rmss::FrameThrottle every(0.0);
  EXPECT_TRUE(every.accept(t0));
  EXPECT_TRUE(every.accept(t0));
}

// ── compressed frames sent as they are ───────────────────────────────

TEST(CameraFrames, ReadsAJpegsSizeWithoutDecodingIt)
{
  const cv::Mat bgr(800, 1280, CV_8UC3, cv::Scalar(10, 20, 30));
  const auto jpeg = encode(bgr, ".jpg");
  const auto info = rmss::read_compressed_image_info(jpeg.data(), jpeg.size());
  ASSERT_TRUE(info);
  EXPECT_EQ(info->codec, rmss::Compression::kJpeg);
  EXPECT_EQ(info->width, 1280u);
  EXPECT_EQ(info->height, 800u);

  // Progressive (SOF2), as some encoders write.
  std::vector<uint8_t> progressive;
  ASSERT_TRUE(cv::imencode(".jpg", bgr, progressive, {cv::IMWRITE_JPEG_PROGRESSIVE, 1}));
  const auto p = rmss::read_compressed_image_info(progressive.data(), progressive.size());
  ASSERT_TRUE(p);
  EXPECT_EQ(p->width, 1280u);
  EXPECT_EQ(p->height, 800u);
}

TEST(CameraFrames, ReadsAPngsSize)
{
  const cv::Mat bgr(6, 9, CV_8UC3, cv::Scalar(1, 2, 3));
  const auto png = encode(bgr, ".png");
  const auto info = rmss::read_compressed_image_info(png.data(), png.size());
  ASSERT_TRUE(info);
  EXPECT_EQ(info->codec, rmss::Compression::kPng);
  EXPECT_EQ(info->width, 9u);
  EXPECT_EQ(info->height, 6u);
}

TEST(CameraFrames, NoSizeForWhatIsNotAJpegOrPng)
{
  const std::vector<uint8_t> junk{1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22, 23, 24, 25};
  EXPECT_FALSE(rmss::read_compressed_image_info(junk.data(), junk.size()));
  EXPECT_FALSE(rmss::read_compressed_image_info(nullptr, 0));
  const cv::Mat bgr(40, 64, CV_8UC3, cv::Scalar(1, 2, 3));
  const auto jpeg = encode(bgr, ".jpg");
  // Cut off before its frame header: SOI and part of APP0.
  EXPECT_FALSE(rmss::read_compressed_image_info(jpeg.data(), 10));
  // SOI then straight to scan data: no frame header at all.
  const std::vector<uint8_t> no_frame{0xFF, 0xD8, 0xFF, 0xDA, 0x00, 0x08, 0, 0, 0, 0, 0, 0};
  EXPECT_FALSE(rmss::read_compressed_image_info(no_frame.data(), no_frame.size()));
}

TEST(CameraFrames, CompressionFlagsMatchTheProtocol)
{
  // protocol.py: FLAG_COMPRESSED 0x1, the codec in bits 1-2.
  EXPECT_EQ(rmss::compression_flags(rmss::Compression::kNone), 0x0);
  EXPECT_EQ(rmss::compression_flags(rmss::Compression::kLz4), 0x3);
  EXPECT_EQ(rmss::compression_flags(rmss::Compression::kJpeg), 0x5);
  EXPECT_EQ(rmss::compression_flags(rmss::Compression::kPng), 0x7);
}

TEST(CameraFrames, AnRgbdCameraNeedsTwoChannelsOfItsOwn)
{
  // The wrist camera's defaults, clear of the scene camera's and the overlay's (0-2).
  EXPECT_EQ(rmss::rgbd_channel_problem(3, 4, 3), "");
  EXPECT_NE(rmss::rgbd_channel_problem(4, 4, 3), "");      // colour and depth share one
  EXPECT_NE(rmss::rgbd_channel_problem(2, 4, 3), "");      // the overlay's
  EXPECT_NE(rmss::rgbd_channel_problem(3, 0, 3), "");      // the scene camera's
  EXPECT_NE(rmss::rgbd_channel_problem(-1, 4, 3), "");     // not a channel
  EXPECT_NE(rmss::rgbd_channel_problem(3, 65536, 3), "");  // not a channel
}

TEST(CameraFrames, ChannelInRunIsTheFisheyesRange)
{
  // Six fisheyes from channel 10: 10-15.
  EXPECT_FALSE(rmss::channel_in_run(9, 10, 6));
  EXPECT_TRUE(rmss::channel_in_run(10, 10, 6));
  EXPECT_TRUE(rmss::channel_in_run(15, 10, 6));
  EXPECT_FALSE(rmss::channel_in_run(16, 10, 6));
  EXPECT_FALSE(rmss::channel_in_run(10, 10, 0));
}
