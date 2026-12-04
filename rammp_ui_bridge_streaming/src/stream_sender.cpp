#include "rammp_ui_bridge_streaming/stream_sender.hpp"

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <sys/types.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <cstring>
#include <stdexcept>
#include <system_error>

#include <nlohmann/json.hpp>

namespace rammp_ui_bridge_streaming
{

namespace
{
constexpr int kSndBufBytes = 2 * 1024 * 1024;
}  // namespace

FairFrameQueue::FairFrameQueue(std::size_t per_channel)
: per_channel_(per_channel == 0 ? 1 : per_channel)
{
}

bool FairFrameQueue::push(StreamMessage msg)
{
  const uint16_t channel = msg.header.channel_id;
  auto & frames = frames_[channel];
  if (frames.empty()) {
    turns_.push_back(channel);  // a channel joins the line when it gets a frame
  }
  // Dropping its own oldest keeps the channel's place in the line.
  const bool dropped = frames.size() >= per_channel_;
  if (dropped) {
    frames.pop_front();
  }
  frames.push_back(std::move(msg));
  return dropped;
}

std::optional<StreamMessage> FairFrameQueue::pop()
{
  if (turns_.empty()) {
    return std::nullopt;
  }
  const uint16_t channel = turns_.front();
  turns_.pop_front();
  auto it = frames_.find(channel);
  StreamMessage msg = std::move(it->second.front());
  it->second.pop_front();
  if (it->second.empty()) {
    frames_.erase(it);
  } else {
    turns_.push_back(channel);
  }
  return msg;
}

std::size_t FairFrameQueue::size() const
{
  std::size_t n = 0;
  for (const auto & entry : frames_) {
    n += entry.second.size();
  }
  return n;
}

void FairFrameQueue::clear()
{
  frames_.clear();
  turns_.clear();
}

StreamSender::StreamSender(std::string host, uint16_t port, std::size_t frames_per_channel)
: host_(std::move(host)), port_(port), queue_(frames_per_channel)
{
}

StreamSender::~StreamSender()
{
  disconnect();
}

void StreamSender::connect(int timeout_sec)
{
  {
    std::lock_guard<std::mutex> lock(sock_mutex_);
    if (sock_fd_ >= 0) {
      throw std::runtime_error("Already connected");
    }
  }

  // Join any previous worker thread before starting a new one. Once a
  // write failure (e.g. peer closed the connection) makes send_worker()
  // exit on its own and clear sock_fd_, is_connected() reports false and
  // reconnect_loop() calls connect() again -- but that old std::thread
  // object is still "joinable" (nobody ever joined it), and move-assigning
  // a new std::thread onto a still-joinable one calls std::terminate().
  // Must not hold sock_mutex_ while joining: send_worker briefly locks it
  // itself, so holding it here could deadlock against a worker that is
  // still mid-shutdown.
  if (worker_.joinable()) {
    worker_.join();
  }

  int fd = ::socket(AF_INET, SOCK_STREAM, 0);
  if (fd < 0) {
    throw std::system_error(errno, std::generic_category(), "socket() failed");
  }

  struct timeval tv{};
  tv.tv_sec = timeout_sec;
  tv.tv_usec = 0;
  setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
  setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

  struct sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_port = htons(port_);
  if (::inet_pton(AF_INET, host_.c_str(), &addr.sin_addr) != 1) {
    ::close(fd);
    throw std::runtime_error("invalid host address: " + host_);
  }

  if (::connect(fd, reinterpret_cast<struct sockaddr *>(&addr), sizeof(addr)) != 0) {
    int err = errno;
    ::close(fd);
    throw std::system_error(err, std::generic_category(), "connect() failed");
  }

  // Clear the connect-timeout back to blocking (matches Python's
  // sock.settimeout(None) after connect()).
  tv.tv_sec = 0;
  tv.tv_usec = 0;
  setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
  setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

  int sndbuf = kSndBufBytes;
  setsockopt(fd, SOL_SOCKET, SO_SNDBUF, &sndbuf, sizeof(sndbuf));

  {
    std::lock_guard<std::mutex> lock(sock_mutex_);
    sock_fd_ = fd;
  }
  shutdown_.store(false);
  worker_ = std::thread(&StreamSender::send_worker, this);
}

bool StreamSender::is_connected() const
{
  std::lock_guard<std::mutex> lock(sock_mutex_);
  return sock_fd_ >= 0;
}

void StreamSender::disconnect()
{
  shutdown_.store(true);
  queue_cv_.notify_all();

  int fd;
  {
    std::lock_guard<std::mutex> lock(sock_mutex_);
    fd = sock_fd_;
    sock_fd_ = -1;
  }
  if (fd >= 0) {
    ::shutdown(fd, SHUT_RDWR);
    ::close(fd);
  }

  if (worker_.joinable()) {
    worker_.join();
  }

  std::lock_guard<std::mutex> lock(queue_mutex_);
  queue_.clear();
}

uint32_t StreamSender::next_seq(uint16_t channel)
{
  std::lock_guard<std::mutex> lock(seq_mutex_);
  auto & seq = seq_by_channel_[channel];
  return seq++;
}

void StreamSender::enqueue(StreamMessage msg)
{
  std::lock_guard<std::mutex> lock(queue_mutex_);
  // A full channel drops its own oldest frame -- newest frame always wins,
  // as sender.py's Queue.Full eviction, but never another channel's.
  queue_.push(std::move(msg));
  queue_cv_.notify_one();
}

void StreamSender::send_worker()
{
  while (!shutdown_.load()) {
    StreamMessage msg;
    {
      std::unique_lock<std::mutex> lock(queue_mutex_);
      queue_cv_.wait_for(
        lock, std::chrono::milliseconds(500),
        [this] {return shutdown_.load() || !queue_.empty();});
      if (shutdown_.load()) {
        return;
      }
      if (queue_.empty()) {
        continue;
      }
      msg = std::move(*queue_.pop());
    }

    int fd;
    {
      std::lock_guard<std::mutex> lock(sock_mutex_);
      fd = sock_fd_;
    }
    if (fd < 0) {
      continue;
    }

    std::vector<uint8_t> bytes = msg.serialize();
    std::size_t sent = 0;
    bool failed = false;
    while (sent < bytes.size()) {
      // MSG_NOSIGNAL: writing to a peer-closed socket (e.g. UE stopped)
      // must fail the send() call with EPIPE, not raise SIGPIPE and kill
      // this whole process (default SIGPIPE disposition terminates it).
      ssize_t n = ::send(fd, bytes.data() + sent, bytes.size() - sent, MSG_NOSIGNAL);
      if (n <= 0) {
        failed = true;
        break;
      }
      sent += static_cast<std::size_t>(n);
    }
    if (failed) {
      // Transition to disconnected, same as sender.py catching OSError in
      // its worker and clearing self._sock.
      std::lock_guard<std::mutex> lock(sock_mutex_);
      if (sock_fd_ == fd) {
        ::close(sock_fd_);
        sock_fd_ = -1;
      }
      return;
    }
  }
}

void apply_stream_meta(nlohmann::json & j, const StreamMeta & meta)
{
  if (meta.group) {
    j["group"] = *meta.group;
  }
  if (meta.role) {
    j["role"] = *meta.role;
  }
  if (meta.stream_id) {
    j["stream_id"] = *meta.stream_id;
  }
  if (meta.name) {
    j["name"] = *meta.name;
  }
  if (meta.intrinsics) {
    j["intrinsics"] = {
      {"fx", meta.intrinsics->fx},
      {"fy", meta.intrinsics->fy},
      {"cx", meta.intrinsics->cx},
      {"cy", meta.intrinsics->cy},
    };
    if (!meta.intrinsics->distortion_model.empty()) {
      j["intrinsics"]["distortion_model"] = meta.intrinsics->distortion_model;
      j["intrinsics"]["d"] = meta.intrinsics->d;
    }
  }
  if (meta.transform) {
    j["transform"] = {
      {"x", meta.transform->x},
      {"y", meta.transform->y},
      {"z", meta.transform->z},
      {"pitch", meta.transform->pitch},
      {"roll", meta.transform->roll},
      {"yaw", meta.transform->yaw},
    };
    j["transform_space"] = meta.transform->space;
  }
}

void StreamSender::send_image(
  uint16_t channel, const uint8_t * data, std::size_t data_len, uint32_t width,
  uint32_t height, const std::string & fmt, const StreamMeta & meta)
{
  nlohmann::json j;
  j["w"] = width;
  j["h"] = height;
  j["fmt"] = fmt;
  apply_stream_meta(j, meta);

  StreamMessage msg;
  msg.header.message_type = MessageType::kImageData;
  msg.header.channel_id = channel;
  msg.header.sequence_num = next_seq(channel);
  msg.header.timestamp = StreamHeader::now_timestamp();
  msg.metadata = j.dump();
  msg.payload.assign(data, data + data_len);

  enqueue(std::move(msg));
}

void StreamSender::send_compressed_image(
  uint16_t channel, const uint8_t * data, std::size_t data_len, uint32_t width,
  uint32_t height, Compression codec, const StreamMeta & meta)
{
  nlohmann::json j;
  j["w"] = width;
  j["h"] = height;
  j["fmt"] = codec == Compression::kPng ? "png" : "jpeg";
  apply_stream_meta(j, meta);

  StreamMessage msg;
  msg.header.message_type = MessageType::kImageData;
  msg.header.channel_id = channel;
  msg.header.flags = compression_flags(codec);
  msg.header.sequence_num = next_seq(channel);
  msg.header.timestamp = StreamHeader::now_timestamp();
  msg.metadata = j.dump();
  msg.payload.assign(data, data + data_len);

  enqueue(std::move(msg));
}

void StreamSender::send_depth_uint16(
  uint16_t channel, const uint8_t * data, std::size_t data_len, uint32_t width,
  uint32_t height, const StreamMeta & meta)
{
  nlohmann::json j;
  j["w"] = width;
  j["h"] = height;
  j["fmt"] = "16uc1";
  j["unit"] = "mm";
  j["role"] = "depth";
  apply_stream_meta(j, meta);  // meta.role, if set, overrides the default above.

  StreamMessage msg;
  msg.header.message_type = MessageType::kFrameDepth;
  msg.header.channel_id = channel;
  msg.header.sequence_num = next_seq(channel);
  msg.header.timestamp = StreamHeader::now_timestamp();
  msg.metadata = j.dump();
  msg.payload.assign(data, data + data_len);

  enqueue(std::move(msg));
}

}  // namespace rammp_ui_bridge_streaming
