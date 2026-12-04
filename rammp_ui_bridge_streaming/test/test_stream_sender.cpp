// Unit tests for StreamSender's FairFrameQueue: frames wait per channel, the
// newest of a channel wins, and channels take turns -- so the fisheyes cannot
// push the scene camera's frame out of the queue.
#include <gtest/gtest.h>

#include <vector>

#include "rammp_ui_bridge_streaming/stream_sender.hpp"

using rammp_ui_bridge_streaming::FairFrameQueue;
using rammp_ui_bridge_streaming::StreamMessage;

namespace
{

StreamMessage frame(uint16_t channel, uint32_t seq)
{
  StreamMessage msg;
  msg.header.channel_id = channel;
  msg.header.sequence_num = seq;
  return msg;
}

/// (channel, seq) of everything left, in the order it would be sent.
std::vector<std::pair<uint16_t, uint32_t>> drain(FairFrameQueue & queue)
{
  std::vector<std::pair<uint16_t, uint32_t>> out;
  while (auto msg = queue.pop()) {
    out.emplace_back(msg->header.channel_id, msg->header.sequence_num);
  }
  return out;
}

}  // namespace

TEST(FairFrameQueue, ABurstOfOtherCamerasLeavesTheSceneCamerasFrame)
{
  // The scene camera's frame waits while six fisheyes each queue two.
  FairFrameQueue queue;
  queue.push(frame(0, 1));
  for (uint32_t seq = 1; seq <= 2; ++seq) {
    for (uint16_t ch = 10; ch < 16; ++ch) {
      queue.push(frame(ch, seq));
    }
  }
  EXPECT_EQ(queue.size(), 7u);
  const auto sent = drain(queue);
  ASSERT_EQ(sent.size(), 7u);
  // First in line, and each fisheye's newest frame only.
  EXPECT_EQ(sent[0], std::make_pair(uint16_t{0}, 1u));
  for (std::size_t i = 1; i < sent.size(); ++i) {
    EXPECT_EQ(sent[i].first, static_cast<uint16_t>(9 + i));
    EXPECT_EQ(sent[i].second, 2u);
  }
  EXPECT_TRUE(queue.empty());
}

TEST(FairFrameQueue, TheNewestFrameOfAChannelReplacesItsOldestAndKeepsItsTurn)
{
  FairFrameQueue queue;
  EXPECT_FALSE(queue.push(frame(1, 1)));
  EXPECT_FALSE(queue.push(frame(2, 1)));
  EXPECT_TRUE(queue.push(frame(1, 2)));  // channel 1's frame 1 dropped
  EXPECT_EQ(drain(queue), (std::vector<std::pair<uint16_t, uint32_t>>{{1, 2}, {2, 1}}));
}

TEST(FairFrameQueue, ChannelsWithSeveralFramesTakeTurns)
{
  FairFrameQueue queue(3);
  for (uint32_t seq = 1; seq <= 3; ++seq) {
    queue.push(frame(5, seq));
  }
  queue.push(frame(6, 1));
  EXPECT_EQ(
    drain(queue),
    (std::vector<std::pair<uint16_t, uint32_t>>{{5, 1}, {6, 1}, {5, 2}, {5, 3}}));
}

TEST(FairFrameQueue, ClearEmptiesIt)
{
  FairFrameQueue queue(0);  // 0 means 1
  queue.push(frame(0, 1));
  queue.push(frame(0, 2));
  EXPECT_EQ(queue.size(), 1u);
  queue.clear();
  EXPECT_TRUE(queue.empty());
  EXPECT_FALSE(queue.pop());
  queue.push(frame(3, 7));
  EXPECT_EQ(drain(queue), (std::vector<std::pair<uint16_t, uint32_t>>{{3, 7}}));
}
