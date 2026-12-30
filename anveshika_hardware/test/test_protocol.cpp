#include <gtest/gtest.h>

#include <cstdint>
#include <random>
#include <vector>

#include "anveshika_hardware/protocol.hpp"

using namespace anveshika_hardware;  // NOLINT

namespace
{
template<typename Message>
std::vector<uint8_t> frame_of(const Message & message)
{
  uint8_t frame[MAX_FRAME];
  const size_t size = write_frame(message, frame);
  return {frame, frame + size};
}
}  // namespace

TEST(Protocol, KnownChecksum)
{
  const char text[] = "123456789";
  EXPECT_EQ(crc16(reinterpret_cast<const uint8_t *>(text), 9), 0x29B1);
}

TEST(Protocol, MessagesArriveAsSent)
{
  std::mt19937 random(1);
  FrameReader reader;
  for (int round = 0; round < 2000; ++round) {
    State sent;
    auto * bytes = reinterpret_cast<uint8_t *>(&sent);
    for (size_t i = 0; i < sizeof(sent); ++i) {
      bytes[i] = random() % 3 ? random() : 0;  // many zeros, as those are special
    }
    const auto frame = frame_of(sent);
    ASSERT_LE(frame.size(), MAX_FRAME);
    for (size_t i = 0; i + 1 < frame.size(); ++i) {
      ASSERT_NE(frame[i], 0);
      ASSERT_FALSE(reader.read(frame[i]));
    }
    ASSERT_TRUE(reader.read(frame.back()));
    State received;
    ASSERT_TRUE(reader.get(received));
    EXPECT_EQ(memcmp(&sent, &received, sizeof(sent)), 0);
    Command other;
    EXPECT_FALSE(reader.get(other));
  }
  EXPECT_EQ(reader.damaged(), 0u);
}

TEST(Protocol, DamagedMessagesAreDroppedAndTheNextOnesRead)
{
  std::mt19937 random(2);
  FrameReader reader;
  int good = 0;
  for (int round = 0; round < 5000; ++round) {
    Command sent{};
    sent.speed[0] = round;
    auto damaged = frame_of(sent);
    // A changed, lost or extra byte
    const size_t place = random() % damaged.size();
    switch (random() % 3) {
      case 0: damaged[place] ^= 1 + random() % 255; break;
      case 1: damaged.erase(damaged.begin() + place); break;
      default: damaged.insert(damaged.begin() + place, 1 + random() % 255);
    }
    for (const uint8_t byte : damaged) {
      Command received;
      if (reader.read(byte) && reader.get(received)) {
        EXPECT_EQ(received.speed[0], round);
      }
    }
    reader.read(0);
    for (const uint8_t byte : frame_of(sent)) {
      Command received;
      good += reader.read(byte) && reader.get(received) && received.speed[0] == round;
    }
  }
  EXPECT_EQ(good, 5000);
}

TEST(Protocol, SurvivesGarbage)
{
  std::mt19937 random(3);
  FrameReader reader;
  int accepted = 0;
  for (int i = 0; i < 1000000; ++i) {
    accepted += reader.read(random());
  }
  EXPECT_LE(accepted, 2);  // the checksum lets 1 in 65536 of about 4000 through
}
