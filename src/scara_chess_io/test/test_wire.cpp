#include "wire.hpp"
#include <gtest/gtest.h>

TEST(Wire, MoveWithOneOrTwoTransfers) {
  for (const size_t bytes : {28u, 56u}) {
    std::vector<uint8_t> floats(bytes, 0x33);
    auto f = wire::command(6, 0x7654, floats);
    ASSERT_TRUE(f);
    EXPECT_EQ(f->can_id, 0x350u);
    EXPECT_EQ(f->flags, CANFD_BRS);
    EXPECT_EQ(f->len, bytes == 28 ? 32 : 64);
    EXPECT_EQ(f->data[0], 2);
    EXPECT_EQ(f->data[1], 6);
    EXPECT_EQ(f->data[2], 0x54);
    EXPECT_EQ(f->data[3], 0x76);
    EXPECT_TRUE(std::equal(floats.begin(), floats.end(), f->data + 4));
    for (unsigned i = 4 + bytes; i < f->len; ++i) EXPECT_EQ(f->data[i], 0);
  }
  EXPECT_FALSE(wire::command(6, 1, std::vector<uint8_t>(32)));
  EXPECT_FALSE(wire::command(9, 1, std::vector<uint8_t>(11)));
}

TEST(Wire, DuplicateEventIsAcknowledgedAndReportedOnlyOnce) {
  auto e = wire::header(wire::event_id, 3, 0x1234, 6);
  e.data[4] = 7;
  ASSERT_TRUE(wire::valid_event(e));
  wire::EventHistory history;
  EXPECT_EQ(history.record(e), wire::EventHistory::Result::fresh);
  EXPECT_EQ(history.record(e), wire::EventHistory::Result::duplicate);
  auto ack = wire::event_ack(e, 0);
  EXPECT_EQ(ack.can_id, wire::event_ack_id);
  EXPECT_EQ(wire::sequence(ack), 0x1234);
  EXPECT_EQ(ack.len, 5);
  EXPECT_EQ(ack.data[4], 0);
  e.data[5] = 1;
  EXPECT_EQ(history.record(e), wire::EventHistory::Result::conflict);
}

TEST(Wire, MetricsWithOptionalQueenSquares) {
  for (size_t n : {12u, 20u}) {
    std::vector<uint8_t> data(n, 0);
    data[10] = 21;
    if (n == 20) data[19] = 0x80;  // h8
    auto f = wire::command(9, 5, data);
    ASSERT_TRUE(f);
    EXPECT_EQ(f->len, 4 + n);
    EXPECT_TRUE(std::equal(data.begin(), data.end(), f->data + 4));
  }
  EXPECT_FALSE(wire::command(9, 5, std::vector<uint8_t>(19)));
}

TEST(Wire, MalformedFramesNeverBecomeEventsOrAcknowledgments) {
  auto f = wire::header(wire::command_ack_id, 6, 5, 5);
  ASSERT_TRUE(wire::valid_ack(f));
  f.data[4] = 255;
  EXPECT_FALSE(wire::valid_ack(f));
  f.can_id = wire::event_id;
  EXPECT_FALSE(wire::valid_event(f)); // unknown event opcode
  f.data[1] = 4;
  f.can_id |= CAN_EFF_FLAG;
  EXPECT_FALSE(wire::valid_event(f));
  f.can_id = wire::event_id;
  f.flags = 0;
  EXPECT_FALSE(wire::valid_event(f));
}

#include "fdcanusb.hpp"

TEST(Wire, FdcanusbFrameFlagsAndByteOrder) {
  auto command = wire::command(1, 0x1234, {});
  ASSERT_TRUE(command);
  EXPECT_EQ(fdcanusb::command(*command), "can send 350 02013412 BF\n");
  auto ack = fdcanusb::decode("rcv 0351 0201341200 e B F r x00\r");
  ASSERT_TRUE(ack);
  EXPECT_TRUE(wire::valid_ack(*ack));
  EXPECT_EQ(wire::sequence(*ack),0x1234);
  EXPECT_FALSE(fdcanusb::decode("rcv 351 0201341200 E B F r"));
  EXPECT_FALSE(fdcanusb::decode("rcv 352 02023412 e b F r"));
  EXPECT_FALSE(fdcanusb::decode("rcv 352 020234xx e B F r"));
  EXPECT_FALSE(fdcanusb::decode("OK"));
}
