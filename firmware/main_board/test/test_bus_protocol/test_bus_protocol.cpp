#include <unity.h>

#include <cmath>
#include <string.h>

#include "hal/bus_protocol.h"
#include "hal/feetech_sts_registers.h"

using namespace meister;
using meister::bus::Status;
using meister::bus::StatusParser;
using meister::feetech::Endianness;

namespace {

// Golden status packets captured from feetech-servo-sdk 1.0.0.
const uint8_t kStatusA[7] = {0xFF, 0xFF, 0x05, 0x03, 0x08, 0x5A, 0x95};
const uint8_t kStatusB[6] = {0xFF, 0xFF, 0x06, 0x02, 0x00, 0xF7};

}  // namespace

void test_ping_matches_sdk_golden(void) {
  uint8_t buf[250];
  const size_t n = bus::BuildPing(buf, sizeof(buf), 0x01);
  const uint8_t expected[6] = {0xFF, 0xFF, 0x01, 0x02, 0x01, 0xFB};
  TEST_ASSERT_EQUAL_UINT(6, n);
  TEST_ASSERT_EQUAL_UINT8_ARRAY(expected, buf, 6);
}

void test_read_packet_layout(void) {
  uint8_t buf[250];
  const uint8_t expected1[8] = {0xFF, 0xFF, 0x05, 0x04, 0x02, 0x37, 0x01, 0xBC};
  const size_t n1 = bus::BuildRead(buf, sizeof(buf), 0x05, 55, 1);
  TEST_ASSERT_EQUAL_UINT(8, n1);
  TEST_ASSERT_EQUAL_UINT8_ARRAY(expected1, buf, 8);

  const uint8_t expected2[8] = {0xFF, 0xFF, 0x05, 0x04, 0x02, 0x37, 0x02, 0xBB};
  const size_t n2 = bus::BuildRead(buf, sizeof(buf), 0x05, 55, 2);
  TEST_ASSERT_EQUAL_UINT(8, n2);
  TEST_ASSERT_EQUAL_UINT8_ARRAY(expected2, buf, 8);
}

void test_write_packet_layout(void) {
  uint8_t buf[250];

  const uint8_t data1[1] = {0x00};
  const uint8_t expected1[8] = {0xFF, 0xFF, 0x05, 0x04, 0x03, 0x2A, 0x00, 0xC9};
  const size_t n1 =
      bus::BuildWrite(buf, sizeof(buf), 0x05, 42, data1, 1, feetech::kEndianness);
  TEST_ASSERT_EQUAL_UINT(8, n1);
  TEST_ASSERT_EQUAL_UINT8_ARRAY(expected1, buf, 8);

  const uint8_t data2[2] = {0xE8, 0x03};
  const uint8_t expected2[9] = {0xFF, 0xFF, 0x05, 0x05, 0x03, 0x2A, 0xE8, 0x03, 0xDD};
  const size_t n2 =
      bus::BuildWrite(buf, sizeof(buf), 0x05, 42, data2, 2, feetech::kEndianness);
  TEST_ASSERT_EQUAL_UINT(9, n2);
  TEST_ASSERT_EQUAL_UINT8_ARRAY(expected2, buf, 9);
}

void test_write_big_endian_swaps_words(void) {
  uint8_t buf[250];
  const uint8_t host_order[2] = {0x03, 0xE8};
  const uint8_t expected[9] = {0xFF, 0xFF, 0x05, 0x05, 0x03, 0x2A, 0xE8, 0x03, 0xDD};
  const size_t n =
      bus::BuildWrite(buf, sizeof(buf), 0x05, 42, host_order, 2, Endianness::kBig);
  TEST_ASSERT_EQUAL_UINT(9, n);
  TEST_ASSERT_EQUAL_UINT8_ARRAY(expected, buf, 9);
}

void test_sync_write_uses_broadcast_id(void) {
  uint8_t buf[250];
  const uint8_t ids[2] = {0x05, 0x06};
  const uint16_t values[2] = {0x03E8, 0x0000};
  const uint8_t expected[14] = {0xFF, 0xFF, 0xFE, 0x0A, 0x83, 0x2A, 0x02,
                                0x05, 0xE8, 0x03, 0x06, 0x00, 0x00, 0x52};
  const size_t n = bus::BuildSyncWrite(buf, sizeof(buf), 42, ids, values, 2);
  TEST_ASSERT_EQUAL_UINT(14, n);
  TEST_ASSERT_EQUAL_UINT8_ARRAY(expected, buf, 14);
  TEST_ASSERT_EQUAL_UINT8(0xFE, buf[2]);
  TEST_ASSERT_EQUAL_UINT8(0xE8, buf[8]);
  TEST_ASSERT_EQUAL_UINT8(0x03, buf[9]);
}

void test_checksum_is_bitwise_not_of_sum(void) {
  const uint8_t body[3] = {0x01, 0x02, 0x01};
  TEST_ASSERT_EQUAL_UINT8(0xFB, bus::ComputeChecksum(body, sizeof(body)));

  const uint8_t sum_ff[3] = {0xFF, 0xFF, 0x01};
  TEST_ASSERT_EQUAL_UINT8(0x00, bus::ComputeChecksum(sum_ff, sizeof(sum_ff)));

  uint8_t buf[250];
  const size_t n = bus::BuildPing(buf, sizeof(buf), 0x01);
  TEST_ASSERT_EQUAL_UINT(6, n);
  TEST_ASSERT_EQUAL_UINT8(buf[n - 1], bus::ComputeChecksum(buf + 2, n - 1 - 2));
  TEST_ASSERT_EQUAL_UINT8(0x02, bus::ComputeChecksum(buf, n));
}

void test_status_packet_size(void) {
  TEST_ASSERT_EQUAL_UINT(7, bus::StatusPacketSize(kStatusA, sizeof(kStatusA)));
  TEST_ASSERT_EQUAL_UINT(6, bus::StatusPacketSize(kStatusB, sizeof(kStatusB)));
  const uint8_t bad[7] = {0x00, 0xFF, 0x05, 0x03, 0x08, 0x5A, 0x95};
  TEST_ASSERT_EQUAL_UINT(0, bus::StatusPacketSize(bad, sizeof(bad)));
  uint8_t too_long[7];
  memcpy(too_long, kStatusA, sizeof(too_long));
  too_long[3] = 0xFF;
  TEST_ASSERT_EQUAL_UINT(0, bus::StatusPacketSize(too_long, sizeof(too_long)));
}

void test_parse_status_returns_error_and_data(void) {
  Status st;
  TEST_ASSERT_TRUE(bus::ParseStatus(kStatusA, sizeof(kStatusA), &st));
  TEST_ASSERT_EQUAL_UINT8(0x05, st.id);
  TEST_ASSERT_EQUAL_UINT8(0x08, st.error);
  TEST_ASSERT_TRUE(st.has_error());
  TEST_ASSERT_EQUAL_UINT8(1, st.data_length);
  TEST_ASSERT_EQUAL_UINT8(0x5A, st.data[0]);

  TEST_ASSERT_TRUE(bus::ParseStatus(kStatusB, sizeof(kStatusB), &st));
  TEST_ASSERT_EQUAL_UINT8(0x06, st.id);
  TEST_ASSERT_FALSE(st.has_error());
  TEST_ASSERT_EQUAL_UINT8(0, st.data_length);
  TEST_ASSERT_NULL(st.data);
}

void test_reject_wrong_header(void) {
  uint8_t bad[7];
  memcpy(bad, kStatusA, sizeof(bad));
  bad[0] = 0x00;
  Status st;
  TEST_ASSERT_FALSE(bus::ParseStatus(bad, sizeof(bad), &st));
  bad[0] = 0xFF;
  bad[1] = 0x00;
  TEST_ASSERT_FALSE(bus::ParseStatus(bad, sizeof(bad), &st));
}

void test_reject_bad_checksum(void) {
  uint8_t bad[7];
  memcpy(bad, kStatusA, sizeof(bad));
  bad[6] ^= 0xFF;
  Status st;
  TEST_ASSERT_FALSE(bus::ParseStatus(bad, sizeof(bad), &st));
}

void test_reject_truncated(void) {
  Status st;
  TEST_ASSERT_FALSE(bus::ParseStatus(kStatusA, 1, &st));
  TEST_ASSERT_FALSE(bus::ParseStatus(kStatusA, 6, &st));
}

void test_reject_out_of_range_id(void) {
  uint8_t bad[7];
  Status st;
  memcpy(bad, kStatusA, sizeof(bad));
  bad[2] = 0x00;
  bad[6] = bus::ComputeChecksum(bad + 2, 4);
  TEST_ASSERT_FALSE(bus::ParseStatus(bad, sizeof(bad), &st));
  memcpy(bad, kStatusA, sizeof(bad));
  bad[2] = 0xFE;
  bad[6] = bus::ComputeChecksum(bad + 2, 4);
  TEST_ASSERT_FALSE(bus::ParseStatus(bad, sizeof(bad), &st));
}

void test_error_name(void) {
  TEST_ASSERT_EQUAL_STRING("不明", bus::ErrorName(0x00));
  TEST_ASSERT_EQUAL_STRING("電圧異常", bus::ErrorName(0x01));
  TEST_ASSERT_EQUAL_STRING("角度超過", bus::ErrorName(0x02));
  TEST_ASSERT_EQUAL_STRING("過熱", bus::ErrorName(0x04));
  TEST_ASSERT_EQUAL_STRING("過電流", bus::ErrorName(0x08));
  TEST_ASSERT_EQUAL_STRING("オーバーロード", bus::ErrorName(0x20));
  TEST_ASSERT_EQUAL_STRING("電圧異常", bus::ErrorName(0x2F));
  TEST_ASSERT_EQUAL_STRING("不明", bus::ErrorName(0x10));
}

void test_status_parser_resyncs_after_garbage(void) {
  const uint8_t noise3[3] = {0x11, 0x22, 0x33};
  uint8_t stream[3 + 7 + 6];
  memcpy(stream, noise3, sizeof(noise3));
  memcpy(stream + 3, kStatusA, sizeof(kStatusA));
  memcpy(stream + 10, kStatusB, sizeof(kStatusB));

  StatusParser parser;
  parser.feed(stream, sizeof(stream));
  Status out[4];
  const size_t n = parser.drain(out, 4);
  TEST_ASSERT_EQUAL_UINT(2, n);
  TEST_ASSERT_EQUAL_UINT8(0x05, out[0].id);
  TEST_ASSERT_EQUAL_UINT8(0x06, out[1].id);
  TEST_ASSERT_EQUAL_UINT(0, parser.dropped());
  TEST_ASSERT_EQUAL_UINT(0, parser.pending());

  const uint8_t noise5[5] = {0xFF, 0xFF, 0x00, 0x00, 0x00};
  uint8_t stream2[5 + 7 + 6];
  memcpy(stream2, noise5, sizeof(noise5));
  memcpy(stream2 + 5, kStatusA, sizeof(kStatusA));
  memcpy(stream2 + 12, kStatusB, sizeof(kStatusB));

  StatusParser parser2;
  parser2.feed(stream2, sizeof(stream2));
  Status out2[4];
  const size_t n2 = parser2.drain(out2, 4);
  TEST_ASSERT_EQUAL_UINT(2, n2);
  TEST_ASSERT_EQUAL_UINT(1, parser2.dropped());
}

void test_status_parser_counts_corrupt_frame(void) {
  uint8_t stream[7 + 6];
  memcpy(stream, kStatusA, sizeof(kStatusA));
  stream[6] ^= 0xFF;
  memcpy(stream + 7, kStatusB, sizeof(kStatusB));

  StatusParser parser;
  parser.feed(stream, sizeof(stream));
  Status out[4];
  TEST_ASSERT_EQUAL_UINT(1, parser.drain(out, 4));
  TEST_ASSERT_EQUAL_UINT(1, parser.dropped());
  TEST_ASSERT_EQUAL_UINT8(0x06, out[0].id);
}

void test_status_parser_keeps_partial_frame(void) {
  StatusParser parser;
  parser.feed(kStatusA, 4);
  Status out[4];
  TEST_ASSERT_EQUAL_UINT(0, parser.drain(out, 4));
  TEST_ASSERT_EQUAL_UINT(4, parser.pending());
  TEST_ASSERT_EQUAL_UINT(0, parser.dropped());

  parser.feed(kStatusA + 4, 3);
  TEST_ASSERT_EQUAL_UINT(1, parser.drain(out, 4));
  TEST_ASSERT_EQUAL_UINT(0, parser.pending());
  TEST_ASSERT_EQUAL_UINT8(0x08, out[0].error);
}

void test_status_parser_respects_max_items(void) {
  uint8_t stream[7 + 6];
  memcpy(stream, kStatusA, sizeof(kStatusA));
  memcpy(stream + 7, kStatusB, sizeof(kStatusB));

  StatusParser parser;
  parser.feed(stream, sizeof(stream));
  Status out[4];
  TEST_ASSERT_EQUAL_UINT(1, parser.drain(out, 1));
  TEST_ASSERT_EQUAL_UINT(6, parser.pending());
  TEST_ASSERT_EQUAL_UINT(1, parser.drain(out, 1));
  TEST_ASSERT_EQUAL_UINT(0, parser.pending());
}

void test_status_parser_data_points_into_internal_buffer(void) {
  StatusParser parser;
  parser.feed(kStatusA, sizeof(kStatusA));
  Status first[1];
  TEST_ASSERT_EQUAL_UINT(1, parser.drain(first, 1));
  const uint8_t* first_data = first[0].data;
  TEST_ASSERT_EQUAL_UINT8(0x5A, first_data[0]);

  parser.feed(kStatusB, sizeof(kStatusB));
  Status second[1];
  TEST_ASSERT_EQUAL_UINT(1, parser.drain(second, 1));
  // Verify first_data aliased the internal buffer and was overwritten by the next feed().
  TEST_ASSERT_EQUAL_UINT8(0xF7, first_data[0]);
}

void test_status_parser_clear_keeps_dropped(void) {
  uint8_t stream[7 + 6];
  memcpy(stream, kStatusA, sizeof(kStatusA));
  stream[6] ^= 0xFF;
  memcpy(stream + 7, kStatusB, sizeof(kStatusB));

  StatusParser parser;
  parser.feed(stream, sizeof(stream));
  Status out[4];
  TEST_ASSERT_EQUAL_UINT(1, parser.drain(out, 4));
  const uint32_t dropped = parser.dropped();
  TEST_ASSERT_TRUE(dropped > 0);

  parser.feed(kStatusA, 3);
  parser.clear();
  TEST_ASSERT_EQUAL_UINT(0, parser.pending());
  TEST_ASSERT_EQUAL_UINT(dropped, parser.dropped());
}

void test_status_parser_feed_overflow_drops_from_front(void) {
  const size_t kCap = 2 * feetech::kMaxPacketSize;
  uint8_t noise[600];
  memset(noise, 0x11, sizeof(noise));
  StatusParser parser;
  parser.feed(noise, sizeof(noise));
  TEST_ASSERT_EQUAL_UINT(kCap, parser.pending());
  TEST_ASSERT_TRUE(parser.dropped() > 0);
  Status out[4];
  TEST_ASSERT_EQUAL_UINT(0, parser.drain(out, 4));
  TEST_ASSERT_EQUAL_UINT(0, parser.pending());
}

void test_status_parser_recovers_after_leading_0xff_glitch(void) {
  uint8_t stream[1 + sizeof(kStatusB)];
  stream[0] = 0xFF;
  memcpy(stream + 1, kStatusB, sizeof(kStatusB));

  StatusParser parser;
  parser.feed(stream, sizeof(stream));
  Status out[2];
  TEST_ASSERT_EQUAL_UINT(1, parser.drain(out, 2));
  TEST_ASSERT_EQUAL_UINT8(0x06, out[0].id);
  TEST_ASSERT_FALSE(out[0].has_error());
  TEST_ASSERT_EQUAL_UINT(0, parser.pending());
  TEST_ASSERT_EQUAL_UINT(1, parser.dropped());
}

void test_status_parser_partial_drain_preserves_returned_data(void) {
  uint8_t stream[sizeof(kStatusA) + sizeof(kStatusB)];
  memcpy(stream, kStatusA, sizeof(kStatusA));
  memcpy(stream + sizeof(kStatusA), kStatusB, sizeof(kStatusB));

  StatusParser parser;
  parser.feed(stream, sizeof(stream));

  Status first[1];
  TEST_ASSERT_EQUAL_UINT(1, parser.drain(first, 1));
  TEST_ASSERT_EQUAL_UINT8(0x05, first[0].id);
  TEST_ASSERT_EQUAL_UINT8(1, first[0].data_length);
  // Returned data pointer must stay intact even when a second packet remains pending.
  TEST_ASSERT_EQUAL_UINT8(0x5A, first[0].data[0]);
  TEST_ASSERT_EQUAL_UINT(sizeof(kStatusB), parser.pending());

  Status second[1];
  TEST_ASSERT_EQUAL_UINT(1, parser.drain(second, 1));
  TEST_ASSERT_EQUAL_UINT8(0x06, second[0].id);
  TEST_ASSERT_EQUAL_UINT(0, parser.pending());
}

void test_build_rejects_bad_id_and_small_buffer(void) {
  uint8_t buf[250];
  const uint8_t data[2] = {0xE8, 0x03};
  const uint8_t ids[1] = {0x05};
  const uint16_t values[1] = {0x03E8};

  TEST_ASSERT_EQUAL_UINT(0, bus::BuildPing(buf, sizeof(buf), 0x00));
  TEST_ASSERT_EQUAL_UINT(0, bus::BuildPing(buf, sizeof(buf), 0xFF));
  TEST_ASSERT_EQUAL_UINT(0, bus::BuildRead(buf, sizeof(buf), 0x00, 55, 1));
  TEST_ASSERT_EQUAL_UINT(0, bus::BuildRead(buf, sizeof(buf), 0xFF, 55, 1));
  TEST_ASSERT_EQUAL_UINT(0, bus::BuildWrite(buf, sizeof(buf), 0x00, 42, data, 2,
                                            feetech::kEndianness));
  TEST_ASSERT_EQUAL_UINT(0, bus::BuildWrite(buf, sizeof(buf), 0xFF, 42, data, 2,
                                            feetech::kEndianness));

  TEST_ASSERT_EQUAL_UINT(0, bus::BuildPing(buf, 5, 0x01));
  TEST_ASSERT_EQUAL_UINT(0, bus::BuildRead(buf, 7, 0x05, 55, 1));
  TEST_ASSERT_EQUAL_UINT(0, bus::BuildWrite(buf, 8, 0x05, 42, data, 2,
                                            feetech::kEndianness));
  TEST_ASSERT_EQUAL_UINT(0, bus::BuildSyncWrite(buf, 10, 42, ids, values, 1));
  TEST_ASSERT_EQUAL_UINT(6, bus::BuildPing(buf, 6, 0x01));
  TEST_ASSERT_EQUAL_UINT(11, bus::BuildSyncWrite(buf, 11, 42, ids, values, 1));

  TEST_ASSERT_EQUAL_UINT(0, bus::BuildWrite(buf, sizeof(buf), 0x05, 42, nullptr,
                                            2, feetech::kEndianness));
  TEST_ASSERT_EQUAL_UINT(0, bus::BuildSyncWrite(buf, sizeof(buf), 42, ids, values, 0));

  const uint8_t bad_ids_zero[2] = {0x05, 0x00};
  const uint8_t bad_ids_bcast[2] = {0x05, 0xFE};
  const uint16_t values2[2] = {0x0100, 0x0200};
  TEST_ASSERT_EQUAL_UINT(0, bus::BuildSyncWrite(buf, sizeof(buf), 42, bad_ids_zero, values2, 2));
  TEST_ASSERT_EQUAL_UINT(0, bus::BuildSyncWrite(buf, sizeof(buf), 42, bad_ids_bcast, values2, 2));
  TEST_ASSERT_EQUAL_UINT(0, bus::BuildSyncWrite(buf, sizeof(buf), 42, ids, values, SIZE_MAX));
}

void test_read_request_echo_is_not_accepted_as_status(void) {
  uint8_t req[16];
  const size_t n = bus::BuildRead(req, sizeof(req), 0x05,
                                  feetech::reg::sram::kPresentPosL, 2);
  TEST_ASSERT_EQUAL_UINT(8, n);
  Status st;
  TEST_ASSERT_TRUE(bus::ParseStatus(req, n, &st));
  TEST_ASSERT_EQUAL_UINT8(feetech::kInstRead, st.error);
  TEST_ASSERT_EQUAL_UINT8(2, st.data_length);
  TEST_ASSERT_TRUE(bus::IsReadRequestEcho(st, 0x05, feetech::reg::sram::kPresentPosL, 2));
  TEST_ASSERT_FALSE(bus::IsReadRequestEcho(st, 0x06, feetech::reg::sram::kPresentPosL, 2));
  TEST_ASSERT_FALSE(bus::IsReadRequestEcho(st, 0x05, feetech::reg::sram::kPresentPosL, 10));
  // A genuine status payload with the same shape must not be mistaken for the echo.
  TEST_ASSERT_TRUE(bus::ParseStatus(kStatusA, sizeof(kStatusA), &st));
  TEST_ASSERT_FALSE(bus::IsReadRequestEcho(st, 0x05, feetech::reg::sram::kPresentPosL, 2));
}

void test_ping_request_echo_is_not_a_success_response(void) {
  uint8_t request[8];
  const size_t n = bus::BuildPing(request, sizeof(request), 0x05);
  Status status;
  TEST_ASSERT_TRUE(bus::ParseStatus(request, n, &status));
  TEST_ASSERT_TRUE(bus::IsPingRequestEcho(status, 0x05));
  TEST_ASSERT_FALSE(bus::IsPingRequestEcho(status, 0x06));
  Status statusB;
  TEST_ASSERT_TRUE(bus::ParseStatus(kStatusB, sizeof(kStatusB), &statusB));
  TEST_ASSERT_FALSE(bus::IsPingRequestEcho(statusB, 0x06));
}

void test_broadcast_write_torque_off_packet(void) {
  uint8_t buf[16];
  const uint8_t off = 0;
  const size_t n = bus::BuildBroadcastWrite(
      buf, sizeof(buf), feetech::reg::eprom::kTorqueEnable, &off, 1,
      feetech::kEndianness);
  const uint8_t expected[8] = {0xFF, 0xFF, 0xFE, 0x04, 0x03, 0x28, 0x00, 0xD2};
  TEST_ASSERT_EQUAL_UINT(8, n);
  TEST_ASSERT_EQUAL_UINT8_ARRAY(expected, buf, 8);
  TEST_ASSERT_EQUAL_UINT(0, bus::BuildBroadcastWrite(buf, 7, 40, &off, 1,
                                                     feetech::kEndianness));
  TEST_ASSERT_EQUAL_UINT(0, bus::BuildBroadcastWrite(buf, sizeof(buf), 40, nullptr, 1,
                                                     feetech::kEndianness));
}

void test_present_position_sign_bit_is_handled(void) {
  TEST_ASSERT_EQUAL_INT32(100, feetech::PresentPositionSignedSteps(100));
  TEST_ASSERT_EQUAL_INT32(-100, feetech::PresentPositionSignedSteps(0x8000u | 100u));
  TEST_ASSERT_EQUAL_UINT16(100, feetech::PresentPositionToSteps(100));
  TEST_ASSERT_EQUAL_UINT16(2048, feetech::PresentPositionToSteps(2048));
  TEST_ASSERT_EQUAL_UINT16(4096 - 100,
                           feetech::PresentPositionToSteps(0x8000u | 100u));
  TEST_ASSERT_EQUAL_UINT16(0, feetech::PresentPositionToSteps(0x8000u));
  TEST_ASSERT_EQUAL_UINT16(4095, feetech::PresentPositionToSteps(4095));
}

void test_split_join_word_roundtrip(void) {
  const uint16_t values[5] = {0x0000, 0x0001, 0x00FF, 0x1234, 0xFFFF};
  uint8_t bytes[2];
  for (size_t i = 0; i < 5; ++i) {
    bus::SplitWord(values[i], bytes, Endianness::kLittle);
    TEST_ASSERT_EQUAL_UINT16(values[i], bus::JoinWord(bytes, Endianness::kLittle));
    bus::SplitWord(values[i], bytes, Endianness::kBig);
    TEST_ASSERT_EQUAL_UINT16(values[i], bus::JoinWord(bytes, Endianness::kBig));
  }
  bus::SplitWord(0x1234, bytes, Endianness::kLittle);
  TEST_ASSERT_EQUAL_UINT8(0x34, bytes[0]);
  TEST_ASSERT_EQUAL_UINT8(0x12, bytes[1]);
  bus::SplitWord(0x1234, bytes, Endianness::kBig);
  TEST_ASSERT_EQUAL_UINT8(0x12, bytes[0]);
  TEST_ASSERT_EQUAL_UINT8(0x34, bytes[1]);
}

void test_degrees_steps_roundtrip(void) {
  const uint16_t steps[5] = {0, 1, 1024, 2048, 4095};
  for (size_t i = 0; i < 5; ++i) {
    const float deg = feetech::StepsToDegrees(steps[i]);
    const uint16_t back = feetech::DegreesToSteps(deg);
    const int diff = static_cast<int>(back) - static_cast<int>(steps[i]);
    TEST_ASSERT_TRUE(diff <= 1 && diff >= -1);
  }
  TEST_ASSERT_EQUAL_UINT16(0, feetech::DegreesToSteps(-10.0f));
  TEST_ASSERT_EQUAL_UINT16(feetech::reg::kStepsPerRev - 1,
                           feetech::DegreesToSteps(1000.0f));
  TEST_ASSERT_EQUAL_UINT16(0, feetech::DegreesToSteps(NAN));
  TEST_ASSERT_EQUAL_UINT16(0, feetech::DegreesToSteps(INFINITY));
}

void test_status_parser_checksum_0xff_not_reinterpreted_as_header(void) {
  // Construct a valid status packet whose checksum byte is 0xFF (same as kHeader0).
  // id=0x01, len=0x03, err=0x00, data=0xFC -> sum = 0x100 -> ~sum & 0xFF = 0xFF.
  const uint8_t pkt_ff[7] = {0xFF, 0xFF, 0x01, 0x03, 0x00, 0xFC, 0xFF};
  TEST_ASSERT_EQUAL_UINT8(0xFF, bus::ComputeChecksum(pkt_ff + 2, 4));

  StatusParser parser;
  parser.feed(pkt_ff, sizeof(pkt_ff));
  Status out[2];
  TEST_ASSERT_EQUAL_UINT(1, parser.drain(out, 2));
  TEST_ASSERT_EQUAL_UINT8(0x01, out[0].id);
  TEST_ASSERT_EQUAL_UINT8(0xFC, out[0].data[0]);
  // Consumed packet's 0xFF checksum must NOT be left pending as a phantom header byte.
  TEST_ASSERT_EQUAL_UINT(0, parser.pending());
  TEST_ASSERT_EQUAL_UINT(0, parser.dropped());

  // Feeding the next valid packet immediately must parse cleanly with zero drops.
  parser.feed(kStatusB, sizeof(kStatusB));
  TEST_ASSERT_EQUAL_UINT(1, parser.drain(out, 2));
  TEST_ASSERT_EQUAL_UINT8(0x06, out[0].id);
  TEST_ASSERT_EQUAL_UINT(0, parser.pending());
  TEST_ASSERT_EQUAL_UINT(0, parser.dropped());
}

void test_status_parser_zero_max_items_preserves_data(void) {
  StatusParser parser;
  parser.feed(kStatusA, sizeof(kStatusA));
  Status first[1];
  TEST_ASSERT_EQUAL_UINT(1, parser.drain(first, 1));
  TEST_ASSERT_EQUAL_UINT8(0x5A, first[0].data[0]);
  // drain with max_items == 0 must be a no-op without compacting.
  TEST_ASSERT_EQUAL_UINT(0, parser.drain(first, 0));
  TEST_ASSERT_EQUAL_UINT8(0x5A, first[0].data[0]);
}

void test_tenths_to_centered_steps(void) {
  // Signed steering range [-900, 900] -> center 0 deg maps to step 2048 (180 deg).
  TEST_ASSERT_EQUAL_UINT16(2048, feetech::TenthsToCenteredSteps(0, -900, 900));
  TEST_ASSERT_EQUAL_UINT16(3072, feetech::TenthsToCenteredSteps(900, -900, 900));
  TEST_ASSERT_EQUAL_UINT16(1024, feetech::TenthsToCenteredSteps(-900, -900, 900));
  // Out-of-range inputs clamp to [rangeMin, rangeMax].
  TEST_ASSERT_EQUAL_UINT16(3072, feetech::TenthsToCenteredSteps(1500, -900, 900));
  TEST_ASSERT_EQUAL_UINT16(1024, feetech::TenthsToCenteredSteps(-1500, -900, 900));
  // Direction inversion and offset.
  TEST_ASSERT_EQUAL_UINT16(1024, feetech::TenthsToCenteredSteps(900, -900, 900, -1, 0));
  TEST_ASSERT_EQUAL_UINT16(2058, feetech::TenthsToCenteredSteps(0, -900, 900, 1, 10));
  // Unsigned arm range [0, 1800] -> midpoint 900 maps to step 2048.
  TEST_ASSERT_EQUAL_UINT16(2048, feetech::TenthsToCenteredSteps(900, 0, 1800));
  TEST_ASSERT_EQUAL_UINT16(1024, feetech::TenthsToCenteredSteps(0, 0, 1800));
  TEST_ASSERT_EQUAL_UINT16(3072, feetech::TenthsToCenteredSteps(1800, 0, 1800));
  // Full 360-deg STS3235 arm range [0, 3600] -> midpoint 1800 maps to step 2048 and round-trips.
  TEST_ASSERT_EQUAL_UINT16(2048, feetech::TenthsToCenteredSteps(1800, 0, 3600));
  TEST_ASSERT_EQUAL_UINT16(0, feetech::TenthsToCenteredSteps(0, 0, 3600));
  TEST_ASSERT_EQUAL_UINT16(4095, feetech::TenthsToCenteredSteps(3600, 0, 3600));
  TEST_ASSERT_EQUAL_INT16(1800, feetech::CenteredStepsToTenths(2048, 0, 3600));
  TEST_ASSERT_INT16_WITHIN(2, 2831,
      feetech::CenteredStepsToTenths(feetech::TenthsToCenteredSteps(2831, 0, 3600), 0, 3600));
  TEST_ASSERT_INT16_WITHIN(2, 619,
      feetech::CenteredStepsToTenths(feetech::TenthsToCenteredSteps(619, 0, 3600), 0, 3600));
  TEST_ASSERT_TRUE(feetech::reg::kRegisterMapVerified);

  // Register table must match the STS primary memory map (not older SC/XL tables).
  TEST_ASSERT_EQUAL_UINT8(6, feetech::reg::eprom::kBaud);
  TEST_ASSERT_EQUAL_UINT8(14, feetech::reg::eprom::kMaxVoltLimit);
  TEST_ASSERT_EQUAL_UINT8(15, feetech::reg::eprom::kMinVoltLimit);
  TEST_ASSERT_EQUAL_UINT8(46, feetech::reg::eprom::kGoalSpeed);
  TEST_ASSERT_EQUAL_UINT8(56, feetech::reg::sram::kPresentPosL);
  TEST_ASSERT_EQUAL_UINT8(62, feetech::reg::sram::kPresentVolt);
  TEST_ASSERT_EQUAL_UINT8(63, feetech::reg::sram::kRealTemp);
}

void test_unwrapped_boundary_wrap_and_no_stick(void) {
  // Mid-range large jumps must not snap to a range boundary.
  const uint16_t midPos = feetech::TenthsToCenteredSteps(2500, 0, 3600);
  TEST_ASSERT_EQUAL_INT16(2500, feetech::CenteredStepsToTenthsUnwrapped(midPos, 100, 0, 3600));
  const uint16_t midNeg = feetech::TenthsToCenteredSteps(1000, 0, 3600);
  TEST_ASSERT_EQUAL_INT16(1000, feetech::CenteredStepsToTenthsUnwrapped(midNeg, 3500, 0, 3600));

  // Boundary crossings latch to the endpoint while prev is at the opposite endpoint,
  // preventing 0 <-> 3599 oscillation on repeated near-boundary reads.
  TEST_ASSERT_EQUAL_INT16(3600, feetech::CenteredStepsToTenthsUnwrapped(0, 3599, 0, 3600));
  TEST_ASSERT_EQUAL_INT16(3600, feetech::CenteredStepsToTenthsUnwrapped(1, 3600, 0, 3600));
  TEST_ASSERT_EQUAL_INT16(0, feetech::CenteredStepsToTenthsUnwrapped(4095, 10, 0, 3600));
  TEST_ASSERT_EQUAL_INT16(0, feetech::CenteredStepsToTenthsUnwrapped(4094, 0, 0, 3600));
}

void test_unwrapped_zero_boundary_repeats_stably(void) {
  int16_t near_min = 0;
  for (int i = 0; i < 8; ++i) {
    near_min = feetech::CenteredStepsToTenthsUnwrapped(4095, near_min, 0, 3600);
    TEST_ASSERT_EQUAL_INT16(0, near_min);
  }
  int16_t near_max = 3600;
  for (int i = 0; i < 8; ++i) {
    near_max = feetech::CenteredStepsToTenthsUnwrapped(0, near_max, 0, 3600);
    TEST_ASSERT_EQUAL_INT16(3600, near_max);
  }
}

int main(void) {
  UNITY_BEGIN();

  RUN_TEST(test_ping_matches_sdk_golden);
  RUN_TEST(test_read_packet_layout);
  RUN_TEST(test_write_packet_layout);
  RUN_TEST(test_write_big_endian_swaps_words);
  RUN_TEST(test_sync_write_uses_broadcast_id);
  RUN_TEST(test_checksum_is_bitwise_not_of_sum);

  RUN_TEST(test_status_packet_size);
  RUN_TEST(test_parse_status_returns_error_and_data);
  RUN_TEST(test_reject_wrong_header);
  RUN_TEST(test_reject_bad_checksum);
  RUN_TEST(test_reject_truncated);
  RUN_TEST(test_reject_out_of_range_id);
  RUN_TEST(test_error_name);

  RUN_TEST(test_status_parser_resyncs_after_garbage);
  RUN_TEST(test_status_parser_counts_corrupt_frame);
  RUN_TEST(test_status_parser_keeps_partial_frame);
  RUN_TEST(test_status_parser_respects_max_items);
  RUN_TEST(test_status_parser_data_points_into_internal_buffer);
  RUN_TEST(test_status_parser_clear_keeps_dropped);
  RUN_TEST(test_status_parser_feed_overflow_drops_from_front);
  RUN_TEST(test_status_parser_recovers_after_leading_0xff_glitch);
  RUN_TEST(test_status_parser_partial_drain_preserves_returned_data);

  RUN_TEST(test_build_rejects_bad_id_and_small_buffer);
  RUN_TEST(test_split_join_word_roundtrip);
  RUN_TEST(test_present_position_sign_bit_is_handled);
  RUN_TEST(test_broadcast_write_torque_off_packet);
  RUN_TEST(test_read_request_echo_is_not_accepted_as_status);
  RUN_TEST(test_ping_request_echo_is_not_a_success_response);
  RUN_TEST(test_degrees_steps_roundtrip);
  RUN_TEST(test_status_parser_checksum_0xff_not_reinterpreted_as_header);
  RUN_TEST(test_status_parser_zero_max_items_preserves_data);
  RUN_TEST(test_tenths_to_centered_steps);
  RUN_TEST(test_unwrapped_boundary_wrap_and_no_stick);
  RUN_TEST(test_unwrapped_zero_boundary_repeats_stably);

  return UNITY_END();
}
