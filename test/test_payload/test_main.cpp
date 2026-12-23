// SPDX-License-Identifier: MPL-2.0
// This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0.
// If a copy of the MPL was not distributed with this file, You can obtain one at
// https://mozilla.org/MPL/2.0/.

// Native unit tests (Unity, no Arduino dependency): any host C++17 compiler plus Unity, or
// PlatformIO `pio test` in a project with a native env whose test dir points here.
#include <string.h>
#include <unity.h>

#include "WirelessDMXPacket.h"

static uint8_t mem[4 + WDMX_DMX_SLOTS + 64];  // guard before, room for an overflow after
static uint8_t* const dmx = mem + 4;
static uint8_t data[WDMX_DATA_PER_PACKET];

void setUp() {
  memset(mem, 0xEE, sizeof(mem));
  for (unsigned i = 0; i < WDMX_DATA_PER_PACKET; i++) data[i] = (uint8_t)(i + 1);
}
void tearDown() {}

void test_max_payload_id_is_18() { TEST_ASSERT_EQUAL(18, WDMX_MAX_PAYLOAD_ID); }

void test_packet_0_is_slots_1_to_28() {
  TEST_ASSERT_TRUE(wdmx_apply_payload(dmx, 0, data));
  TEST_ASSERT_EQUAL_HEX8_ARRAY(data, dmx, 28);
  TEST_ASSERT_EQUAL_HEX8(0xEE, dmx[28]);
}

void test_packet_17_is_slots_477_to_504() {
  TEST_ASSERT_TRUE(wdmx_apply_payload(dmx, 17, data));
  TEST_ASSERT_EQUAL_HEX8_ARRAY(data, dmx + 476, 28);
  TEST_ASSERT_EQUAL_HEX8(0xEE, dmx[504]);
}

void test_packet_18_wraps_to_slot_1() {
  TEST_ASSERT_TRUE(wdmx_apply_payload(dmx, 18, data));
  TEST_ASSERT_EQUAL_HEX8_ARRAY(data, dmx + 504, 8);      // slots 505..512
  TEST_ASSERT_EQUAL_HEX8_ARRAY(data + 8, dmx, 20);       // slots 1..20
  TEST_ASSERT_EQUAL_HEX8(0xEE, dmx[20]);                 // slot 21 untouched
  TEST_ASSERT_EQUAL_HEX8(0xEE, dmx[512]);                // nothing past the buffer
  TEST_ASSERT_EQUAL_HEX8(0xEE, mem[3]);                  // nor before it
}

// Real packets from extras/capture.txt in dmx-gadgets: packet 18's slots 1..20 repeat packet 0's.
void test_captured_packets_agree() {
  const uint8_t pkt0[28] = {0x00, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x00, 0x00, 0x00, 0x00, 0xff, 0xff, 0xff,
                            0xff, 0xff, 0xff, 0x00, 0x00, 0x00, 0x00, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x00};
  const uint8_t pkt18[28] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xff, 0xff, 0xff, 0xff, 0xff,
                             0xff, 0x00, 0x00, 0x00, 0x00, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x00, 0x00, 0x00};
  wdmx_apply_payload(dmx, 0, pkt0);
  uint8_t before[20];
  memcpy(before, dmx, 20);
  wdmx_apply_payload(dmx, 18, pkt18);
  TEST_ASSERT_EQUAL_HEX8_ARRAY(before, dmx, 20);
}

// Regression: payloadID 19 wrote 28 bytes at dmxBuffer[532] (past the end),
// then a wrap copy from dmxData[-20].
void test_payload_id_beyond_universe_rejected() {
  for (unsigned id = 19; id <= 255; id++) {
    TEST_ASSERT_FALSE(wdmx_apply_payload(dmx, (uint8_t)id, data));
  }
  for (unsigned i = 0; i < sizeof(mem); i++) TEST_ASSERT_EQUAL_HEX8(0xEE, mem[i]);
}

void test_apply_reports_changes() {
  uint8_t d[28];
  memcpy(d, data, sizeof(d));
  wdmx_apply_payload(dmx, 5, d);
  TEST_ASSERT_FALSE(wdmx_apply_payload(dmx, 5, d));   // the same payload again
  d[27] ^= 1;
  TEST_ASSERT_TRUE(wdmx_apply_payload(dmx, 5, d));
  TEST_ASSERT_EQUAL_HEX8(d[27], dmx[5 * 28 + 27]);

  wdmx_apply_payload(dmx, 18, data);
  TEST_ASSERT_FALSE(wdmx_apply_payload(dmx, 18, data));
  dmx[19] ^= 1;                                       // slot 20: only in the part that wraps
  TEST_ASSERT_TRUE(wdmx_apply_payload(dmx, 18, data));
  TEST_ASSERT_EQUAL_HEX8(data[27], dmx[19]);
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_max_payload_id_is_18);
  RUN_TEST(test_packet_0_is_slots_1_to_28);
  RUN_TEST(test_packet_17_is_slots_477_to_504);
  RUN_TEST(test_packet_18_wraps_to_slot_1);
  RUN_TEST(test_captured_packets_agree);
  RUN_TEST(test_payload_id_beyond_universe_rejected);
  RUN_TEST(test_apply_reports_changes);
  return UNITY_END();
}
