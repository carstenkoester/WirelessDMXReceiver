// SPDX-License-Identifier: MPL-2.0
// This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0.
// If a copy of the MPL was not distributed with this file, You can obtain one at
// https://mozilla.org/MPL/2.0/.

// Native unit tests (Unity, no Arduino dependency): any host C++17 compiler plus Unity, or
// PlatformIO `pio test` in a project with a native env whose test dir points here.
#include <limits.h>
#include <string.h>
#include <unity.h>

#include "WirelessDMXSlots.h"

// 512 slots with guard bytes on both sides; slot n holds n & 0xff, guards 0xEE.
static uint8_t mem[4 + WDMX_SLOTS + 4];
static uint8_t* const buf = mem + 4;
static uint8_t out[600];

void setUp() {
  memset(mem, 0xEE, sizeof(mem));
  for (unsigned n = 1; n <= WDMX_SLOTS; n++) buf[n - 1] = (uint8_t)n;
  memset(out, 0x55, sizeof(out));
}
void tearDown() {}

void test_get_slot_in_range() {
  TEST_ASSERT_EQUAL_HEX8(1, wdmx_get_slot(buf, 1));
  TEST_ASSERT_EQUAL_HEX8(60, wdmx_get_slot(buf, 60));
  TEST_ASSERT_EQUAL_HEX8(512 & 0xff, wdmx_get_slot(buf, 512));
}

// Regression: address 0 read buf[-1]; addresses > 512 read past the buffer.
void test_get_slot_out_of_range_reads_zero() {
  TEST_ASSERT_EQUAL_HEX8(0, wdmx_get_slot(buf, 0));
  TEST_ASSERT_EQUAL_HEX8(0, wdmx_get_slot(buf, 513));
  TEST_ASSERT_EQUAL_HEX8(0, wdmx_get_slot(buf, 4278190140u));
  TEST_ASSERT_EQUAL_HEX8(0, wdmx_get_slot(buf, UINT_MAX));
}

void test_get_slots_in_range() {
  wdmx_get_slots(buf, 60, 5, out);
  const uint8_t expect[5] = {60, 61, 62, 63, 64};
  TEST_ASSERT_EQUAL_HEX8_ARRAY(expect, out, 5);
  TEST_ASSERT_EQUAL_HEX8(0x55, out[5]);  // nothing written past length
}

void test_get_slots_overlapping_end() {
  wdmx_get_slots(buf, 510, 6, out);   // 510, 511, 512, then 3 x out of range
  const uint8_t expect[6] = {510 & 0xff, 511 & 0xff, 512 & 0xff, 0, 0, 0};
  TEST_ASSERT_EQUAL_HEX8_ARRAY(expect, out, 6);
}

void test_get_slots_from_zero() {
  wdmx_get_slots(buf, 0, 3, out);     // address 0 -> 0, then slots 1, 2
  const uint8_t expect[3] = {0, 1, 2};
  TEST_ASSERT_EQUAL_HEX8_ARRAY(expect, out, 3);
}

void test_get_slots_entirely_out_of_range() {
  wdmx_get_slots(buf, 513, 4, out);
  const uint8_t zero[4] = {0, 0, 0, 0};
  TEST_ASSERT_EQUAL_HEX8_ARRAY(zero, out, 4);
  memset(out, 0x55, sizeof(out));
  wdmx_get_slots(buf, UINT_MAX, 4, out);  // start + length wraps in 32 bit
  TEST_ASSERT_EQUAL_HEX8_ARRAY(zero, out, 4);
}

void test_get_slots_whole_universe_and_more() {
  wdmx_get_slots(buf, 1, 600, out);   // e.g. a sketch asking for more than 512 slots
  TEST_ASSERT_EQUAL_HEX8_ARRAY(buf, out, WDMX_SLOTS);
  for (unsigned i = WDMX_SLOTS; i < 600; i++) TEST_ASSERT_EQUAL_HEX8(0, out[i]);
}

void test_get_slots_zero_length() {
  wdmx_get_slots(buf, 1, 0, out);
  TEST_ASSERT_EQUAL_HEX8(0x55, out[0]);
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_get_slot_in_range);
  RUN_TEST(test_get_slot_out_of_range_reads_zero);
  RUN_TEST(test_get_slots_in_range);
  RUN_TEST(test_get_slots_overlapping_end);
  RUN_TEST(test_get_slots_from_zero);
  RUN_TEST(test_get_slots_entirely_out_of_range);
  RUN_TEST(test_get_slots_whole_universe_and_more);
  RUN_TEST(test_get_slots_zero_length);
  return UNITY_END();
}
