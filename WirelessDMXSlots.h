// SPDX-License-Identifier: MPL-2.0
// This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0.
// If a copy of the MPL was not distributed with this file, You can obtain one at
// https://mozilla.org/MPL/2.0/.

/*
  WirelessDMXSlots.h - Bounds-checked reads from a 512-slot DMX buffer.
  Kept free of Arduino dependencies so it can be unit tested natively (test/).
*/
#ifndef WirelessDMXSlots_h
#define WirelessDMXSlots_h

#include <stdint.h>
#include <string.h>

#define WDMX_SLOTS 512

// Value of DMX slot `address` (1..512, buf[0] = slot 1). Addresses outside 1..512 read 0.
inline uint8_t wdmx_get_slot(const uint8_t* buf, unsigned int address)
{
  return (address >= 1 && address <= WDMX_SLOTS) ? buf[address - 1] : 0;
}

// Copy slots startAddress .. startAddress + length - 1 into out (length bytes). Bytes for
// addresses outside 1..512 are 0, so out is always fully written and buf never over-read.
inline void wdmx_get_slots(const uint8_t* buf, unsigned int startAddress, unsigned int length, void* out)
{
  uint8_t* o = (uint8_t*)out;
  memset(o, 0, length);
  uint64_t first = startAddress < 1 ? 1 : startAddress;
  uint64_t last = (uint64_t)startAddress + length - 1;  // 64 bit: no wrap
  if (last > WDMX_SLOTS) {
    last = WDMX_SLOTS;
  }
  if (length == 0 || first > last) {
    return;
  }
  memcpy(o + (first - startAddress), buf + (first - 1), (size_t)(last - first + 1));
}

#endif
