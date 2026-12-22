// SPDX-License-Identifier: MPL-2.0
// This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0.
// If a copy of the MPL was not distributed with this file, You can obtain one at
// https://mozilla.org/MPL/2.0/.

/*
  WirelessDMXPacket.h - Placing a received nRF24 wireless-DMX packet into the DMX buffer.
  Kept free of Arduino dependencies so it can be unit tested natively (test/).

  Each 32-byte packet carries a 4-byte header (magic, payloadID, uint16 highestChannelID) and
  28 DMX slots: packet n carries slots n*28+1 .. n*28+28. A full 512-slot universe is packets
  0..18; packet 18 carries slots 505..512 and then wraps around to slots 1..20 (confirmed in
  extras/capture.txt of dmx-gadgets).
*/
#ifndef WirelessDMXPacket_h
#define WirelessDMXPacket_h

#include <stdint.h>
#include <string.h>

#define WDMX_DMX_SLOTS          512
#define WDMX_DATA_PER_PACKET     28
#define WDMX_MAX_PAYLOAD_ID      ((WDMX_DMX_SLOTS + WDMX_DATA_PER_PACKET - 1) / WDMX_DATA_PER_PACKET - 1)  // 18

// Copy one packet's 28 data bytes into dmxBuffer (512 bytes, dmxBuffer[0] = slot 1).
// Returns false, and leaves dmxBuffer untouched, for a payloadID beyond the universe.
inline bool wdmx_apply_payload(uint8_t* dmxBuffer, uint8_t payloadID, const uint8_t* data)
{
  if (payloadID > WDMX_MAX_PAYLOAD_ID) {
    return false;
  }
  unsigned int start = payloadID * WDMX_DATA_PER_PACKET;
  unsigned int first = WDMX_DMX_SLOTS - start;
  if (first > WDMX_DATA_PER_PACKET) {
    first = WDMX_DATA_PER_PACKET;
  }
  memcpy(dmxBuffer + start, data, first);
  if (first < WDMX_DATA_PER_PACKET) {
    memcpy(dmxBuffer, data + first, WDMX_DATA_PER_PACKET - first);  // wrap to slot 1
  }
  return true;
}

#endif
