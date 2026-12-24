// SPDX-License-Identifier: MPL-2.0
// This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0.
// If a copy of the MPL was not distributed with this file, You can obtain one at
// https://mozilla.org/MPL/2.0/.

/*
  WirelessDMXReceiver.h - Library for receiving DMX using a Wireless module
  Carsten Koester, carsten@ckoester.net, May-2024.
*/

// Radio code originally from juskihackery, https://juskihackery.wordpress.com/2021/01/31/how-the-cheap-wireless-dmx-boards-use-the-nrf24l01-protocol/
// (the site is private now; archived at https://web.archive.org/web/20210320235654/https://juskihackery.wordpress.com/2021/01/31/how-the-cheap-wireless-dmx-boards-use-the-nrf24l01-protocol/)

// About 540 payloads per second; 19 payloads per universe = about 28 full universes per second.

#ifndef WirelessDMXReceiver_h
#define WirelessDMXReceiver_h

#include "Arduino.h"
#include <nRF24L01.h>
#include <RF24.h>
#include <RingBuf.h>

#include "WirelessDMXPacket.h"
#include "WirelessDMXSlots.h"

#define DMX_BUFSIZE                   512   // Total number of channels in a DMX universe
#define WDMX_PAYLOAD_SIZE              32   // Payload size in the NRF24L01 protocol
#define WDMX_MAX_CHANNEL              125   // nRF24L01 RF channels are 0..125 (2400..2525 MHz)
#define WDMX_HEADER_SIZE                4   // Header size in the NRF24L01 protocol
#define WDMX_MAGIC_1                 0x80   // Magic number in byte 0 of most packets
#define WDMX_MAGIC_2                 0xA0   // Sent by some transmitters instead at the start of each new DMX frame

// Enable the following to support DMX packet capture. This is disabled by default: the buffer takes 64 KB of RAM.
// #define WDMX_CAPTURE

// Unit IDs (also called ID LED codes or channel groups, depending on the manufacturer): the colour of
// the ID light on the transmitter. Not in capitals: display libraries define macros such as RED.
enum class WirelessDMXID {
  Auto = 0,   // scan for the ID too
  Red = 1,
  Green = 2,
  Yellow = 3,
  Blue = 4,
  Magenta = 5,
  Cyan = 6,
  White = 7
};

class WirelessDMXReceiver
{
  public:
    struct wdmxReceiveBuffer {
      uint8_t magic;             // Always WDMX_MAGIC_1 or WDMX_MAGIC_2
      uint8_t payloadID;
      uint16_t highestChannelID; // Highest channel ID in the universe (not necessarily in this packet). Basically, highestChannelID + 1 = numChannels.
      uint8_t dmxData[WDMX_PAYLOAD_SIZE-WDMX_HEADER_SIZE];
    };
    static_assert(sizeof(wdmxReceiveBuffer::dmxData) == WDMX_DATA_PER_PACKET, "wireless DMX packets carry 28 slots");
    static_assert(sizeof(wdmxReceiveBuffer) == WDMX_PAYLOAD_SIZE, "wireless DMX packets are 32 bytes");
    
    WirelessDMXReceiver(int cePin, int csnPin);

    // Start the radio and scan for a transmitter, until one is found. Returns false, without
    // starting to receive,
    // - if the nRF24L01 does not respond (missing, badly wired or failed), at the start or during
    //   the scan: radioConnected() is false then;
    // - if scanCallback returns false. It is called after every channel, about 100 times a
    //   second: return true to go on scanning.
    // The radio is set up again before every pass over the channels, so the scan also recovers
    // from a module that lost power for a moment.
    bool begin(WirelessDMXID ID = WirelessDMXID::Auto);
    bool begin(WirelessDMXID ID, std::function<bool()> scanCallback);

    // Call receiveCallback for every payload received (about 540 per second), in the receive task:
    // keep it short. changed: at least one slot has a new value (transmitters repeat the universe all
    // the time). Set it before begin().
    void onReceive(std::function<void(bool changed)> receiveCallback) { _receiveCallback = receiveCallback; };

    // False once the nRF24L01 stopped responding. Checked in begin(), during the scan, and once
    // a second while receiving nothing.
    bool radioConnected() const { return (_radioConnected); };

    // DMX addresses are 1..512. Addresses outside that range read as 0.
    uint8_t getValue(unsigned int address) const { return wdmx_get_slot(dmxBuffer, address); };
    // The receive task (core 0) cannot write the buffer while this copies, so no payload is
    // half old, half new. A transmitter sends a universe as 19 payloads, one after the other:
    // slots from different payloads can still come from different DMX frames.
    void getValues(unsigned int startAddress, unsigned int length, void* buffer) const;

    WirelessDMXID getId() const { return (_ID); };
    const unsigned int getChannel() const { return (_channel); };
    const bool isLocked() const { return (_locked); };
    const unsigned int rxCount() const { return (_rxCount); };
    const unsigned int rxInvalid() const { return (_rxInvalid); };
    const unsigned int rxOverruns() const { return (_rxOverruns); };
    const unsigned int rxSeqErrors() const { return (_rxSeqErrors); };
    const unsigned long lastRxMillis() const { return (_lastRxMillis); };

    uint8_t dmxBuffer[DMX_BUFSIZE];
    bool debug;

    void startCapture();
    void stopCapture();
    bool isCaptureBufferFull();
    void printCapture();

  private:
    bool _startRadio();
    bool _scanChannel();
    void _scanNext();
    void _dmxReceiveLoop();

    static void _startDMXReceiveThread(void*);
    uint64_t _getAddress(unsigned int channel, WirelessDMXID ID);

    WirelessDMXID _configID;
    WirelessDMXID _ID;
    unsigned int _channel;
    bool _locked;
    volatile bool _radioConnected = false;
    unsigned long _lastRxMillis = 0;

    unsigned int _rxCount = 0;     // Number of frames received
    unsigned int _rxInvalid = 0;   // Number of frames with invalid header
    unsigned int _rxOverruns = 0;  // Number of times RF24 returned FifoFull when we were processing a frame 
    unsigned int _rxSeqErrors = 0; // Number of times we detected a gap in sequence numbers

    RF24 _radio;
    mutable portMUX_TYPE _bufferLock = portMUX_INITIALIZER_UNLOCKED;   // receive task vs. getValues()
    TaskHandle_t _dmxReceiveTask;
    std::function<void(bool changed)> _receiveCallback = nullptr;

    bool _capture;
#ifdef WDMX_CAPTURE
    RingBuf<wdmxReceiveBuffer, 2048> _captureBuffer;
#endif
};

#endif