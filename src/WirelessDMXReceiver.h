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

#include <atomic>
#include <functional>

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
#define WDMX_LOSS_TIMEOUT_MS        15000   // Search again after this long without data (setLossTimeout)
#define WDMX_SCAN_HOME_EVERY           10   // Scan after a signal loss: every 10th try is the last transmitter's channel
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

    // Start the radio and the receive task, which scans for a transmitter, and wait until it has
    // found one, however long that takes. Returns false, with the receive task stopped,
    // - if the nRF24L01 does not respond (missing, badly wired or failed), at the start or during
    //   the scan: isHealthy() is false then;
    // - if scanCallback returns false. It is called about 100 times a second: return true to go on
    //   scanning.
    // The radio is set up again before every pass over the channels, so the scan also recovers
    // from a module that lost power for a moment.
    bool begin(WirelessDMXID ID = WirelessDMXID::Auto);
    bool begin(WirelessDMXID ID, std::function<bool()> scanCallback);

    // Call receiveCallback for every payload received (about 540 per second), in the receive task:
    // keep it short. changed: at least one slot has a new value (transmitters repeat the universe all
    // the time). Set it before begin(). A sketch that looks in loop() can use hasNewValues() instead.
    void onReceive(std::function<void(bool changed)> receiveCallback) { _receiveCallback = receiveCallback; };

    // Give up the transmitter when nothing has arrived from it for this long (0: never), and scan
    // for one in the background, as in begin(). isLocked() is false until one is found; the last
    // values stay readable. The scan tries the last transmitter's channel and ID again every 0.1 s:
    // a receiver that was only out of range has values again at once, however long it was away.
    void setLossTimeout(unsigned long ms) { _lossTimeout = ms; };

    // False if the receiver has a fault that it could not repair itself:
    // - the nRF24L01 does not respond. Checked during the scan, and once a second while nothing
    //   arrives. If it responds but has lost its settings (a loose contact), or stops responding
    //   for a moment, the receive task sets it up again and goes on. It keeps trying while this is
    //   false, too.
    // - the receive task has stopped running.
    bool isHealthy() const;

    // True if at least one slot of the universe has changed since the last call, and the first time
    // after begin(). Repeated data without a change does not count.
    bool hasNewValues() { return _newValues.exchange(false); };

    // DMX addresses are 1..512. Addresses outside that range read as 0.
    uint8_t getValue(unsigned int address) const { return wdmx_get_slot(dmxBuffer, address); };
    // The receive task (core 0) cannot write the buffer while this copies, so no payload is
    // half old, half new. A transmitter sends a universe as 19 payloads, one after the other:
    // slots from different payloads can still come from different DMX frames.
    void getValues(unsigned int startAddress, unsigned int length, void* buffer) const;

    WirelessDMXID getId() const { return (_ID); };
    const unsigned int getChannel() const { return (_channel); };
    // Receiving from a transmitter: false while scanning, also after a signal loss (setLossTimeout).
    const bool isLocked() const { return (_locked); };
    const unsigned int rxCount() const { return (_rxCount); };
    const unsigned int rxInvalid() const { return (_rxInvalid); };
    const unsigned int rxOverruns() const { return (_rxOverruns); };
    const unsigned int rxSeqErrors() const { return (_rxSeqErrors); };
    const unsigned long lastRxMillis() const { return (_lastRxMillis); };

    uint8_t dmxBuffer[DMX_BUFSIZE];
    bool debug = false;

    void startCapture();
    void stopCapture();
    bool isCaptureBufferFull();
    void printCapture();

  private:
    bool _startRadio();
    void _tuneRadio();
    bool _checkRadio();
    bool _scanChannel();
    bool _scanHome();
    void _scanNext();
    void _receiveNext();
    void _stopReceiveTask();
    void _dmxReceiveLoop();

    static void _startDMXReceiveThread(void*);
    uint64_t _getAddress(unsigned int channel, WirelessDMXID ID);

    WirelessDMXID _configID;
    WirelessDMXID _ID;
    unsigned int _channel;
    volatile bool _locked = false;
    bool _haveHome = false;          // the last transmitter's channel and ID, once there was one
    unsigned int _homeChannel = 0;
    WirelessDMXID _homeID = WirelessDMXID::Auto;
    unsigned int _scanCount = 0;
    volatile bool _radioConnected = false;
    volatile unsigned long _lastRxMillis = 0;
    volatile unsigned long _lossTimeout = WDMX_LOSS_TIMEOUT_MS;
    unsigned long _lastRadioCheck = 0;
    bool _firstPayload = true;       // no sequence check for the first one after a scan
    uint8_t _prevPayloadID = 0;

    unsigned int _rxCount = 0;     // Number of frames received
    unsigned int _rxInvalid = 0;   // Number of frames with invalid header
    unsigned int _rxOverruns = 0;  // Number of times RF24 returned FifoFull when we were processing a frame 
    unsigned int _rxSeqErrors = 0; // Number of times we detected a gap in sequence numbers

    RF24 _radio;
    mutable portMUX_TYPE _bufferLock = portMUX_INITIALIZER_UNLOCKED;   // receive task vs. getValues()
    TaskHandle_t _dmxReceiveTask;
    volatile bool _taskRunning = false;
    volatile bool _taskStop = false;            // ask the task to end
    volatile unsigned long _taskMillis = 0;     // when the task was last seen running
    std::function<void(bool changed)> _receiveCallback = nullptr;
    std::atomic<bool> _newValues{false};   // hasNewValues()

    bool _capture;
#ifdef WDMX_CAPTURE
    RingBuf<wdmxReceiveBuffer, 2048> _captureBuffer;
#endif
};

#endif