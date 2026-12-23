// SPDX-License-Identifier: MPL-2.0
// This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0.
// If a copy of the MPL was not distributed with this file, You can obtain one at
// https://mozilla.org/MPL/2.0/.

/*
  WirelessDMXReceiver.cpp - Library for receiving DMX using a Wireless module
  Carsten Koester, carsten@ckoester.net, May-2024.
*/

#include "WirelessDMXReceiver.h"
#include <esp_task_wdt.h>

/*
 * Helper function to convert a (Unit ID, Channel ID) tuple into the
 * RF24 header structure that is used for this tuple.
 *
 * Ref https://juskihackery.wordpress.com/2021/01/31/how-the-cheap-wireless-dmx-boards-use-the-nrf24l01-protocol/
 * (archived at https://web.archive.org/web/20210320235654/https://juskihackery.wordpress.com/2021/01/31/how-the-cheap-wireless-dmx-boards-use-the-nrf24l01-protocol/)
 * for a description of these values.
 *
 */
inline uint64_t WirelessDMXReceiver::_getAddress(unsigned int channel, WirelessDMXID ID)
{
  union wdmxAddress {
    struct {
      uint8_t channel;      // Channel ID
      uint8_t ID;           // Unit ID
      uint8_t notChannel;   // Bitwise complement (bitwise NOT) of the Channel ID
      uint8_t notID;        // Bitwise complement (bitwise NOT) of the unit ID
      uint8_t sum;          // Algebraic sum of Unit ID and Channel ID
    } structured;
    uint64_t uint64;
  } address;

  uint8_t id = static_cast<uint8_t>(ID);
  address.structured.channel = channel;
  address.structured.ID = id;
  address.structured.notChannel = ~channel;
  address.structured.notID = ~id;
  address.structured.sum = channel + id;

  return address.uint64;
}

/*
 * Given a unit ID and a channel, probe a single channel.
 *
 * Waits up to 10ms for data, and returns false if we encountered a timeout or read anything other than DMX data.
 * Return true if we did read DMX data.
 */
bool WirelessDMXReceiver::_scanChannel()
{
  wdmxReceiveBuffer rxBuf;

  /*
   * We've seen instances where the chip has poor contact and becomes unresponsive. begin() then
   * stops scanning and reports it.
   */
  if (!_radio.isChipConnected()) {
    Serial.printf("RF24 chip not responding\n");
    _radioConnected = false;
    return(false);
  }

  _radio.flush_rx();
  _radio.openReadingPipe(0, _getAddress(_channel, _ID));
  _radio.startListening();
  _radio.setChannel(_channel);
  if (_radio.getChannel() != _channel) {
    // The module did not take the channel: it is not responding correctly. begin() stops
    // scanning and reports it like a missing module.
    Serial.printf("RF24 chip did not take channel %d (reads %d)\n", _channel, _radio.getChannel());
    _radioConnected = false;
    return(false);
  }
  if (debug) {
    Serial.printf("SCAN: Channel %d (%d), unit ID %d, address %llx\n", _radio.getChannel(), _channel, static_cast<int>(_ID), _getAddress(_channel, _ID));
  }

  unsigned long started_waiting_at = micros(); // timeout setup
  while (!_radio.available()) {                   // While nothing is received
    if (micros() - started_waiting_at > 10000) {  // If waited longer than 10ms, indicate timeout and exit while loop
       return(false);
    }
    delay(1);   // let other tasks run: the scan can go on for a long time
  }

  _radio.read(&rxBuf, sizeof(rxBuf));
  if ((rxBuf.magic == WDMX_MAGIC_1) || (rxBuf.magic == WDMX_MAGIC_2)) {
    if (debug) {
      Serial.printf("SCAN: Found a transmitter on channel %d, unit ID %d\n", _channel, static_cast<int>(_ID));
    }
    return(true);
  }

  // If we got here, we found *something* but it wasn't valid Wireless DMX data
  Serial.printf("SCAN: Found invalid data on channel %d, unit ID %d\n", _channel, static_cast<int>(_ID));
  return(false);
}

void WirelessDMXReceiver::_scanNext()
{
  _locked = _scanChannel();
  if (_locked) {
    return;
  }

  // After the last channel, start over at channel 0. With an automatic ID, move on to the
  // next ID; with a configured ID, keep it.
  _channel++;
  if (_channel > WDMX_MAX_CHANNEL) {
    _channel = 0;
    if (_configID == WirelessDMXID::Auto) {
      _ID = (_ID == WirelessDMXID::White) ? WirelessDMXID::Red : static_cast<WirelessDMXID>(static_cast<int>(_ID) + 1);
    }
  }
  return;
}

void WirelessDMXReceiver::_dmxReceiveLoop()
{
  wdmxReceiveBuffer rxBuf;
  uint8_t prevPayloadID = 0;
  bool firstFrame = true;

  unsigned long lastRadioCheck = millis();

  while (true) {
    // While nothing arrives, check once a second that the radio still responds. (When it
    // doesn't, nothing feeds the task watchdog either, and the application sees no data.)
    if ((millis() - _lastRxMillis > 1000) && (millis() - lastRadioCheck > 1000)) {
      lastRadioCheck = millis();
      bool connected = _radio.isChipConnected();
      if (!connected && _radioConnected) {
        Serial.printf("RF24 chip not responding\n");
      }
      _radioConnected = connected;
    }

    if (_radio.rxFifoFull()) {
      _rxOverruns++;
    }

    if (_radio.available())
    {
      /*
        * Read DMX values from radio.
        */
      _radio.read(&rxBuf, sizeof(rxBuf));

#ifdef WDMX_CAPTURE
      if (_capture) {
        _captureBuffer.pushOverwrite(rxBuf);
      }
#endif

      if ((rxBuf.magic != WDMX_MAGIC_1) && (rxBuf.magic != WDMX_MAGIC_2)) {
        // Received frame with unexpected magic number. Ignore.
        _rxInvalid++;
        continue;
      }

      if (rxBuf.payloadID > WDMX_MAX_PAYLOAD_ID) {
        // Packet for slots beyond the universe (payloadID 19+ would write past dmxBuffer). Ignore.
        _rxInvalid++;
        continue;
      }

      if (firstFrame) {
        firstFrame = false;
      } else {
        if (((rxBuf.payloadID > 0) && (rxBuf.payloadID != prevPayloadID +1 )) || ((rxBuf.payloadID == 0) && prevPayloadID != rxBuf.highestChannelID/sizeof(rxBuf.dmxData))) {
          // Received a frame with gap in sequence number. We'll process it but count the error.
          _rxSeqErrors++;
        }
      }

      _rxCount++;
      prevPayloadID = rxBuf.payloadID;
      esp_task_wdt_reset();
      _lastRxMillis = millis();

      // Put payload into dmx buffer. Packet 18 wraps past slot 512 to slot 1 (WirelessDMXPacket.h).
      portENTER_CRITICAL(&_bufferLock);
      bool changed = wdmx_apply_payload(dmxBuffer, rxBuf.payloadID, rxBuf.dmxData);
      portEXIT_CRITICAL(&_bufferLock);

      if (_receiveCallback) {
        _receiveCallback(changed);
      }
    } else {
      // Nothing received: sleep one tick (1 ms) instead of polling the radio continuously,
      // which kept core 0 about half busy. The radio's receive FIFO holds 3 payloads, about
      // 5 ms at a full universe's ~540 payloads/s, so nothing is lost while the task sleeps.
      // This needs a task priority above 0 (see begin()).
      // (The nRF24L01's IRQ line would allow waiting for a payload instead, but adapter
      // boards do not all connect it.)
      vTaskDelay(1);
    }
  }
}

void WirelessDMXReceiver::getValues(unsigned int startAddress, unsigned int length, void* buffer) const
{
  portENTER_CRITICAL(&_bufferLock);
  wdmx_get_slots(dmxBuffer, startAddress, length, buffer);
  portEXIT_CRITICAL(&_bufferLock);
}

void WirelessDMXReceiver::_startDMXReceiveThread(void* _this)
{
  ((WirelessDMXReceiver*)_this)->_dmxReceiveLoop();
}

WirelessDMXReceiver::WirelessDMXReceiver(int cePin, int csnPin)
  : _radio(cePin, csnPin)
{
}

bool WirelessDMXReceiver::begin(WirelessDMXID ID)
{
  return begin(ID, nullptr);
}

// Initialize the radio module and set it up for wireless DMX. Sets _radioConnected.
bool WirelessDMXReceiver::_startRadio()
{
  _radioConnected = _radio.begin() && _radio.isChipConnected();
  if (!_radioConnected) {
    Serial.printf("RF24 chip not found (check the module and its wiring)\n");
    return(false);
  }

  _radio.setDataRate(RF24_250KBPS);
  _radio.setCRCLength(RF24_CRC_16);
  _radio.setPALevel(RF24_PA_LOW);
  _radio.setAutoAck(false);
  _radio.setPayloadSize(WDMX_PAYLOAD_SIZE);
  return(true);
}

bool WirelessDMXReceiver::begin(WirelessDMXID ID, std::function<bool()> scanCallback)
{
  if (!_startRadio()) {
    return(false);
  }

  if (debug) {
    _radio.printPrettyDetails();
  }

  // Initial configuration to begin scanning
  _configID = ID;
  _channel = 0;
  _locked = false;
  if (_configID == WirelessDMXID::Auto) {
    _ID = WirelessDMXID::Red;
  } else {
    _ID = _configID;
  }

  // Scan for a transmitter, over and over.
  while (!_locked) {
    _scanNext();
    if (!_radioConnected) {
      return(false);
    }
    if (_locked) {
      break;
    }
    if (scanCallback && !scanCallback()) {
      return(false);
    }
    // Before the next pass, set the radio up again. A module that lost power for a moment (loose
    // contact) answers and takes the channel, but it is back to its power-on settings, among them
    // another data rate, and would never receive anything.
    if (_channel == 0 && !_startRadio()) {
      return(false);
    }
  }

  // Clear the DMX buffer
  memset(&dmxBuffer, 0x00, sizeof(dmxBuffer)); // Clear DMX buffer

  // Start the receive task. Its priority must be above the idle task's (0): at priority 0 the
  // two share core 0 and the 1 ms sleep in _dmxReceiveLoop() really took 2 ms, close to the
  // ~1.85 ms between payloads. The radio then often got into a state where it returned the
  // same payloads again and again (issue #18).
  xTaskCreatePinnedToCore(
    _startDMXReceiveThread, /* Function to implement the task */
    "DMX Receive Thread",   /* Name of the task */
    10000,                  /* Stack size in bytes */
    this,                   /* Task input parameter */
    1,                      /* Priority of the task */
    &_dmxReceiveTask,       /* Task handle. */
    0                       /* Core where the task should run */
  );
  esp_task_wdt_add(_dmxReceiveTask);
  return(true);
}

void WirelessDMXReceiver::startCapture()
{
#ifdef WDMX_CAPTURE
  _capture = true;
#endif  
}

void WirelessDMXReceiver::stopCapture()
{
#ifdef WDMX_CAPTURE
  _capture = false;
#endif  
}

bool WirelessDMXReceiver::isCaptureBufferFull()
{
#ifdef WDMX_CAPTURE
  return _captureBuffer.isFull();
#else
  return(false);
#endif  
}

void WirelessDMXReceiver::printCapture()
{
#ifdef WDMX_CAPTURE
  wdmxReceiveBuffer buf;
  unsigned int i=0;
  while (_captureBuffer.pop(buf)) {
    i++;
    Serial.printf("Pkt %04d Magic %02x Payload %02x (%d) HighestChannel %04x (%d), Data ", i, buf.magic, buf.payloadID, buf.payloadID, buf.highestChannelID, buf.highestChannelID);
    for (int j = 0; j < sizeof(buf.dmxData); j++) {
      Serial.printf("%02x ", buf.dmxData[j]);
    }
    Serial.printf("\n");
  }
#endif
}