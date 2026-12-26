// SPDX-License-Identifier: MPL-2.0
// This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0.
// If a copy of the MPL was not distributed with this file, You can obtain one at
// https://mozilla.org/MPL/2.0/.

/*
  WirelessDMXReceiver.cpp - Library for receiving DMX using a Wireless module
  Carsten Koester, carsten@ckoester.net, May-2024.
*/

#include "WirelessDMXReceiver.h"

#define WDMX_TASK_HUNG_MS   5000   // isHealthy(): the receive task passes its loop at least once a second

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

  // We've seen instances where the chip has poor contact and becomes unresponsive, or answers but
  // doesn't take the channel.
  _tuneRadio();
  if (!_checkRadio()) {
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

// Try the last transmitter's channel and ID. If it is not there, go back to where the scan was.
bool WirelessDMXReceiver::_scanHome()
{
  unsigned int channel = _channel;
  WirelessDMXID id = _ID;
  _channel = _homeChannel;
  _ID = _homeID;
  if (_scanChannel()) {
    return(true);
  }
  _channel = channel;
  _ID = id;
  return(false);
}

// Scan one channel, and move on to the next one if there is no transmitter.
void WirelessDMXReceiver::_scanNext()
{
  bool found = false;
  if (_haveHome && (_scanCount++ % WDMX_SCAN_HOME_EVERY == 0)) {
    found = _scanHome();
  }
  if (found || (_radioConnected && _scanChannel())) {
    _haveHome = true;
    _homeChannel = _channel;
    _homeID = _ID;
    _firstPayload = true;
    _lastRxMillis = millis();
    _locked = true;
    return;
  }
  if (!_radioConnected) {
    return;   // try this channel again when the radio is back
  }

  // After the last channel, start over at channel 0. With an automatic ID, move on to the
  // next ID; with a configured ID, keep it.
  _channel++;
  if (_channel > WDMX_MAX_CHANNEL) {
    _channel = 0;
    if (_configID == WirelessDMXID::Auto) {
      _ID = (_ID == WirelessDMXID::White) ? WirelessDMXID::Red : static_cast<WirelessDMXID>(static_cast<int>(_ID) + 1);
    }
    // Before the next pass, set the radio up again. A module that lost power for a moment (loose
    // contact) answers and takes the channel, but it is back to its power-on settings, among them
    // another data rate, and would never receive anything.
    _startRadio();
  }
}

// Receive one payload, or sleep a moment if there is none.
void WirelessDMXReceiver::_receiveNext()
{
  wdmxReceiveBuffer rxBuf;

  if (_radio.rxFifoFull()) {
    _rxOverruns++;
  }

  if (!_radio.available()) {
    // Nothing received: sleep one tick (1 ms) instead of polling the radio continuously,
    // which kept core 0 about half busy. The radio's receive FIFO holds 3 payloads, about
    // 5 ms at a full universe's ~540 payloads/s, so nothing is lost while the task sleeps.
    // This needs a task priority above 0 (see begin()).
    // (The nRF24L01's IRQ line would allow waiting for a payload instead, but adapter
    // boards do not all connect it.)
    vTaskDelay(1);
    return;
  }

  _radio.read(&rxBuf, sizeof(rxBuf));

#ifdef WDMX_CAPTURE
  if (_capture) {
    _captureBuffer.pushOverwrite(rxBuf);
  }
#endif

  // Ignore payloads with an unexpected magic number, or for slots beyond the universe
  // (payloadID 19+ would write past dmxBuffer).
  if (((rxBuf.magic != WDMX_MAGIC_1) && (rxBuf.magic != WDMX_MAGIC_2)) || (rxBuf.payloadID > WDMX_MAX_PAYLOAD_ID)) {
    _rxInvalid++;
    vTaskDelay(1);   // a disconnected module can look as if it had data all the time
    return;
  }

  if (_firstPayload) {
    _firstPayload = false;
  } else {
    if (((rxBuf.payloadID > 0) && (rxBuf.payloadID != _prevPayloadID +1 )) || ((rxBuf.payloadID == 0) && _prevPayloadID != rxBuf.highestChannelID/sizeof(rxBuf.dmxData))) {
      // Received a frame with gap in sequence number. We'll process it but count the error.
      _rxSeqErrors++;
    }
  }

  _rxCount++;
  _prevPayloadID = rxBuf.payloadID;
  _lastRxMillis = millis();

  // Put payload into dmx buffer. Packet 18 wraps past slot 512 to slot 1 (WirelessDMXPacket.h).
  portENTER_CRITICAL(&_bufferLock);
  bool changed = wdmx_apply_payload(dmxBuffer, rxBuf.payloadID, rxBuf.dmxData);
  portEXIT_CRITICAL(&_bufferLock);

  if (changed) {
    _newValues = true;
  }
  if (_receiveCallback) {
    _receiveCallback(changed);
  }
}

// The receive task: scan until there is a transmitter, then receive; scan again when it is gone.
void WirelessDMXReceiver::_dmxReceiveLoop()
{
  while (!_taskStop) {
    _taskMillis = millis();

    if (!_radioConnected) {
      // _checkRadio() has already tried to set it up again: go on trying once a second.
      vTaskDelay(pdMS_TO_TICKS(1000));
      if (_startRadio()) {
        Serial.printf("RF24 chip responds again\n");
        _tuneRadio();
      }
    } else if (!_locked) {
      _scanNext();
    } else {
      // (All in this task: _lastRxMillis cannot change between reading it and millis().)
      unsigned long silentMillis = millis() - _lastRxMillis;
      if ((_lossTimeout > 0) && (silentMillis > _lossTimeout)) {
        Serial.printf("Nothing received for %lu ms, scanning for a transmitter\n", (unsigned long) _lossTimeout);
        _channel = 0;   // with an automatic ID, starting with the ID we had
        _locked = false;
        _startRadio();
      } else {
        if ((silentMillis > 1000) && (millis() - _lastRadioCheck > 1000)) {
          _lastRadioCheck = millis();
          _checkRadio();
        }
        _receiveNext();
      }
    }
  }
  _taskRunning = false;
  vTaskDelete(NULL);
}

void WirelessDMXReceiver::_stopReceiveTask()
{
  _taskStop = true;
  while (_taskRunning) {
    delay(1);
  }
  _locked = false;
}

bool WirelessDMXReceiver::isHealthy() const
{
  if (!_radioConnected) {
    return(false);
  }
  // Read the task's time first: updated in between, it would be newer than "now", and the
  // difference would wrap to a huge number.
  unsigned long taskMillis = _taskMillis;
  return(!_taskRunning || (millis() - taskMillis < WDMX_TASK_HUNG_MS));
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

// Listen on _channel, for transmitters with _ID.
void WirelessDMXReceiver::_tuneRadio()
{
  _radio.flush_rx();
  _radio.openReadingPipe(0, _getAddress(_channel, _ID));
  _radio.startListening();
  _radio.setChannel(_channel);
}

// Check that the radio responds and still has our settings; if not, set it up again. After a loose
// contact it responds normally, but has its power-on settings: another channel and data rate.
// Sets _radioConnected.
bool WirelessDMXReceiver::_checkRadio()
{
  auto ok = [this] {
    return _radio.isChipConnected() && (_radio.getChannel() == _channel) && (_radio.getDataRate() == RF24_250KBPS);
  };
  if (ok()) {
    return(true);
  }
  Serial.printf("RF24 chip not responding or has lost its settings, setting it up again\n");
  if (_startRadio()) {
    _tuneRadio();
    _radioConnected = ok();
  }
  return(_radioConnected);
}

bool WirelessDMXReceiver::begin(WirelessDMXID ID, std::function<bool()> scanCallback)
{
  _stopReceiveTask();   // if begin() was called before

  if (!_startRadio()) {
    return(false);
  }

  if (debug) {
    _radio.printPrettyDetails();
  }

  // Where the scan begins
  _configID = ID;
  _ID = (_configID == WirelessDMXID::Auto) ? WirelessDMXID::Red : _configID;
  _channel = 0;
  _haveHome = false;

  // Clear the DMX buffer
  memset(&dmxBuffer, 0x00, sizeof(dmxBuffer)); // Clear DMX buffer

  // Start the receive task. Its priority must be above the idle task's (0): at priority 0 the
  // two share core 0 and the 1 ms sleep in _receiveNext() really took 2 ms, close to the
  // ~1.85 ms between payloads. The radio then often got into a state where it returned the
  // same payloads again and again (issue #18).
  _taskMillis = millis();
  _taskStop = false;
  _taskRunning = true;
  if (xTaskCreatePinnedToCore(
    _startDMXReceiveThread, /* Function to implement the task */
    "DMX Receive Thread",   /* Name of the task */
    10000,                  /* Stack size in bytes */
    this,                   /* Task input parameter */
    1,                      /* Priority of the task */
    &_dmxReceiveTask,       /* Task handle. */
    0                       /* Core where the task should run */
  ) != pdPASS) {
    _taskRunning = false;
    return(false);
  }

  // Wait for the first transmitter.
  while (!_locked) {
    if (!isHealthy() || (scanCallback && !scanCallback())) {
      _stopReceiveTask();
      return(false);
    }
    delay(10);
  }
  _newValues = true;   // the first values are new to the sketch, whatever they are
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