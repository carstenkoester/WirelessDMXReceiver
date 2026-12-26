# Arduino ESP32 RF24 Wireless DMX receiver library

Arduino library that uses RF24 (<https://www.arduino.cc/reference/en/libraries/rf24/>) to
implement a Wireless DMX receiver compatible with several commercially available Wireless DMX transmitters.

Based on the analysis in [How the cheap wireless DMX boards use the NRF24L01 protocol](https://web.archive.org/web/20210320235654/https://juskihackery.wordpress.com/2021/01/31/how-the-cheap-wireless-dmx-boards-use-the-nrf24l01-protocol/)
by juskihackery (archived copy; the original site, juskihackery.wordpress.com, is now private).

WirelessDMXReceiver is part of [dmx-gadgets](https://github.com/carstenkoester/dmx-gadgets), wireless
DMX-controlled props for theater: look there for complete, buildable receivers, setup guides and
measurements.

Several inexpensive 2.4 GHz wireless DMX transmitters (and receivers) are built around the
nRF24L01 radio. This library lets an ESP32 with an nRF24L01 module receive them: it scans the RF
channels (and transmitter IDs) until it finds the transmitter, then receives in a background
task on core 0 (the sketch's `loop()` runs on core 1) and keeps a 512-slot DMX buffer up to date.

## Usage

```cpp
#include <WirelessDMXReceiver.h>

WirelessDMXReceiver receiver(RF24_PIN_CE, RF24_PIN_CSN);

void setup() {
  receiver.begin();   // or only the transmitter with this ID colour: begin(WirelessDMXID::Red)
}

void loop() {
  analogWrite(LED_PIN, receiver.getValue(DMX_ADDRESS));   // DMX address 1..512
}
```

`hasNewValues()` returns true if a value has changed since the last call. `onReceive()` sets a
callback for every payload received.

`isLocked()`, `getChannel()` and `getId()` report what was found; `rxCount()`, `rxInvalid()`,
`rxSeqErrors()` and `rxOverruns()` count packets and errors.

`begin()` scans until it finds a transmitter, however long that takes. It returns false if the
nRF24L01 does not respond (missing, badly wired or failed), at the start or during the scan; the
receiver does not start then. To stop the scan yourself, pass a callback: it is called about 100 times
a second, and `begin()` returns false when it returns false (`isHealthy()` stays true).

**When the transmitter is gone**, the last values stay readable, and receiving goes on as soon as it
is back. After 15 s without data (`setLossTimeout()`, 0 = never), the receiver gives it up and scans
again, in the background: all channels, and all IDs if `begin()` got none. It tries the last
transmitter's channel ten times a second in between, so a receiver that was only out of range has
values again at once. `isLocked()` is false until it has found a transmitter, and `lastRxMillis()`
tells when the last packet arrived.

**When the module has a loose contact**, it answers again afterwards, but has forgotten its settings.
The receiver notices while no data arrives (checked once a second), and before every pass of a scan,
and sets the module up again. `isHealthy()` turns false if that does not help, or if the receive
task has stopped running. The library never restarts the board and does not touch the task
watchdog: what to do then is up to the sketch.

Example: [`Receiver`](examples/Receiver/Receiver.ino). For DMX-controlled props built on this
library, see [DMXGadget](https://github.com/carstenkoester/DMXGadget).

## Protocol

- nRF24L01 at 250 kbps, CRC16, no auto-acknowledge, 32-byte payloads.
- 5-byte address derived from RF channel and transmitter ID: channel, ID, ~channel, ~ID,
  channel + ID.
- Payload: magic byte (0x80; some transmitters send 0xA0 at the start of each new DMX frame),
  payload ID (0-18), 16-bit highest channel number, then 28 DMX slots. Payload 18 wraps past
  slot 512 back to slot 1.

## Packet capture

Define `WDMX_CAPTURE` for the whole build (not only the sketch) to get `startCapture()`,
`isCaptureBufferFull()`, `stopCapture()` and `printCapture()`, which record raw packets for
troubleshooting. Off by default, as the buffer takes 64 KB of RAM.

## Hardware

[`pcb/`](pcb/) has a passive FeatherWing adapter for a generic nRF24L01 module (Fusion 360 files
and Gerbers).

## Installation

- **Arduino IDE**: install WirelessDMXReceiver from the Library Manager, and let it install RF24 and
  RingBuffer too when it asks.
- **PlatformIO**: `lib_deps = carstenkoester/WirelessDMXReceiver@^2.0.0`
  (pulls in RF24 and RingBuffer).

## License

The library is licensed under the [Mozilla Public License 2.0](LICENSE) (MPL-2.0): use it in
any project, open source or not. If you distribute changed versions of the library's own files,
those files stay under the MPL.

The examples in [`examples/`](examples/) are licensed under [0BSD](examples/LICENSE): copy them
into your own sketches and change them freely, without any conditions.

The [RF24](https://github.com/nRF24/RF24) library this library depends on is licensed under the
GPL-2.0: firmware that includes it is subject to the GPL-2.0 when you distribute it. MPL-2.0
code can be combined with GPL-2.0 code (MPL-2.0 section 3.3).
