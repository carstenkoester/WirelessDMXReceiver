// SPDX-License-Identifier: 0BSD
// Example code: use, copy and change it freely, no conditions (see examples/LICENSE).

/*
 * WirelessDMXReceiver example: receive DMX from an nRF24L01-based wireless DMX transmitter and
 * print the first channels once a second.
 *
 * Wiring: nRF24L01 module on the ESP32's default SPI pins, plus CE and CSN below.
 * The receiver scans all RF channels (and, unless begin() gets one, all transmitter IDs) until it finds a
 * transmitter, then receives in a background task.
 *
 * begin() waits for the first transmitter. When that one has been gone for 15 s (setLossTimeout()),
 * the receiver scans again, in the background, and isLocked() is false until it has found one. The
 * last values stay readable.
 */
#include <WirelessDMXReceiver.h>

#define RF24_PIN_CE   25   // nRF24L01 CE  (module pin 3)
#define RF24_PIN_CSN   4   // nRF24L01 CSN (module pin 4)

WirelessDMXReceiver receiver(RF24_PIN_CE, RF24_PIN_CSN);

void setup() {
  Serial.begin(115200);

  // or only the transmitter with this ID colour: begin(WirelessDMXID::Red)
  if (!receiver.begin()) {
    Serial.println("nRF24L01 not found: check the module and its wiring");
  }
}

void loop() {
  if (!receiver.isHealthy()) {
    Serial.println("nRF24L01 not responding");
  } else if (receiver.isLocked()) {
    Serial.printf("RF channel %u, DMX 1-4: %3u %3u %3u %3u\n", receiver.getChannel(),
                  receiver.getValue(1), receiver.getValue(2), receiver.getValue(3), receiver.getValue(4));
  } else {
    Serial.println("Searching for a transmitter...");
  }
  delay(1000);
}
