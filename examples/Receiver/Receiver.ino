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
 * Once a transmitter is found, the receive task feeds the ESP32 task watchdog with every packet.
 * setup() raises the watchdog from the core's default (5 s) to 2 minutes: the board restarts, and
 * scans again, when it has received nothing for that long.
 */
#include <WirelessDMXReceiver.h>
#include <esp_task_wdt.h>

#define RF24_PIN_CE   25   // nRF24L01 CE  (module pin 3)
#define RF24_PIN_CSN   4   // nRF24L01 CSN (module pin 4)

WirelessDMXReceiver receiver(RF24_PIN_CE, RF24_PIN_CSN);

void setup() {
  Serial.begin(115200);

  esp_task_wdt_config_t wdt = { .timeout_ms = 120000, .idle_core_mask = 0x01, .trigger_panic = true };
  esp_task_wdt_reconfigure(&wdt);

  // or only the transmitter with this ID colour: begin(WirelessDMXID::Red)
  if (!receiver.begin()) {
    Serial.println("nRF24L01 not found: check the module and its wiring");
  }
}

void loop() {
  if (!receiver.radioConnected()) {
    Serial.println("nRF24L01 not responding");
  } else if (receiver.isLocked()) {
    Serial.printf("RF channel %u, DMX 1-4: %3u %3u %3u %3u\n", receiver.getChannel(),
                  receiver.getValue(1), receiver.getValue(2), receiver.getValue(3), receiver.getValue(4));
  } else {
    Serial.println("Searching for a transmitter...");
  }
  delay(1000);
}
