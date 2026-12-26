// SPDX-License-Identifier: 0BSD
// Example code: use, copy and change it freely, no conditions (see examples/LICENSE).

/*
 * DMXGadget dimmer: one LED (PWM) follows one DMX channel, with a dimming curve for even fades.
 *
 * After power-up the gadget is configurable over Bluetooth LE for 60 s (BLE name "Dimmer-xxxxxx"):
 * "DMX Address", plus the protocol's settings (DMXNow: "DMX Universe", "Wifi Channel"), and "Signal Loss
 * Blackout Seconds": go dark after this long without a signal; 0 = hold the last value.
 *
 * Change the gadget class (and its header) to receive another protocol:
 *   DMXNowGadget  DMXNow (ESP-NOW) from a DMXNow transmitter
 *   SACNGadget    sACN (E1.31) over WiFi ("Wifi SSID" / "Wifi Passphrase" via BLE), or over
 *                    wired Ethernet on boards that have it
 *   RF24Gadget    nRF24L01-based wireless DMX transmitters ("Radio ID"; needs an nRF24L01 module)
 * and the board to the one you use (DMXGadget-boards.h). Each class's header needs only that
 * protocol's library; <DMXGadget.h> includes all of them.
 */
#include <DMXNowGadget.h>

#define LED_PIN  13   // any PWM-capable pin (Sparkle Motion Mini: GPIO 13 on the A0 pad)

#define PWM_BITS 13   // PWM resolution: finer steps than the default 8 bits, for smooth fades

DMXNowGadget gadget("Dimmer", DMXGADGET_BOARD_SPARKLE_MOTION_MINI);
DimmingCurve curve(2.2, PWM_BITS);   // gamma 2.2

void setup() {
  gadget.setup(gadget.signalLossBlackoutSeconds);
  analogWriteResolution(LED_PIN, PWM_BITS);
}

void loop() {
  gadget.loop();
  gadget.waitForNewValues();   // returns when a DMX value changes, or after 25 ms
  analogWrite(LED_PIN, curve.convertValue(gadget.getValue(gadget.dmxAddress.value())));
}
