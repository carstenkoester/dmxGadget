// SPDX-License-Identifier: 0BSD
// Example code: use, copy and change it freely, no conditions (see examples/LICENSE).

/*
 * DMXGadget NeoPixel colour: a NeoPixel strip shows one colour from three DMX channels
 * (red, green, blue starting at the configured DMX address).
 *
 * The strip is on the board's NeoPixel data pin (DMXGadget-boards.h); DMXGadget sets it up
 * (gadget.strip is an Adafruit_NeoPixel). Pixel order: NEOPIXEL_LED_CONFIG in DMXGadget-base.h.
 * Configurable over Bluetooth LE for 60 s after power-up as "Color-xxxxxx".
 */
#include <DMXNowGadget.h>   // or SACNGadget.h / RF24Gadget.h (see the Dimmer example)

#define LED_COUNT  30   // default of the "LED Count" setting (BLE)

DMXNowGadget gadget("Color", DMXGADGET_BOARD_SPARKLE_MOTION_MINI, LED_COUNT);

void setup() {
  gadget.setup(gadget.signalLossBlackoutSeconds);
}

void loop() {
  uint8_t rgb[3];

  gadget.loop();
  gadget.waitForNewValues();   // returns when a DMX value changes, or after 25 ms
  gadget.getValues(gadget.dmxAddress.value(), sizeof(rgb), rgb);
  gadget.strip.fill(gadget.strip.Color(rgb[0], rgb[1], rgb[2]));
  gadget.strip.show();
}
