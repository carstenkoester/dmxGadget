// SPDX-License-Identifier: MPL-2.0
// This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0.
// If a copy of the MPL was not distributed with this file, You can obtain one at
// https://mozilla.org/MPL/2.0/.

#include "dmxGadget-base.h"

// "path/to/neopixel.ino.cpp" -> "neopixel.ino" (the IDE and PlatformIO compile a sketch as .ino.cpp)
static std::string sketchName(const char* path)
{
  const char* base = path;
  for (const char* p = path; *p; p++) {
    if (*p == '/' || *p == '\\') {
      base = p + 1;
    }
  }
  std::string name(base);
  const std::string suffix = ".ino.cpp";
  if (name.size() > suffix.size() && name.compare(name.size() - suffix.size(), suffix.size(), suffix) == 0) {
    name.resize(name.size() - 4);
  }
  return name;
}

BLEConfig dmxGadget::config;
StatusLED dmxGadget::_statusLED;

dmxGadget::dmxGadget(const char* name, dmxgadget_board_t board, unsigned int led_count):
  strip(led_count, -1, NEOPIXEL_LED_CONFIG),
  dmxAddress("DMX Address", DEFAULT_DMX_SLOT, DMX_ADDRESS_MIN, DMX_ADDRESS_MAX)
{
  _ledCount = led_count;
  _appName = name;
  _board = board;

  if (_board.pins.battery_voltage >= 0) {
    battery = new Battery18650Stats(_board.pins.battery_voltage);
  }

  if ((_board.pins.neopixel_data >= 0) && (led_count > 0)) {
    strip.setPin(_board.pins.neopixel_data);
  }
};

void dmxGadget::_reconfigureWDT(unsigned int timeout, bool panic) {
  #if ESP_ARDUINO_VERSION_MAJOR == 3
  esp_task_wdt_config_t twdt_config = {
      .timeout_ms = timeout * 1000,
      .idle_core_mask = 0x03,    // Bitmask of all cores
      .trigger_panic = panic,
  };
  esp_task_wdt_reconfigure(&twdt_config);
#else
  if (panic) {
    esp_task_wdt_init(timeout, true);
  } else {
    esp_task_wdt_deinit();
  }
#endif  
}

void dmxGadget::setup(std::vector<BLEConfigItem*> additionalBLEConfigItems, const char* sketchFile, const char* buildTime)
{
  Serial.begin(115200);
  delay(500);
  Serial.printf("Starting up!\n");

  // Enable WDT and startus LED
  _reconfigureWDT(DEFAULT_SCAN_WDT_TIMEOUT);
  _statusLED.setup(_board.pins.status_led);

  // Start BLE Configuration
  config.begin(_appName.c_str());
  _applyBleTimeout();
  config.addItem(dmxAddress);

  for(typename std::vector<BLEConfigItem*>::iterator iter = additionalBLEConfigItems.begin(); iter != additionalBLEConfigItems.end(); ++iter) {
    config.addItem(**iter);
  }
  config.advertise();

  // Start the strip
  if ((_ledCount > 0) && (_board.pins.neopixel_data >= 0)) {
    Serial.printf("Initializing NeoPixel strip on pin %d for %d LEDs\n", _board.pins.neopixel_data, _ledCount);
    strip.begin();
    strip.show();
  } else {
    Serial.printf("NeoPixel strip is zero length or has no pin, not initializing. Len %d pin %d\n", _ledCount, _board.pins.neopixel_data);
  }

  // Power the NeoPixel circuit, if it requires an amplifier circuit to be enabled (eg. Adafruit PropMaker).
  // Pins are -1 when the board has none (dmxGadget-boards.h); 0 is a valid GPIO.
  if (_board.pins.neopixel_power >= 0) {
    pinMode(_board.pins.neopixel_power, OUTPUT);
    digitalWrite(_board.pins.neopixel_power, HIGH);
  }

  Serial.printf("Board type: %s\n", _board.display_name);
  Serial.printf("BLE name:   %s\n", config.getName().c_str());
  Serial.printf("Compiled from Sketch file %s on %s\n", sketchName(sketchFile).c_str(), buildTime);
  #if defined(ARDUINO_BOARD_NAME)
    Serial.printf("Arduino IDE board name: %s\n", ARDUINO_BOARD_NAME);
  #else
    Serial.println("Arduino IDE board name not known");
  #endif
}

// BLEConfig closes the window bleConfigDisableSeconds after config.begin(), but not while a
// client is connected. 0 closes it as soon as possible (BLEConfig's timeout 0 would keep it open).
void dmxGadget::_applyBleTimeout() {
  _bleTimeoutApplied = bleConfigDisableSeconds;
  config.setTimeout((bleConfigDisableSeconds > 0) ? bleConfigDisableSeconds : 1,
                    [] { Serial.printf("Disabling Bluetooth configuration\n"); });
}

void dmxGadget::loop() {
  if (bleConfigDisableSeconds != _bleTimeoutApplied) {
    _applyBleTimeout();   // changed at run time (e.g. a diagnostic sketch)
  }
  config.loop();            // closes the configuration window when its time is up

  outputLoopCount++;
}

void dmxGadget::fatalError(unsigned int error_code) {
  _reconfigureWDT(1, false);

  Serial.printf("FATAL ERROR: %d\n", error_code);
  _statusLED.error_blink(error_code);
  Serial.printf("Restarting...\n");
  ESP.restart();
}

void dmxGadget::onScan()
{
  _statusLED.blink(200);
}
