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

void dmxGadget::loop() {
  config.loop();

  outputLoopCount++;
  unsigned long currentMillis = millis();

  if ((currentMillis > (bleConfigDisableSeconds * 1000)) && (config.active() && !(config.connected()))) {
    Serial.printf("Disabling Bluetooth configuration\n");
    config.end();
  }
}

const char* dmxGadget::_cpuLoad() {
#if CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS
  // The idle task's run time over the elapsed time, on the run-time statistics clock. 32-bit
  // counters wrap (every ~71 minutes at 1 MHz); unsigned differences stay right as long as
  // the status interval is shorter than that.
  uint32_t now = (uint32_t)portGET_RUN_TIME_COUNTER_VALUE();
  uint32_t elapsed = now - _cpuTimePrev;
  char* out = _cpuLoadText;
  size_t left = sizeof(_cpuLoadText);
  for (int core = 0; core < portNUM_PROCESSORS; core++) {
    uint32_t idle = (uint32_t)ulTaskGetIdleRunTimeCounterForCore(core);
    uint32_t idleDelta = idle - _cpuIdlePrev[core];
    _cpuIdlePrev[core] = idle;
    unsigned int load = 0;
    if (elapsed > 0 && idleDelta < elapsed) {
      load = (unsigned int)(100 - (uint64_t)idleDelta * 100 / elapsed);
    }
    int n = snprintf(out, left, "%s%u%%", core ? "/" : "", load);
    if (n < 0 || (size_t)n >= left) {
      break;
    }
    out += n;
    left -= n;
  }
  _cpuTimePrev = now;
  return _cpuLoadText;
#else
  return "n/a";
#endif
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
