// SPDX-License-Identifier: MPL-2.0
// This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0.
// If a copy of the MPL was not distributed with this file, You can obtain one at
// https://mozilla.org/MPL/2.0/.

#include "DMXGadget-base.h"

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

BLEConfig DMXGadget::config;
StatusLED DMXGadget::_statusLED;
SemaphoreHandle_t DMXGadget::_newValues = xSemaphoreCreateBinary();

DMXGadget::DMXGadget(const char* name, dmxgadget_board_t board, unsigned int led_count, const char* sketchFile, const char* buildTime):
  strip(led_count, -1, NEOPIXEL_LED_CONFIG),
  dmxAddress("DMX Address", DEFAULT_DMX_SLOT, DMX_ADDRESS_MIN, DMX_ADDRESS_MAX),
  statusLedBrightness("Status LED Brightness", DEFAULT_STATUS_LED_BRIGHTNESS, 0, 100),
  signalLossBlackoutSeconds("Signal Loss Blackout Seconds", 0, 0, SIGNAL_LOSS_BLACKOUT_MAX)
{
  _ledCount = led_count;
  _appName = name;
  _sketchFile = sketchFile;
  _buildTime = buildTime;
  _board = board;

  if (_board.pins.battery_voltage >= 0) {
    battery = new Battery18650Stats(_board.pins.battery_voltage);
  }

  if ((_board.pins.neopixel_data >= 0) && (led_count > 0)) {
    strip.setPin(_board.pins.neopixel_data);
  }
};

// The task watchdog belongs to DMXGadget alone: the receiver libraries don't use it. It restarts the
// gadget when loop() (or, in setup(), the search) stops running, or when a task keeps a core so
// busy that its idle task never runs.
void DMXGadget::_startWatchdog() {
  if (watchdogSeconds == 0) {
    return;
  }
  esp_task_wdt_config_t twdt_config = {
      .timeout_ms = watchdogSeconds * 1000,
      .idle_core_mask = 0x03,    // Bitmask of all cores
      .trigger_panic = true,
  };
  esp_task_wdt_reconfigure(&twdt_config);
  if (esp_task_wdt_add_user("DMXGadget", &_watchdogUser) != ESP_OK) {
    Serial.printf("Could not start the watchdog\n");
    _watchdogUser = nullptr;
  }
}

void DMXGadget::_feedWatchdog() {
  if (_watchdogUser != nullptr) {
    esp_task_wdt_reset_user(_watchdogUser);
  }
}

void DMXGadget::_setup(std::vector<BLEConfigItem*> configItems)
{
  Serial.begin(115200);
  delay(500);
  Serial.printf("Starting up!\n");

  // Enable WDT and status LED
  _startWatchdog();
  _statusLED.setup(_board.pins.status_led);

  // Start BLE Configuration
  config.begin(_appName.c_str());
  _applyBleTimeout();
  config.addItem(dmxAddress);
  if ((_ledCount > 0) && (maxLedCount > 0)) {
    _ledCountItem = new BLEUIntConfigItem("LED Count", _ledCount, 1, max(maxLedCount, _ledCount));
    config.addItem(*_ledCountItem);
    _ledCount = _ledCountItem->value();
    strip.updateLength(_ledCount);
  }

  for (BLEConfigItem* item : configItems) {
    config.addItem(*item);
  }
  config.addItem(statusLedBrightness);
  _statusLED.setBrightness(statusLedBrightness.value());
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
  // Pins are -1 when the board has none (DMXGadget-boards.h); 0 is a valid GPIO.
  if (_board.pins.neopixel_power >= 0) {
    pinMode(_board.pins.neopixel_power, OUTPUT);
    digitalWrite(_board.pins.neopixel_power, HIGH);
  }

  Serial.printf("Board type: %s\n", _board.display_name);
  Serial.printf("BLE name:   %s\n", config.getName().c_str());
  Serial.printf("Compiled from Sketch file %s on %s\n", sketchName(_sketchFile).c_str(), _buildTime);
  #if defined(ARDUINO_BOARD_NAME)
    Serial.printf("Arduino IDE board name: %s\n", ARDUINO_BOARD_NAME);
  #else
    Serial.println("Arduino IDE board name not known");
  #endif
}

// BLEConfig closes the window bleConfigDisableSeconds after config.begin(), but not while a
// client is connected. 0 closes it as soon as possible (BLEConfig's timeout 0 would keep it open).
void DMXGadget::_applyBleTimeout() {
  _bleTimeoutApplied = bleConfigDisableSeconds;
  config.setTimeout((bleConfigDisableSeconds > 0) ? bleConfigDisableSeconds : 1,
                    [] { Serial.printf("Disabling Bluetooth configuration\n"); });
}

void DMXGadget::_signalNewValues() {
  xSemaphoreGive(_newValues);   // a signal that is already pending stays one signal
}

bool DMXGadget::waitForNewValues(unsigned int timeoutMs) {
  return xSemaphoreTake(_newValues, pdMS_TO_TICKS(timeoutMs)) == pdTRUE;
}

void DMXGadget::getValues(unsigned int startAddress, unsigned int length, void* buffer) const {
  if (_blackout) {
    memset(buffer, 0, length);
  } else {
    _receivedValues(startAddress, length, buffer);
  }
}

unsigned long DMXGadget::_silentMillis() const {
  // Read the time of the last packet first: one that arrives in between would be newer than "now",
  // and the difference would wrap to a huge number.
  unsigned long last = lastReceiveMillis();
  return millis() - last;
}

void DMXGadget::_checkSignal() {
  bool blackout = false;
  if (signalLossBlackoutSeconds.value() > 0) {
    // not before the signal counts as lost: sources send about once a second when nothing changes (sACN)
    blackout = _silentMillis() > max(signalLossBlackoutSeconds.value() * 1000UL, _signalLossMillis());
  }
  if (blackout != _blackout) {
    Serial.printf(blackout ? "No signal: blackout\n" : "Signal is back\n");
    _blackout = blackout;
    _signalNewValues();
  }
}

void DMXGadget::loop() {
  _feedWatchdog();
  if (!isHealthy()) {
    Serial.printf("The receiver has a fault: restarting\n");
    Serial.flush();
    ESP.restart();
  }
  _checkSignal();

  if (bleConfigDisableSeconds != _bleTimeoutApplied) {
    _applyBleTimeout();   // changed at run time (e.g. a diagnostic sketch)
  }
  config.loop();            // closes the configuration window when its time is up
  _statusLED.setBrightness(statusLedBrightness.value());   // a change over BLE applies at once

  outputLoopCount++;
}

const char* DMXGadget::_cpuLoad() {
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

void DMXGadget::fatalError(unsigned int error_code) {
  _feedWatchdog();   // the blinking takes less than the watchdog's default time

  Serial.printf("FATAL ERROR: %d\n", error_code);
  _statusLED.errorBlink(error_code);
  Serial.printf("Restarting...\n");
  ESP.restart();
}

void DMXGadget::_whileSearching(unsigned int blinkMillis)
{
  _feedWatchdog();
  _statusLED.blink(blinkMillis);
  if (config.getConnectionCount() > 0 && !config.connected()) {
    Serial.printf("Bluetooth client disconnected while searching: restarting, to use its settings\n");
    Serial.flush();
    ESP.restart();
  }
}

