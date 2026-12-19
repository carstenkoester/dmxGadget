// SPDX-License-Identifier: MPL-2.0
// This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0.
// If a copy of the MPL was not distributed with this file, You can obtain one at
// https://mozilla.org/MPL/2.0/.

// The dmxGadget base class: board, status LED, BLE configuration, watchdog, battery. Each
// protocol's gadget class has its own header (DmxNowDmxGadget.h, sACNDmxGadget.h,
// rf24DmxGadget.h), which needs only that protocol's library.

#ifndef dmxGadget_base_h
#define dmxGadget_base_h

#include <string>
#include <vector>
#include <esp_task_wdt.h>

#include <Adafruit_NeoPixel.h>
#include <BLEConfig.h>
#include <Battery18650Stats.h>

#include "StatusLED.h"

#include "dmxGadget-boards.h"
#include "dmxGadget-slots.h"


#define DEFAULT_SCAN_WDT_TIMEOUT               120   // 2 Minute watchdog timeout during scan phase
#define DEFAULT_RECEIVE_LOOP_WDT_TIMEOUT        20   // 30-second watchdog timeout after we've locked on a receiver

#define DEFAULT_BLE_CONFIG_DISABLE_SECONDS      60   // Disable BLE configuration after one minute uptime
#define DEFAULT_STATUS_SECONDS                   5   // Print status update every n seconds. Set to zero to disable.
#define DEFAULT_DMX_SLOT                         1
// Upper limit of the "LED Count" setting (gadget.maxLedCount, may be raised before setup()).
// Sending one pixel takes ~30 us: 750 pixels take ~22.5 ms, ~44 updates per second, about the
// rate of a full DMX universe. Longer strips cannot follow every DMX frame.
#define DEFAULT_MAX_LED_COUNT                  750

// Valid ranges for the BLE configuration items. Writes outside these are rejected, and a stored
// value outside them falls back to the default (BLEUIntConfigItem min/max; needs a BLEConfig with
// range support).
#define DMX_ADDRESS_MIN                          1
#define DMX_ADDRESS_MAX                        512
#define UNIVERSE_MIN                             1   // sACN (E1.31) universes 1..63999; DMXNow
#define UNIVERSE_MAX                         63999   //   reserves 64000..65535 the same way
#define WIFI_CHANNEL_MIN                         1   // 2.4 GHz channels 1..13 (14 would need the
#define WIFI_CHANNEL_MAX                        13   //   WiFi country set to JP)

#define NEOPIXEL_LED_CONFIG   NEO_RGB + NEO_KHZ800   // NEO_GRB / NEO_RGB / NEO_RGBW


class dmxGadget
{
  public:
    dmxGadget(const char* name, dmxgadget_board_t board, unsigned int led_count = 0);
    // sketchFile and buildTime default to the caller's file and compile time (the defaults are
    // evaluated in the sketch), for the startup banner. Sketches don't pass them.
    void setup(std::vector<BLEConfigItem*> additionalBLEConfigItems, const char* sketchFile, const char* buildTime);
    void loop();

    virtual uint8_t getValue(unsigned int address) const = 0;
    virtual void getValues(unsigned int startAddress, unsigned int length, void* buffer) const = 0;
    virtual unsigned long last_receive_millis() const = 0;

    void fatalError(unsigned int error_code);

    static BLEConfig config;
    Adafruit_NeoPixel strip;
    Battery18650Stats* battery = nullptr;

    BLEUIntConfigItem dmxAddress;

    unsigned int bleConfigDisableSeconds = DEFAULT_BLE_CONFIG_DISABLE_SECONDS;
    unsigned int statusSeconds = DEFAULT_STATUS_SECONDS;
    // Upper limit of the "LED Count" setting; set before setup(). 0: no "LED Count" setting, the
    // strip keeps the count given to the constructor (for sketches laid out per pixel).
    unsigned int maxLedCount = DEFAULT_MAX_LED_COUNT;

    dmxgadget_board_t _board;

  protected:
    static void onScan();                                         // Callback to be called during network search or channel scan
    void _reconfigureWDT(unsigned int timeout, bool panic = true);  

    unsigned int _ledCount;
    // "LED Count" setting: only for gadgets constructed with a LED count (that count is its
    // default) and maxLedCount > 0, created in setup() once maxLedCount is known. Read at setup(): a change over BLE
    // applies after the next restart. Sketches use strip.numPixels().
    BLEUIntConfigItem* _ledCountItem = nullptr;

    static StatusLED _statusLED;

    unsigned long outputLoopCount = 0;
    unsigned long previousMillis = 0;
    unsigned long previousOutputLoopCount = 0;

    float _getBatteryVolts() { return (battery ? battery->getBatteryVolts() : 0.0); };
    unsigned int _getBatteryChargeLevel() { return(battery ? battery->getBatteryChargeLevel() : 0); };

    std::string _appName;
};

#endif
