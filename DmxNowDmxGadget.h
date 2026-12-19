// SPDX-License-Identifier: MPL-2.0
// This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0.
// If a copy of the MPL was not distributed with this file, You can obtain one at
// https://mozilla.org/MPL/2.0/.

// dmxGadget receiving DMXNow (ESP-NOW) from a DMXNow transmitter.

#ifndef DmxNowDmxGadget_h
#define DmxNowDmxGadget_h

#include "dmxGadget-base.h"
#include <DMXNow_Receiver.h>
#include <WiFi.h>

// "Wifi Channel" 0 (the default) scans channels 1..13 for the transmitter at every boot; 1..13
// fixes the channel. Default universe: DMXNOW_DEFAULT_UNIVERSE from DMXNow.h, the same as the
// DMXNow transmitter's.
#define DMXNOW_WIFI_CHANNEL_AUTO                 0

class DmxNowDmxGadget : public dmxGadget {
  public:
    DmxNowDmxGadget(const char* name, dmxgadget_board_t board, unsigned int led_count = 0);

    void setup(std::vector<BLEConfigItem*> userConfigItems = {},
               const char* sketchFile = __builtin_FILE(), const char* buildTime = __DATE__ " " __TIME__);
    void loop();

    uint8_t getValue(unsigned int address) const { return receiver.getValue(address); };
    void getValues(unsigned int startAddress, unsigned int length, void* buffer) const { receiver.getValues(startAddress, length, buffer); };
    unsigned long last_receive_millis() const { return _last_receive_millis; };

    static void onReceive();

    DMXNow_Receiver receiver;
    BLEUIntConfigItem universe;
    BLEUIntConfigItem channel;

  protected:
    unsigned long previousRxCount = 0;
    unsigned long previousInvalid = 0;
    unsigned long previousOverruns = 0;
    unsigned long previousSeqErrors = 0;
    unsigned long previousWrongUniverse = 0;

    static unsigned long _last_receive_millis;
};

#endif
