// SPDX-License-Identifier: MPL-2.0
// This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0.
// If a copy of the MPL was not distributed with this file, You can obtain one at
// https://mozilla.org/MPL/2.0/.

// DMXGadget receiving DMXNow (ESP-NOW) from a DMXNow transmitter.

#ifndef DMXNowGadget_h
#define DMXNowGadget_h

#include "DMXGadget-base.h"
#include <DMXNowReceiver.h>

// "Wifi Channel" DMXNOW_WIFI_CHANNEL_AUTO (0, the default) scans channels 1..13 for the transmitter at
// every boot; 1..13 fixes the channel. Default universe: DMXNOW_DEFAULT_UNIVERSE from DMXNow.h, the
// same as the DMXNow transmitter's.

#define DMXNOW_SIGNAL_LOSS_MS                  800   // three missed packets: transmitters send at least every 250 ms

class DMXNowGadget : public DMXGadget {
  public:
    DMXNowGadget(const char* name, dmxgadget_board_t board, unsigned int led_count = 0,
                 const char* sketchFile = __builtin_FILE(), const char* buildTime = __DATE__ " " __TIME__);

    void loop();

    unsigned long lastReceiveMillis() const override { return receiver.lastRxMillis(); };
    bool isHealthy() const override { return receiver.isHealthy(); };

    static void onReceive(bool changed);

    DMXNowReceiver receiver;
    BLEUIntConfigItem universe;
    BLEUIntConfigItem channel;

  protected:
    void _setup(std::vector<BLEConfigItem*> userConfigItems) override;

    uint8_t _receivedValue(unsigned int address) const override { return receiver.getValue(address); };
    void _receivedValues(unsigned int startAddress, unsigned int length, void* buffer) const override { receiver.getValues(startAddress, length, buffer); };
    unsigned long _signalLossMillis() const override { return DMXNOW_SIGNAL_LOSS_MS; };

    unsigned long previousRxCount = 0;
    unsigned long previousInvalid = 0;
    unsigned long previousSeqErrors = 0;
    unsigned long previousWrongUniverse = 0;
};

#endif
