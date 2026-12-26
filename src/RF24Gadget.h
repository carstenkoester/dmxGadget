// SPDX-License-Identifier: MPL-2.0
// This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0.
// If a copy of the MPL was not distributed with this file, You can obtain one at
// https://mozilla.org/MPL/2.0/.

// DMXGadget receiving wireless DMX from nRF24L01-based transmitters (WirelessDMXReceiver).

#ifndef RF24Gadget_h
#define RF24Gadget_h

#include "DMXGadget-base.h"
#include <WirelessDMXReceiver.h>

#define DEFAULT_RF24_WDMX_ID                     0   // WirelessDMXID::Auto
#define RF24_WDMX_ID_MIN                         0   // WirelessDMXID::Auto
#define RF24_WDMX_ID_MAX                         7   // WirelessDMXID::White

#define RF24_SIGNAL_LOSS_MS                    800   // transmitters repeat the universe about 28 times a second

#define RF24_PIN_CE                             25   // GPIO connected to nRF24L01 CE pin (module pin 3)
#define RF24_PIN_CSN                             4   // GPIO connected to nRF24L01 CSN pin (module pin 4)

class RF24Gadget : public DMXGadget {
  public:
    RF24Gadget(const char* name, dmxgadget_board_t board, unsigned int led_count = 0,
               const char* sketchFile = __builtin_FILE(), const char* buildTime = __DATE__ " " __TIME__);

    void loop();

    unsigned long lastReceiveMillis() const override { return receiver.lastRxMillis(); };
    bool isHealthy() const override { return receiver.isHealthy(); };

    WirelessDMXReceiver receiver;
    BLEUIntConfigItem wdmxID;

  protected:
    void _setup(std::vector<BLEConfigItem*> userConfigItems) override;

    uint8_t _receivedValue(unsigned int address) const override { return receiver.getValue(address); };
    void _receivedValues(unsigned int startAddress, unsigned int length, void* buffer) const override { receiver.getValues(startAddress, length, buffer); };
    unsigned long _signalLossMillis() const override { return RF24_SIGNAL_LOSS_MS; };

    unsigned long previousRxCount = 0;
    unsigned long previousInvalid = 0;
    unsigned long previousOverruns = 0;
    unsigned long previousSeqErrors = 0;
};

#endif
