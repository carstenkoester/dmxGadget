// SPDX-License-Identifier: MPL-2.0
// This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0.
// If a copy of the MPL was not distributed with this file, You can obtain one at
// https://mozilla.org/MPL/2.0/.

// Compiled only when the protocol library is available, so that a sketch using another protocol
// builds without it (the Arduino IDE compiles every source file of a library).
#if __has_include(<WirelessDMXReceiver.h>)

#include "RF24Gadget.h"

RF24Gadget::RF24Gadget(const char* name, dmxgadget_board_t board, unsigned int led_count,
                       const char* sketchFile, const char* buildTime):
  DMXGadget(name, board, led_count, sketchFile, buildTime),
  receiver(RF24_PIN_CE, RF24_PIN_CSN),
  wdmxID("Radio ID", DEFAULT_RF24_WDMX_ID, RF24_WDMX_ID_MIN, RF24_WDMX_ID_MAX)
{
};

void RF24Gadget::_setup(std::vector<BLEConfigItem*> userConfigItems)
{
  std::vector<BLEConfigItem*> extraConfigItems{
    &wdmxID
  };
  extraConfigItems.insert(extraConfigItems.end(), userConfigItems.begin(), userConfigItems.end());
  DMXGadget::_setup(extraConfigItems);

  // Start the receiver
  receiver.debug = true;
  receiver.onReceive([](bool changed) {
    if (changed) {
      _signalNewValues();
    }
  });
  if (!receiver.begin(static_cast<WirelessDMXID>(wdmxID.value()), [this] { _whileSearching(200); return true; })) {
    fatalError(DMXGADGET_ERROR_RADIO_MISSING);
  }

  _signalNewValues();   // the first values are new to the sketch, whatever they are
};

void RF24Gadget::loop()
{
  DMXGadget::loop();
  unsigned long currentMillis = millis();

  // If we have received data in the last 1.5 seconds, blink happily. Otherwise, blink fast.
  if (currentMillis < receiver.lastRxMillis()+1500) {
    _statusLED.breathe(1500);
  } else {
    _statusLED.blink(80);
  }

  if (statusSeconds > 0) {
    if (currentMillis > (previousMillis + (statusSeconds * 1000))) {
      unsigned int rxCount = receiver.rxCount();
      unsigned int rxInvalid = receiver.rxInvalid();
      unsigned int overruns = receiver.rxOverruns();
      unsigned int seqErrors = receiver.rxSeqErrors();

      unsigned int deltaMillis = currentMillis-previousMillis;

      Serial.printf("WDMX ID %d (cfg %d), chan %d, Addr %d, Uptime: %d, RxCount: %d (+%d, %.2f/sec), invalid %d (+%d, %.2f/sec, %.2f%%), overruns %d (+%d, %.2f/sec, %.2f%%), seq err %d (+%d, %.2f/sec, %.2f%%), loop %d (+%d, %.2f/sec), cpu %s, bat %.2fV (%d%%), BLE act %d\n",
        static_cast<int>(receiver.getId()),
        wdmxID.value(),
        receiver.getChannel(),
        dmxAddress.value(),
        currentMillis/1000,
        rxCount, rxCount-previousRxCount, ((float)(rxCount-previousRxCount)/deltaMillis*1000),
        rxInvalid, rxInvalid-previousInvalid, ((float)(rxInvalid-previousInvalid)/deltaMillis*1000), ((((float)(rxInvalid-previousInvalid)/(rxCount-previousRxCount))*100)),
        overruns, overruns-previousOverruns, ((float)(overruns-previousOverruns)/deltaMillis*1000), ((((float)(overruns-previousOverruns)/(rxCount-previousRxCount))*100)),
        seqErrors, seqErrors-previousSeqErrors, ((float)(seqErrors-previousSeqErrors)/deltaMillis*1000), ((((float)(seqErrors-previousSeqErrors)/(rxCount-previousRxCount))*100)),
        outputLoopCount, outputLoopCount-previousOutputLoopCount, ((float)(outputLoopCount-previousOutputLoopCount)/deltaMillis*1000),
        _cpuLoad(),
        _getBatteryVolts(), _getBatteryChargeLevel(),
        config.active()
      );
      previousMillis = currentMillis;
      previousRxCount = rxCount;
      previousInvalid = rxInvalid;
      previousOverruns = overruns;
      previousSeqErrors = seqErrors;
      previousOutputLoopCount = outputLoopCount;
    }
  }
}

#endif
