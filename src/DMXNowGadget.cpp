// SPDX-License-Identifier: MPL-2.0
// This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0.
// If a copy of the MPL was not distributed with this file, You can obtain one at
// https://mozilla.org/MPL/2.0/.

// Compiled only when the protocol library is available, so that a sketch using another protocol
// builds without it (the Arduino IDE compiles every source file of a library).
#if __has_include(<DMXNowReceiver.h>)

#include "DMXNowGadget.h"

DMXNowGadget::DMXNowGadget(const char* name, dmxgadget_board_t board, unsigned int led_count,
                           const char* sketchFile, const char* buildTime):
  DMXGadget(name, board, led_count, sketchFile, buildTime),
  receiver(),
  universe("DMX Universe", DMXNOW_DEFAULT_UNIVERSE, UNIVERSE_MIN, UNIVERSE_MAX),
  channel("Wifi Channel", DMXNOW_WIFI_CHANNEL_AUTO, DMXNOW_WIFI_CHANNEL_AUTO, WIFI_CHANNEL_MAX)
{
};

void DMXNowGadget::onReceive(bool changed)
{
  if (changed) {
    _signalNewValues();
  }
}

void DMXNowGadget::_setup(std::vector<BLEConfigItem*> userConfigItems)
{
  std::vector<BLEConfigItem*> extraConfigItems{
    &channel,
    &universe
  };
  extraConfigItems.insert(extraConfigItems.end(), userConfigItems.begin(), userConfigItems.end());
  DMXGadget::_setup(extraConfigItems);

  // Start the receiver
  receiver.debug = true;
  Serial.printf("Waiting for receiver to lock on a transmitter\n");
  receiver.onReceive(onReceive);
  if (!receiver.begin(channel.value(), universe.value(), [this] { _whileSearching(200); return true; })) {
    fatalError(DMXGADGET_ERROR_RADIO_MISSING);
  }
  Serial.printf("Found transmitter\n");
  _signalNewValues();   // the first values are new to the sketch, whatever they are
};

void DMXNowGadget::loop()
{
  DMXGadget::loop();
  unsigned long currentMillis = millis();

  // If we have received data in the last 3.5 seconds, blink happily. Otherwise, blink fast.
  if (currentMillis < receiver.lastRxMillis()+3500) {
    _statusLED.breathe(1500);
  } else {
    _statusLED.blink(80);
  }

  if (statusSeconds > 0) {
    if (currentMillis > (previousMillis + (statusSeconds * 1000))) {
      unsigned long rxCount = receiver.rxCount();
      unsigned long rxInvalid = receiver.rxInvalid();
      unsigned long seqErrors = receiver.rxSeqErrors();
      unsigned long wrongUniverse = receiver.rxWrongUniverse();

      unsigned int deltaMillis = currentMillis-previousMillis;
      const uint8_t* xmtr_mac = receiver.getXmtr();

      Serial.printf("DMXNow Channel %d%s, Univ %d, Addr %d, Lock %d, Xmtr %02x:%02x:%02x:%02x:%02x:%02x, RSSI %d, Uptime: %d, RxCount: %d (+%d, %.2f/sec), invalid %d (+%d, %.2f/sec, %.2f%%), seq err %d (+%d, %.2f/sec, %.2f%%), wrong univ %d (+%d, %.2f/sec, %.2f%%), loop %d (+%d, %.2f/sec), cpu %s, bat %.2fV (%d%%), BLE act %d\n",
        receiver.wifiChannel, (channel.value() == DMXNOW_WIFI_CHANNEL_AUTO) ? " (auto)" : "",
        universe.value(),
        dmxAddress.value(),
        receiver.isLocked(),
        xmtr_mac[0], xmtr_mac[1], xmtr_mac[2], xmtr_mac[3], xmtr_mac[4], xmtr_mac[5],
        receiver.rssi(),
        currentMillis/1000,
        rxCount, rxCount-previousRxCount, ((float)(rxCount-previousRxCount)/deltaMillis*1000),
        rxInvalid, rxInvalid-previousInvalid, ((float)(rxInvalid-previousInvalid)/deltaMillis*1000), ((((float)(rxInvalid-previousInvalid)/(rxCount-previousRxCount))*100)),
        seqErrors, seqErrors-previousSeqErrors, ((float)(seqErrors-previousSeqErrors)/deltaMillis*1000), ((((float)(seqErrors-previousSeqErrors)/(rxCount-previousRxCount))*100)),
        wrongUniverse, wrongUniverse-previousWrongUniverse, ((float)(wrongUniverse-previousWrongUniverse)/deltaMillis*1000), ((((float)(wrongUniverse-previousWrongUniverse)/(rxCount-previousRxCount))*100)),
        outputLoopCount, outputLoopCount-previousOutputLoopCount, ((float)(outputLoopCount-previousOutputLoopCount)/deltaMillis*1000),
        _cpuLoad(),
        _getBatteryVolts(), _getBatteryChargeLevel(),
        config.active()
      );
      previousMillis = currentMillis;
      previousRxCount = rxCount;
      previousInvalid = rxInvalid;
      previousSeqErrors = seqErrors;
      previousWrongUniverse = wrongUniverse;
      previousOutputLoopCount = outputLoopCount;
    }
  }
}

#endif
