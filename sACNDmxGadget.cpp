// SPDX-License-Identifier: MPL-2.0
// This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0.
// If a copy of the MPL was not distributed with this file, You can obtain one at
// https://mozilla.org/MPL/2.0/.

// Compiled only when the protocol library is available, so that a sketch using another protocol
// builds without it (the Arduino IDE compiles every source file of a library).
#if __has_include(<sACN.h>)

#include "sACNDmxGadget.h"

unsigned long sACNDmxGadget::_last_receive_millis = 0;
uint8_t* sACNDmxGadget::_dmxBuffer = nullptr;

WiFiUDP sACNDmxGadget::sacn;
Receiver sACNDmxGadget::recv(sacn);

unsigned long sACNDmxGadget::rxCount = 0;
unsigned long sACNDmxGadget::previousRxCount = 0;

sACNDmxGadget::sACNDmxGadget(const char* name, dmxgadget_board_t board, unsigned int led_count):
  dmxGadget(name, board, led_count),
  universe("DMX Universe", DEFAULT_SACN_UNIVERSE, UNIVERSE_MIN, UNIVERSE_MAX),
  ssid("Wifi SSID", DEFAULT_SACN_SSID, SACN_SSID_LENGTH),
  passphrase("Wifi Passphrase", DEFAULT_SACN_PASSPHRASE, SACN_PASSPHRASE_LENGTH)
{
};

void sACNDmxGadget::setup(std::vector<BLEConfigItem*> userConfigItems, const char* sketchFile, const char* buildTime)
{
  std::vector<BLEConfigItem*> extraConfigItems;
  if (!wired()) {
    extraConfigItems.push_back(&ssid);
    passphrase.setWriteOnly();   // can be set over BLE, not read back
    extraConfigItems.push_back(&passphrase);
  }
  extraConfigItems.push_back(&universe);
  extraConfigItems.insert(extraConfigItems.end(), userConfigItems.begin(), userConfigItems.end());
  dmxGadget::setup(extraConfigItems, sketchFile, buildTime);

  // Start the receiver
  if (wired()) {
    _ethernetBegin();
  } else {
    _wifiBegin();
  }

  _dmxBuffer = recv.dmx();

  recv.begin(universe.value());

  Serial.printf("Listening for data on DMX universe %d\n", universe.value());

  _reconfigureWDT(DEFAULT_RECEIVE_LOOP_WDT_TIMEOUT);

  // Start the output task
  xTaskCreatePinnedToCore(
    _startSACNReceiveThread, /* Function to implement the task */
    "sACN Receive Thread",   /* Name of the task */
    10000,                   /* Stack size in words */
    this,                    /* Task input parameter */
    0,                       /* Priority of the task */
    &_sACNReceiveTask,       /* Task handle. */
    0                        /* Core where the task should run */
  );
  esp_task_wdt_add_user("sACN_Receiver", &wdt_handle);

  Serial.printf("Waiting for source to lock and first DMX packets to arrive\n");
  while (!isLocked()) {
    _statusLED.blink(200);
    delay(25);
  }
};

void sACNDmxGadget::_wifiBegin()
{
  WiFi.mode(WIFI_STA);
  // No modem sleep: with it, the AP buffers frames for the sleeping station. Measured on the
  // bench: rare ~200 ms stalls and ~0.1% loss with it, none without. DMXNow does the same.
  if (!WiFi.setSleep(WIFI_PS_NONE)) {
    Serial.printf("Could not disable WiFi modem sleep\n");
  }

  while(WiFi.status() != WL_CONNECTED) {
    unsigned int waitCount = 0;
    Serial.printf("Connecting to WiFi SSID \"%s\"", ssid.value().c_str());
    WiFi.begin(ssid.value().c_str(), passphrase.value().c_str());

    while ((WiFi.status() != WL_CONNECTED) && (waitCount < 600)) {
      _statusLED.blink(100);
      delay(50);
      waitCount++;
    }
    Serial.printf("\n");

    if (WiFi.status() == WL_CONNECTED) {
      Serial.printf("Connected to WiFi SSID \"%s\" with IP address %s\n", ssid.value().c_str(), WiFi.localIP().toString().c_str());
    } else {
      Serial.printf("Timed out; starting over\n");
      // Abort the pending attempt first: while the station is still connecting, the IDF refuses
      // a new config ("sta is connecting, cannot set config"), so credentials changed over BLE
      // in the meantime would only take effect after a reboot.
      WiFi.disconnect();
    }
  }
}

void sACNDmxGadget::_ethernetBegin()
{
  _eth = _board.eth.begin(_board.eth);
  if (_eth == nullptr) {
    Serial.printf("Ethernet failed to start (board definition \"%s\"; for internal MAC boards, build with the matching core board)\n", _board.display_name);
    while (true) {
      _statusLED.blink(50);
      delay(25);
    }
  }

  // The driver keeps the link and DHCP going by itself; only wait for the first address.
  Serial.printf("Waiting for Ethernet link and DHCP address (MAC %s)\n", _eth->macAddress().c_str());
  while (!_eth->hasIP()) {
    _statusLED.blink(100);
    delay(50);
  }
  Serial.printf("Ethernet up, IP address %s\n", _eth->localIP().toString().c_str());
}

String sACNDmxGadget::_networkStatus() const
{
  if (wired()) {
    if (_eth == nullptr) {
      return String("Ethernet not started");
    }
    return String("Ethernet ") + (_eth->linkUp() ? "up" : "down") + " " + _eth->localIP().toString();
  }
  return String("SSID \"") + ssid.value().c_str() + "\"";
}

void sACNDmxGadget::loop()
{
  dmxGadget::loop();
  unsigned long currentMillis = millis();

  if (isLocked()) {
    _statusLED.breathe(1500);
  } else {
    _statusLED.blink(80);
  }

  if (statusSeconds > 0) {
    if (currentMillis > (previousMillis + (statusSeconds * 1000))) {
      unsigned int deltaMillis = currentMillis-previousMillis;

      Serial.printf("%s, sACN Univ %d, Addr %d, Source \"%s\", Locked %d, Rate %d, Uptime: %d, RxCount: %d (+%d, %.2f/sec), loop %d (+%d, %.2f/sec), bat %.2fV (%d%%), BLE act %d\n",
        _networkStatus().c_str(),
        universe.value(),
        dmxAddress.value(),
        recv.name(),
        isLocked(),
        recv.framerate(),
        currentMillis/1000,
        rxCount, rxCount-previousRxCount, ((float)(rxCount-previousRxCount)/deltaMillis*1000),
        outputLoopCount, outputLoopCount-previousOutputLoopCount, ((float)(outputLoopCount-previousOutputLoopCount)/deltaMillis*1000),
        _getBatteryVolts(), _getBatteryChargeLevel(),
        config.active()
      );
      previousMillis = currentMillis;
      previousRxCount = rxCount;
      previousOutputLoopCount = outputLoopCount;
    }
  }
}

void sACNDmxGadget::_startSACNReceiveThread(void* _this)
{
  ((sACNDmxGadget*)_this)->_sACNReceiveLoop();
}

void sACNDmxGadget::_sACNReceiveLoop()
{
  while(true) {
    if (recv.update()) {
      _last_receive_millis = millis();
      rxCount++;
      _dmxBuffer = recv.dmx(); // Not sure if this pointer ever changes or if we could do that one in setup and be done with it?
      esp_task_wdt_reset_user(wdt_handle);
    }
  }
}

#endif
