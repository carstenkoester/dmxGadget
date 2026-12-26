// SPDX-License-Identifier: MPL-2.0
// This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0.
// If a copy of the MPL was not distributed with this file, You can obtain one at
// https://mozilla.org/MPL/2.0/.

// Compiled only when the protocol library is available, so that a sketch using another protocol
// builds without it (the Arduino IDE compiles every source file of a library).
#if __has_include(<sACN.h>)

#include "SACNGadget.h"

volatile unsigned long SACNGadget::_lastReceiveMillis = 0;
volatile unsigned long SACNGadget::_taskMillis = 0;
uint8_t SACNGadget::_dmxBuffer[DMXGADGET_SLOTS];
portMUX_TYPE SACNGadget::_bufferLock = portMUX_INITIALIZER_UNLOCKED;

WiFiUDP SACNGadget::sacn;
Receiver SACNGadget::recv(sacn);

unsigned long SACNGadget::rxCount = 0;
unsigned long SACNGadget::previousRxCount = 0;

SACNGadget::SACNGadget(const char* name, dmxgadget_board_t board, unsigned int led_count,
                       const char* sketchFile, const char* buildTime):
  DMXGadget(name, board, led_count, sketchFile, buildTime),
  universe("DMX Universe", DEFAULT_SACN_UNIVERSE, UNIVERSE_MIN, UNIVERSE_MAX),
  ssid("Wifi SSID", DEFAULT_SACN_SSID, SACN_SSID_LENGTH),
  passphrase("Wifi Passphrase", DEFAULT_SACN_PASSPHRASE, SACN_PASSPHRASE_LENGTH)
{
};

void SACNGadget::_setup(std::vector<BLEConfigItem*> userConfigItems)
{
  std::vector<BLEConfigItem*> extraConfigItems;
  if (!wired()) {
    extraConfigItems.push_back(&ssid);
    passphrase.setWriteOnly();   // can be set over BLE, not read back
    extraConfigItems.push_back(&passphrase);
  }
  extraConfigItems.push_back(&universe);
  extraConfigItems.insert(extraConfigItems.end(), userConfigItems.begin(), userConfigItems.end());
  DMXGadget::_setup(extraConfigItems);

  // Start the receiver
  if (wired()) {
    _ethernetBegin();
  } else {
    _wifiBegin();
  }

  recv.begin(universe.value());

  Serial.printf("Listening for data on DMX universe %d\n", universe.value());

  // Start the receive task
  _taskMillis = millis();
  xTaskCreatePinnedToCore(
    _startSACNReceiveThread, /* Function to implement the task */
    "sACN Receive Thread",   /* Name of the task */
    10000,                   /* Stack size in bytes */
    this,                    /* Task input parameter */
    0,                       /* Priority of the task */
    &_sACNReceiveTask,       /* Task handle. */
    0                        /* Core where the task should run */
  );

  Serial.printf("Waiting for source to lock and first DMX packets to arrive\n");
  while (!isLocked()) {
    _whileSearching(200);
    delay(25);
  }
  Serial.printf("Found source \"%s\"\n", recv.name());

  _signalNewValues();   // the first values are new to the sketch, whatever they are
};

void SACNGadget::_wifiBegin()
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
      _whileSearching(100);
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

void SACNGadget::_ethernetBegin()
{
  _eth = _board.eth.begin(_board.eth);
  if (_eth == nullptr) {
    Serial.printf("Ethernet failed to start (board definition \"%s\"; for internal MAC boards, build with the matching core board)\n", _board.display_name);
    fatalError(DMXGADGET_ERROR_ETHERNET);
  }

  // The driver keeps the link and DHCP going by itself; only wait for the first address.
  Serial.printf("Waiting for Ethernet link and DHCP address (MAC %s)\n", _eth->macAddress().c_str());
  while (!_eth->hasIP()) {
    _whileSearching(100);
    delay(50);
  }
  Serial.printf("Ethernet up, IP address %s\n", _eth->localIP().toString().c_str());
}

String SACNGadget::_networkStatus() const
{
  if (wired()) {
    if (_eth == nullptr) {
      return String("Ethernet not started");
    }
    return String("Ethernet ") + (_eth->linkUp() ? "up" : "down") + " " + _eth->localIP().toString();
  }
  return String("SSID \"") + ssid.value().c_str() + "\"";
}

void SACNGadget::loop()
{
  DMXGadget::loop();
  unsigned long currentMillis = millis();

  if (isLocked()) {
    _statusLED.breathe(1500);
  } else {
    _statusLED.blink(80);
  }

  if (statusSeconds > 0) {
    if (currentMillis > (previousMillis + (statusSeconds * 1000))) {
      unsigned int deltaMillis = currentMillis-previousMillis;

      Serial.printf("%s, sACN Univ %d, Addr %d, Source \"%s\", Locked %d, Rate %d, Uptime: %d, RxCount: %d (+%d, %.2f/sec), loop %d (+%d, %.2f/sec), cpu %s, bat %.2fV (%d%%), BLE act %d\n",
        _networkStatus().c_str(),
        universe.value(),
        dmxAddress.value(),
        recv.name(),
        isLocked(),
        recv.framerate(),
        currentMillis/1000,
        rxCount, rxCount-previousRxCount, ((float)(rxCount-previousRxCount)/deltaMillis*1000),
        outputLoopCount, outputLoopCount-previousOutputLoopCount, ((float)(outputLoopCount-previousOutputLoopCount)/deltaMillis*1000),
        _cpuLoad(),
        _getBatteryVolts(), _getBatteryChargeLevel(),
        config.active()
      );
      previousMillis = currentMillis;
      previousRxCount = rxCount;
      previousOutputLoopCount = outputLoopCount;
    }
  }
}

void SACNGadget::_receivedValues(unsigned int startAddress, unsigned int length, void* buffer) const
{
  portENTER_CRITICAL(&_bufferLock);
  dmxgadget_get_slots(_dmxBuffer, startAddress, length, buffer);
  portEXIT_CRITICAL(&_bufferLock);
}

bool SACNGadget::isHealthy() const
{
  // Read the task's time first: updated in between, it would be newer than "now", and the
  // difference would wrap to a huge number.
  unsigned long taskMillis = _taskMillis;
  return millis() - taskMillis < SACN_TASK_HUNG_MS;
}

void SACNGadget::_startSACNReceiveThread(void* _this)
{
  ((SACNGadget*)_this)->_sACNReceiveLoop();
}

void SACNGadget::_sACNReceiveLoop()
{
  static uint8_t packet[DMXGADGET_SLOTS];
  while(true) {
    _taskMillis = millis();
    if (recv.update()) {
      _lastReceiveMillis = millis();
      rxCount++;
      recv.dmx(packet);   // copies the 512 slots
      if (memcmp(_dmxBuffer, packet, sizeof(_dmxBuffer)) != 0) {   // only this task writes the buffer
        portENTER_CRITICAL(&_bufferLock);
        memcpy(_dmxBuffer, packet, sizeof(_dmxBuffer));
        portEXIT_CRITICAL(&_bufferLock);
        _signalNewValues();
      }
      // (When a source has been silent for 2.5 s, the library drops it and accepts a new one. The
      // last values stay in our buffer.)
    } else {
      // Nothing arrived: sleep one tick (1 ms) instead of polling the socket continuously,
      // which kept core 0 about half busy. lwIP queues packets that arrive meanwhile. (The
      // Arduino UDP class offers no way to wait for a packet.)
      vTaskDelay(1);
    }
  }
}

#endif
