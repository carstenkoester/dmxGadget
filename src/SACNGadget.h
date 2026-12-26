// SPDX-License-Identifier: MPL-2.0
// This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0.
// If a copy of the MPL was not distributed with this file, You can obtain one at
// https://mozilla.org/MPL/2.0/.

// DMXGadget receiving sACN (E1.31) over WiFi, or over wired Ethernet on boards that have it.

#ifndef SACNGadget_h
#define SACNGadget_h

#include "DMXGadget-base.h"
#include <sACN.h>
#include <WiFi.h>
#include <WiFiUdp.h>

#define DEFAULT_SACN_UNIVERSE                    1
#define DEFAULT_SACN_SSID              "Change Me"
#define DEFAULT_SACN_PASSPHRASE        "Change Me"

#define SACN_SIGNAL_LOSS_MS                   2500   // the standard's time-out, also in the sACN library: sources may send only
                                                     //   about once a second while nothing changes
#define SACN_TASK_HUNG_MS                     5000   // isHealthy(): the receive task passes its loop every 1 ms

#define SACN_SSID_LENGTH                        32
#define SACN_PASSPHRASE_LENGTH                  63   // WPA2/WPA3 passphrases: 8..63 characters

class SACNGadget : public DMXGadget {
  public:
    SACNGadget(const char* name, dmxgadget_board_t board, unsigned int led_count = 0,
               const char* sketchFile = __builtin_FILE(), const char* buildTime = __DATE__ " " __TIME__);

    void loop();

    unsigned long lastReceiveMillis() const override { return _lastReceiveMillis; };
    // False if the receive task has stopped running. There is no useful check for the WiFi and
    // Ethernet hardware, and an unplugged cable is not a fault.
    bool isHealthy() const override;

    const bool isLocked() const { return((recv.name()[0] != '\0') && (rxCount > 3)); }; // Wait for at least three valid packets before declaring victory

    BLEUIntConfigItem universe;
    BLEStringConfigItem ssid;        // WiFi only: not offered over BLE on boards with Ethernet
    BLEStringConfigItem passphrase;  // WiFi only

    // True if the board receives sACN over wired Ethernet (board definition), else WiFi.
    bool wired() const { return _board.eth.begin != nullptr; };
    // The gadget's IP address (Ethernet or WiFi).
    IPAddress localIP() const { return wired() ? (_eth ? _eth->localIP() : IPAddress()) : WiFi.localIP(); };

    static WiFiUDP sacn;             // NetworkUDP: works over WiFi and Ethernet alike
    static Receiver recv;

  protected:
    void _setup(std::vector<BLEConfigItem*> userConfigItems) override;

    uint8_t _receivedValue(unsigned int address) const override { return dmxgadget_get_slot(_dmxBuffer, address); };
    // Copies slots that all come from the same sACN packet: the receive task (core 0) cannot
    // update the buffer while this copies.
    void _receivedValues(unsigned int startAddress, unsigned int length, void* buffer) const override;
    unsigned long _signalLossMillis() const override { return SACN_SIGNAL_LOSS_MS; };

    static unsigned long rxCount;
    static unsigned long previousRxCount;

    static volatile unsigned long _lastReceiveMillis;
    static volatile unsigned long _taskMillis;    // when the receive task was last seen running
    static uint8_t _dmxBuffer[DMXGADGET_SLOTS];   // copy of the last packet's slots
    static portMUX_TYPE _bufferLock;              // receive task (writes) vs. getValues() (reads)

    TaskHandle_t _sACNReceiveTask;
    void _wifiBegin();
    void _ethernetBegin();
    NetworkInterface* _eth = nullptr;
    String _networkStatus() const;
    static void _startSACNReceiveThread(void*);
    void _sACNReceiveLoop();    
};

#endif
