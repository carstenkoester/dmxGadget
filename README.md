# dmxGadget

Small DMX-controlled ESP32 props and costume pieces for theater (LED candles, flame bulbs,
NeoPixel strips, ...), with everything except the output handled by the library.

A dmxGadget sketch only drives its outputs. Receiving DMX wirelessly, configuration, status
indication, the watchdog and battery monitoring are done for it:

```cpp
#include <DmxNowDmxGadget.h>

DmxNowDmxGadget gadget("Candle", DMXGADGET_BOARD_SPARKLE_MOTION_MINI);

void setup() { gadget.setup(); }

void loop() {
  gadget.loop();
  analogWrite(LED_PIN, gadget.getValue(gadget.dmxAddress.value()));
}
```

dmxGadget is part of [dmx-gadgets](https://github.com/carstenkoester/dmx-gadgets): look there for
complete, buildable props and transmitters, parts lists, setup guides and measurements.

## Protocols

The protocol is chosen at compile time by the gadget class (it usually depends on the hardware):

```mermaid
flowchart TD
    sketch["Your sketch<br/>(drives the outputs)"] --> gadget
    gadget["DmxNowDmxGadget / sACNDmxGadget / rf24DmxGadget<br/>(board table, status LED, watchdog, battery)"]
    gadget --> dmxnow["DMXNow<br/>(ESP-NOW)"]
    gadget --> sacn["sACN<br/>(WiFi or Ethernet)"]
    gadget --> wdmx["WirelessDMXReceiver<br/>(nRF24L01)"]
    gadget --> ble["BLEConfig<br/>(settings over Bluetooth LE)"]
```

| Class | Receives | From | Configurable over BLE |
|---|---|---|---|
| `DmxNowDmxGadget` | [DMXNow](https://github.com/carstenkoester/DMXNow) (ESP-NOW, a whole universe per packet) | a DMXNow transmitter (e.g. sACN over Ethernet in, DMXNow out) | DMX Address, DMX Universe, Wifi Channel |
| `sACNDmxGadget` | sACN (E1.31) over WiFi, or over wired Ethernet on boards that have it | any lighting console or software that sends sACN, through a WiFi access point or the network | DMX Address, DMX Universe, Wifi SSID, Wifi Passphrase (WiFi only) |
| `rf24DmxGadget` | [nRF24L01 wireless DMX](https://github.com/carstenkoester/WirelessDMXReceiver) | inexpensive commercial 2.4 GHz wireless DMX transmitters; needs an nRF24L01 module | DMX Address, Radio ID |

`sACNDmxGadget` uses wired Ethernet when the board definition has it (`DMXGADGET_BOARD_WAVESHARE_ESP32_S3_ETH`,
`DMXGADGET_BOARD_OLIMEX_ESP32_POE_ISO`; build the Olimex with the core's `esp32-poe-iso` board), and WiFi
otherwise, including on the same hardware with the `..._NO_ETHERNET` board definitions.

Each class has its own header, which needs only that protocol's library: `DmxNowDmxGadget.h`
(DMXNow), `sACNDmxGadget.h` (sACN), `rf24DmxGadget.h` (WirelessDMXReceiver + RF24). `dmxGadget.h`
includes all three and needs all of those libraries.

All three offer the same interface to the sketch: `getValue(address)` and
`getValues(startAddress, length, buffer)` with DMX addresses 1 to 512 (reads outside the
universe return 0), so a sketch can switch protocols by changing the class name.

## What the library does

- **Configuration over Bluetooth LE** for the first 60 s after power-up (longer while a client is
  connected), with [BLEConfig](https://github.com/carstenkoester/BLEConfig). The gadget's DMX
  address and protocol settings are built in; a sketch adds its own settings by passing
  `BLEConfigItem`s to `setup()`:

  ```cpp
  BLEUIntConfigItem numGroups("LED Groups", 4, 1, 170);
  void setup() { gadget.setup({&numGroups}); }
  ```

  Settings are stored in flash. BLE is switched off when the window closes, so it does not
  compete with WiFi/ESP-NOW for the radio during the show.
- **Status LED**: shows scanning, receiving and configuration states on the board's status LED
  or status NeoPixel.
- **Watchdog**: the board restarts when it hangs, or when it receives nothing for 20 s after
  having locked onto a transmitter (2 minutes while still searching).
- **Battery monitoring** on boards with a battery voltage pin (Huzzah32, Feather ESP32 V2).
- **NeoPixel strip**: with a LED count in the constructor, `gadget.strip` is an
  `Adafruit_NeoPixel` on the board's NeoPixel data pin, ready to use. The count is also a BLE
  setting, "LED Count" (default: the constructor's count; applies after a restart), so one
  firmware fits strips of different lengths; sketches use `strip.numPixels()`. Its upper limit
  is `gadget.maxLedCount`, 750 by default: sending a pixel takes ~30 us, so 750 pixels take
  ~22.5 ms (~44 updates per second, about the rate of a full DMX universe), and longer strips
  cannot follow every DMX frame. Set `maxLedCount` before `setup()` to allow more, or to 0 for
  no "LED Count" setting (sketches laid out per pixel).
- **Status line** on the serial port every 5 s: reception counters, errors, battery, BLE state.

## Boards

Pin assignments come from a small board table (`dmxGadget-boards.h`):

| Constant | Board |
|---|---|
| `DMXGADGET_BOARD_SPARKLE_MOTION_MINI` | Adafruit Sparkle Motion Mini |
| `DMXGADGET_BOARD_SPARKLE_MOTION` | Adafruit Sparkle Motion |
| `DMXGADGET_BOARD_HUZZAH32` (`_NO_STATUS`) | Adafruit HUZZAH32 Feather |
| `DMXGADGET_BOARD_FEATHER_ESP32_V2` | Adafruit Feather ESP32 V2 |
| `DMXGADGET_BOARD_HUZZAH32_PROPMAKER_RF24` | HUZZAH32 with PropMaker FeatherWing and nRF24L01 adapter |
| `DMXGADGET_BOARD_HUZZAH32_RF24` | HUZZAH32 with nRF24L01 adapter |
| `DMXGADGET_BOARD_XIAO_ESP32S3` (`_NO_STATUS_LED`) | Seeed XIAO ESP32-S3 |
| `DMXGADGET_BOARD_WAVESHARE_ESP32_S3_ETH` (`_NO_ETHERNET`) | Waveshare ESP32-S3-ETH (W5500 Ethernet) |
| `DMXGADGET_BOARD_OLIMEX_ESP32_POE_ISO` (`_NO_ETHERNET`) | Olimex ESP32-POE-ISO (LAN8720 Ethernet) |

The nRF24L01 is expected on CE = GPIO 25, CSN = GPIO 4 and the default SPI pins (see the adapter
PCB in WirelessDMXReceiver).

## Examples

- [`Dimmer`](examples/Dimmer/Dimmer.ino): one PWM LED follows one DMX channel.
- [`NeoPixelColor`](examples/NeoPixelColor/NeoPixelColor.ino): a NeoPixel strip shows the colour of
  three DMX channels.

## Installation

Needs the Arduino ESP32 core **3.3 or later** (DMXNow uses ESP-NOW v2 packets).

- **Arduino IDE**: install [BLEConfig](https://github.com/carstenkoester/BLEConfig),
  [DMXNow](https://github.com/carstenkoester/DMXNow),
  [WirelessDMXReceiver](https://github.com/carstenkoester/WirelessDMXReceiver) and this
  library into your `libraries` folder, and from the Library Manager: Adafruit NeoPixel,
  Battery_18650_Stats, NimBLE-Arduino, RF24, RingBuffer, sACN. The default partition scheme
  fits: a gadget is about 1.2 MB of the 1.25 MB app partition, and the default scheme leaves
  room for over-the-air updates.
- **PlatformIO**: `lib_deps = https://github.com/carstenkoester/dmxGadget.git` (pulls in the
  rest) and a platform with the Arduino ESP32 core 3.3+
  such as [pioarduino](https://github.com/pioarduino/platform-espressif32).

## License

The library is licensed under the [Mozilla Public License 2.0](LICENSE) (MPL-2.0): use it in
any project, open source or not. If you distribute changed versions of the library's own files,
those files stay under the MPL.

The examples in [`examples/`](examples/) are licensed under [0BSD](examples/LICENSE): copy them
into your own sketches and change them freely, without any conditions.
