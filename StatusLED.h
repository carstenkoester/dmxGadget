// SPDX-License-Identifier: MPL-2.0
// This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0.
// If a copy of the MPL was not distributed with this file, You can obtain one at
// https://mozilla.org/MPL/2.0/.

#ifndef _STATUS_LED_H
#define _STATUS_LED_H

class StatusLED
{
  public:
    StatusLED();
    void setup(const int16_t pin);
    void on();
    void off();
    void blink(const unsigned int cycle_time);
    void breathe(const unsigned int cycle_time);

    // 0..100 % of full brightness, applied to everything the LED shows. 0 keeps it off.
    void setBrightness(const unsigned int percent);

    // Blink a number of times to indicate a specific error. Note that unlike other functions in ths class, this one will block.
    void error_blink(const unsigned int num_blinks);

    unsigned int error_blink_cycle_time = 300;
    unsigned int error_blink_low_time = 2000;
    unsigned int error_blink_repeat_count = 2;

  protected:
    void _write(const unsigned char level);   // level 0..255, scaled by the brightness

    int16_t _pin = -1;
    unsigned int _brightness = 100;
    unsigned char _level = 0;
    enum breathe_direction_t {
      DIRECTION_UP,
      DIRECTION_DOWN
    } _breathe_direction = DIRECTION_UP;
    unsigned long _last_millis = 0;
};

#endif