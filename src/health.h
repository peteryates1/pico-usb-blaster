/*
 * Copyright (c) 2017 Jean THOMAS.
 *
 * Permission is hereby granted, free of charge, to any person obtaining
 * a copy of this software and associated documentation files (the "Software"),
 * to deal in the Software without restriction, including without limitation
 * the rights to use, copy, modify, merge, publish, distribute, sublicense,
 * and/or sell copies of the Software, and to permit persons to whom the Software
 * is furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND,
 * EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES
 * OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT.
 * IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY
 * CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT,
 * TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE
 * OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
*/

#ifndef HEALTH_H
#define HEALTH_H

/* The probe looks after itself, for there is nobody near it: jop-spinalhdl's status item
 * 226. pico-dirtyJtag and pico-usb-blaster have the same health.c, health.h, probe.py and
 * test/test_health.c: change them together. */

#include <stdbool.h>
#include <stdint.h>

enum health_event {
    HEALTH_NONSENSE,            /* bytes that are no command */
    HEALTH_CUT_SHORT,           /* the beginning of a command, and no end to it */
    HEALTH_ANSWER_DROPPED,      /* an answer that the host did not take */
    HEALTH_SHIFTER_STUCK,       /* a wait for the hardware that was given up */
    HEALTH_RECONNECTED,         /* left the bus and came back, for no host wanted it */
    HEALTH_EVENTS
};

/* Once, last thing before the main loop: from here on the loop has to come round. */
void health_init(void);
/* Once in each round of the main loop. */
void health_task(void);
/* In a wait that has an end of its own but may be long. */
void health_alive(void);
void health_count(enum health_event e);

#include "tusb.h"
/* The vendor's own control requests, to the device: 'S', what it has to say of itself;
 * and 'B' (boot loader), 'R' (start again) and 'H' (hang, to try the watchdog), with 0x4A4F
 * in wValue and 0x504A in wIndex. */
bool health_control(uint8_t rhport, uint8_t stage, tusb_control_request_t const *request);

#endif
