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

#include <stdio.h>
#include <string.h>
#include "pico/stdlib.h"
#include "pico/bootrom.h"
#include "hardware/watchdog.h"
#include "health.h"

#ifndef FIRMWARE_VERSION
#define FIRMWARE_VERSION "unknown"
#endif

/* The watchdog starts the probe again if the main loop does not come round. Every wait in
 * the loop ends well before. An RP2040's can count to 8388 ms. */
#ifndef WATCHDOG_MS
#define WATCHDOG_MS 4000
#endif

/* IF NO HOST HAS CONFIGURED IT, IT LEAVES THE BUS AND COMES BACK. On 2026-12-27 a probe had
 * been without its address for up to 40 hours while the host still believed it had one:
 * each request to it was refused by the hub, and nothing at either end would have changed
 * that. Coming back makes the host enumerate it again. After 5 seconds, then 10, and so on
 * to a minute, and after ten times in vain everything starts afresh. */
#define UNWANTED_FIRST_US 5000000u
#define UNWANTED_MOST_US 60000000u
#define UNWANTED_TIMES 10
#define AWAY_US 250000

#define MAGIC_VALUE 0x4A4F
#define MAGIC_INDEX 0x504A

static uint32_t counts[HEALTH_EVENTS];
static const char *const names[HEALTH_EVENTS] = { "nonsense", "cut-short", "answers-dropped", "shifter-stuck", "reconnected" };
static const char *started;
static uint64_t unwanted_since, unwanted_for = UNWANTED_FIRST_US;
static uint32_t in_vain;
static bool away;
static char leaving;            /* 'B', 'R' or 'H', once the host has its answer */

void health_count(enum health_event e)
{
    ++counts[e];
}

void health_alive(void)
{
    watchdog_update();
}

void health_init(void)
{
    started = watchdog_enable_caused_reboot() ? "watchdog" : watchdog_caused_reboot() ? "asked" : "power";
    unwanted_since = time_us_64();
    watchdog_enable(WATCHDOG_MS, true);
}

void health_task(void)
{
    uint64_t now = time_us_64();
    watchdog_update();
    if (leaving && now > unwanted_since)
    {
        if (leaving == 'B')
            reset_usb_boot(0, 0);
        if (leaving == 'R')
            watchdog_reboot(0, 0, 0);
        /* 'H' is to hang here, so that the watchdog can be seen to work. */
        while (1)
            tight_loop_contents();
    }
    if (tud_mounted())
    {
        unwanted_since = now;
        unwanted_for = UNWANTED_FIRST_US;
        in_vain = 0;
        return;
    }
    if (away)
    {
        if (now - unwanted_since < AWAY_US) return;
        away = false;
        unwanted_since = now;
        tud_connect();
        return;
    }
    if (now - unwanted_since < unwanted_for) return;
    if (++in_vain > UNWANTED_TIMES)
    {
        watchdog_reboot(0, 0, 0);
        while (1)
            tight_loop_contents();
    }
    health_count(HEALTH_RECONNECTED);
    unwanted_for = MIN(unwanted_for * 2, UNWANTED_MOST_US);
    unwanted_since = now;
    away = true;
    tud_disconnect();
}

bool health_control(uint8_t rhport, uint8_t stage, tusb_control_request_t const *request)
{
    static char text[256];
    if (request->bmRequestType_bit.type != TUSB_REQ_TYPE_VENDOR || request->bmRequestType_bit.recipient != TUSB_REQ_RCPT_DEVICE)
        return false;
    bool sure = request->wValue == MAGIC_VALUE && request->wIndex == MAGIC_INDEX;
    switch (request->bRequest)
    {
    case 'S':
        if (stage == CONTROL_STAGE_SETUP)
        {
            int n = snprintf(text, sizeof text, "version=%s started=%s up=%lus", FIRMWARE_VERSION, started,
                             (unsigned long)(time_us_64() / 1000000));
            for (int i = 0; i < HEALTH_EVENTS && n < (int)sizeof text; ++i)
                n += snprintf(text + n, sizeof text - n, " %s=%lu", names[i], (unsigned long)counts[i]);
            return tud_control_xfer(rhport, request, text, MIN(strlen(text), request->wLength));
        }
        return true;
    case 'B':
    case 'R':
    case 'H':
        if (!sure) return false;
        if (stage == CONTROL_STAGE_SETUP) return tud_control_status(rhport, request);
        if (stage == CONTROL_STAGE_ACK)
        {
            leaving = request->bRequest;
            unwanted_since = time_us_64() + 50000;      /* the answer first */
        }
        return true;
    default:
        return false;
    }
}
