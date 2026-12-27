/* test_health.c: when does the probe leave the bus and come back, when does it start again,
 * and what may a host ask of it? health.c with a clock of the test's own.
 *
 *   make -C test
 */
#include <setjmp.h>
#include <stdio.h>
#include <string.h>
#include "tusb.h"
#include "health.h"

static uint64_t now_us;
uint64_t time_us_64(void) { return now_us; }
static jmp_buf gone;
static char how;                        /* how it went: 'B'oot loader or 'R'eboot */
void tight_loop_contents(void) { longjmp(gone, 1); }
static bool mounted, on_bus = true;
static int left, fed, limit;
bool tud_mounted(void) { return mounted; }
bool tud_connect(void) { on_bus = true; return true; }
bool tud_disconnect(void) { on_bus = false; ++left; return true; }
void watchdog_update(void) { ++fed; }
void watchdog_enable(uint32_t ms, bool p) { (void)p; limit = ms; }
void watchdog_reboot(uint32_t a, uint32_t b, uint32_t c) { (void)a; (void)b; (void)c; how = 'R'; }
static bool by_watchdog, by_request;
bool watchdog_caused_reboot(void) { return by_watchdog || by_request; }
bool watchdog_enable_caused_reboot(void) { return by_watchdog; }
void reset_usb_boot(uint32_t a, uint32_t b) { (void)a; (void)b; how = 'B'; longjmp(gone, 1); }
static char answer[300];
bool tud_control_xfer(uint8_t rh, tusb_control_request_t const *r, void *p, uint16_t n) { (void)rh; (void)r; memcpy(answer, p, n); answer[n] = 0; return true; }
static bool agreed;
bool tud_control_status(uint8_t rh, tusb_control_request_t const *r) { (void)rh; (void)r; agreed = true; return true; }

static int ran, failed;
static const char *name;
static void want(bool ok, const char *what, long got) { if (!ok) { printf("FAIL %s: %s (%ld)\n", name, what, got); ++failed; } }
static void begin(const char *n) { name = n; ++ran; left = fed = 0; how = 0; agreed = false; answer[0] = 0; }
/* The main loop for so long, a round each millisecond. False if it did not live to see the end. */
static bool pass(double seconds) {
    uint64_t end = now_us + (uint64_t)(seconds * 1e6);
    if (setjmp(gone)) return false;
    while (now_us < end) { now_us += 1000; health_task(); }
    return true;
}
static bool ask(uint8_t what, uint16_t value, uint16_t index) {
    tusb_control_request_t r = { { TUSB_REQ_TYPE_VENDOR, TUSB_REQ_RCPT_DEVICE }, what, value, index, 255 };
    return health_control(0, CONTROL_STAGE_SETUP, &r) && health_control(0, CONTROL_STAGE_ACK, &r);
}

int main(void) {
    now_us = 1000;
    begin("the start");
    health_init();
    want(limit >= 1000 && limit <= 8000, "the watchdog runs", limit);

    begin("a host that takes its time");
    pass(4);
    want(left == 0 && fed > 0, "waited for", left);
    begin("one that has configured it");
    mounted = true;
    pass(100000);
    want(left == 0 && on_bus, "never left", left);
    want(fed == 100000000, "the watchdog fed in each round", fed);

    begin("one that has lost it");
    mounted = false;
    pass(4.9);
    want(left == 0, "not at once", left);
    pass(0.2);
    want(left == 1 && !on_bus, "left after five seconds", left);
    pass(0.3);
    want(on_bus, "and back", left);
    mounted = true;
    pass(1);
    want(ask('S', 0, 0) && strstr(answer, " reconnected=1") != NULL, "and says so", left);

    begin("one that is not there");
    mounted = false;
    want(!pass(3600) && how == 'R', "starts afresh in the end", how);
    want(left == 10, "after ten times", left);
    want(now_us > 0, "", 0);

    begin("what it says of itself");
    by_watchdog = true;
    health_init();
    health_count(HEALTH_NONSENSE);
    health_count(HEALTH_NONSENSE);
    want(ask('S', 0, 0), "answered", 0);
    want(strstr(answer, "version=") == answer && strstr(answer, " started=watchdog ") && strstr(answer, " nonsense=2 ") && strstr(answer, " shifter-stuck=0 "), answer, 0);

    begin("the boot loader");
    mounted = true;
    want(!ask('B', 0, 0) && !ask('B', 0x4A4F, 0) && !ask('B', 0, 0x504A) && !agreed, "not without the two words", 0);
    want(pass(1) && how == 0, "nor later", how);
    want(ask('B', 0x4A4F, 0x504A) && agreed, "with them", 0);
    want(how == 0, "the answer first", how);
    want(!pass(1) && how == 'B', "and then it goes", how);
    begin("to start again");
    health_init();
    want(ask('R', 0x4A4F, 0x504A) && !pass(1) && how == 'R', "when it is told to", how);

    begin("to hang");
    health_init();
    want(ask('H', 0x4A4F, 0x504A) && !pass(1) && how == 0, "in earnest, with nothing but the watchdog to end it", how);
    want(!ask('H', 0, 0), "not without the two words", 0);

    begin("what is not for it");
    tusb_control_request_t r = { { TUSB_REQ_TYPE_CLASS, TUSB_REQ_RCPT_DEVICE }, 'S', 0, 0, 255 };
    want(!health_control(0, CONTROL_STAGE_SETUP, &r), "a class's request", 0);
    want(!ask('X', 0x4A4F, 0x504A), "another letter", 0);
    printf("%d cases, %d failed\n", ran, failed);
    return failed != 0;
}
