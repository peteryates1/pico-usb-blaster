#ifndef STUB_TUSB_H
#define STUB_TUSB_H
#include "pico/stdlib.h"
typedef struct { struct { uint8_t type, recipient; } bmRequestType_bit; uint8_t bRequest; uint16_t wValue, wIndex, wLength; } tusb_control_request_t;
enum { CONTROL_STAGE_SETUP, CONTROL_STAGE_DATA, CONTROL_STAGE_ACK };
enum { TUSB_REQ_TYPE_STANDARD, TUSB_REQ_TYPE_CLASS, TUSB_REQ_TYPE_VENDOR };
enum { TUSB_REQ_RCPT_DEVICE, TUSB_REQ_RCPT_INTERFACE };
uint32_t tud_vendor_write(const void *p, uint32_t n);
uint32_t tud_vendor_flush(void);
bool tud_mounted(void);
bool tud_connect(void);
bool tud_disconnect(void);
bool tud_control_xfer(uint8_t rhport, tusb_control_request_t const *r, void *p, uint16_t n);
bool tud_control_status(uint8_t rhport, tusb_control_request_t const *r);
void tud_task(void);
#endif
