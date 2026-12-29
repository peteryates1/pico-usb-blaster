#!/usr/bin/env python3
"""probe.py [<serial>] [status|restart|hang|bootloader]: what our Pico programmers say of themselves

Those are pico-dirtyJtag's (1209:c0ca) and pico-usb-blaster's (09fb:6001).

Only libusb is needed (through ctypes), and nothing is claimed, so `status` is harmless
while a loader or a console uses the probe. Without a serial number: every probe there is.
`bootloader` makes it a Pico in BOOTSEL mode, 2e8a:0003 or :000f, for picotool. In a virtual
machine that device has to be passed through as well, or the probe is gone from here.
`hang` stops its main loop on purpose: its watchdog has to bring it back.
"""
import ctypes as C
import glob
import sys

VALUE, INDEX = 0x4A4F, 0x504A           # health.c
started = []
usb = C.CDLL("libusb-1.0.so.0")
P = C.c_void_p
usb.libusb_error_name.restype = C.c_char_p
usb.libusb_get_bus_number.argtypes = usb.libusb_get_device_address.argtypes = [P]
usb.libusb_open.argtypes = [P, C.POINTER(P)]
usb.libusb_close.argtypes = [P]
usb.libusb_free_device_list.argtypes = [C.POINTER(P), C.c_int]
usb.libusb_get_device_list.argtypes = [P, C.POINTER(C.POINTER(P))]
usb.libusb_get_device_descriptor.argtypes = [P, C.c_char_p]
usb.libusb_get_string_descriptor_ascii.argtypes = [P, C.c_uint8, C.c_char_p, C.c_int]
usb.libusb_control_transfer.argtypes = [P, C.c_uint8, C.c_uint8, C.c_uint16, C.c_uint16, C.c_char_p, C.c_uint16, C.c_uint]


def error(r):
    return usb.libusb_error_name(r).decode()


def address(serial):
    """(bus, device) by Linux's own list, so that no other probe need be opened, or None."""
    for path in glob.glob("/sys/bus/usb/devices/*/serial"):
        try:
            if open(path).read().strip().lower() == serial.lower():
                here = path.rsplit("/", 1)[0]
                return int(open(here + "/busnum").read()), int(open(here + "/devnum").read())
        except OSError:                 # it left just now
            pass
    return None


def probes(serial=None):
    """(serial, open handle) of each, or of that one; the caller closes them."""
    # The default context, once: one for every call was never closed, and after some
    # thousand of them libusb stops the program (stress.py, 2026-12-29).
    if not started:
        usb.libusb_init(None)
        started.append(True)
    wanted = address(serial) if serial else None
    if serial and not wanted:
        return []
    found, devices = [], C.POINTER(P)()
    for i in range(usb.libusb_get_device_list(None, C.byref(devices))):
        d = C.create_string_buffer(18)
        usb.libusb_get_device_descriptor(devices[i], d)
        if (d.raw[8] | d.raw[9] << 8, d.raw[10] | d.raw[11] << 8) not in ((0x1209, 0xC0CA), (0x09FB, 0x6001)):
            continue
        if wanted and wanted != (usb.libusb_get_bus_number(devices[i]), usb.libusb_get_device_address(devices[i])):
            continue
        handle = P()
        r = usb.libusb_open(devices[i], C.byref(handle))
        if r < 0:
            print(f"a probe that cannot be opened: {error(r)}", file=sys.stderr)
            continue
        text = C.create_string_buffer(64)
        r = usb.libusb_get_string_descriptor_ascii(handle, d.raw[16], text, 64)
        found.append((text.value.decode() if r >= 0 else f"(does not say its serial: {error(r)})", handle))
    usb.libusb_free_device_list(devices, 1)
    return found


def status(handle):
    """What it says, or None if its firmware is older than that."""
    text = C.create_string_buffer(256)
    r = usb.libusb_control_transfer(handle, 0xC0, ord("S"), 0, 0, text, 255, 1000)
    # A USB-Blaster answers any request with its two status bytes.
    return text.raw[:r].decode() if r > 8 and text.raw.startswith(b"version=") else None


def command(handle, letter):
    return usb.libusb_control_transfer(handle, 0x40, ord(letter), VALUE, INDEX, None, 0, 1000)


def main(args):
    what = args.pop() if args and args[-1] in ("status", "restart", "hang", "bootloader") else "status"
    if len(args) > 1 or what != "status" and not args:
        print(__doc__, file=sys.stderr)
        return 2
    found = bad = 0
    for name, handle in probes(args[0] if args else None):
        found += 1
        if what == "status":
            print(f"{name}  {status(handle) or 'older firmware, which cannot say'}")
        else:
            r = command(handle, {"restart": "R", "hang": "H", "bootloader": "B"}[what])
            print(f"{name}  {what}: {'yes' if r >= 0 else 'refused, ' + error(r)}")
            bad += r < 0
        usb.libusb_close(handle)
    if not found:
        print("no such probe", file=sys.stderr)
    return 0 if found and not bad else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
