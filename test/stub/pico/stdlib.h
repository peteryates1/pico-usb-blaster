/* Stand-ins for the Pico SDK, for the tests that run on the build machine. */
#ifndef STUB_STDLIB_H
#define STUB_STDLIB_H
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
typedef unsigned int uint;
typedef volatile uint32_t io_rw_32;
typedef volatile uint8_t io_rw_8;
#define __time_critical_func(f) f
#define __compiler_memory_barrier() __asm__ volatile("" ::: "memory")
#define MIN(a, b) ((a) < (b) ? (a) : (b))
#define NUM_BANK0_GPIOS 30
uint64_t time_us_64(void);
void tight_loop_contents(void);
#endif
