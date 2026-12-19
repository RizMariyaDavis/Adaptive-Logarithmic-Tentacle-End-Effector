/* Pack-owned GNU ld wrappers: initialize once before user main, including
 * examples that never call stdio_init_all. Do not initialize TinyUSB twice.
 * Sources: SDK pico_stdio/stdio.c and pico_stdio_usb/stdio_usb.c.
 */
#include "pico/stdio.h"
#include "pico/stdio_usb.h"
static bool initialized;
static bool usb_ok;
bool __wrap_stdio_init_all(void) {
    if (!initialized) {
        initialized = true;
        usb_ok = stdio_usb_init();
    }
    return usb_ok;
}
extern int __real_main(void);
int __wrap_main(void) {
    __wrap_stdio_init_all();
    return __real_main();
}
