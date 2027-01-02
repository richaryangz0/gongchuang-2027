#ifndef GC_BOOT_MODE_H
#define GC_BOOT_MODE_H
#include <stdint.h>

typedef enum { BOOT_WAIT = 0, BOOT_CHASSIS, BOOT_BENCH } BootRole;
/* Reset is the only way back to BOOT_WAIT. poll consumes at most 32 bytes. */
BootRole boot_mode_role(void);
BootRole boot_mode_poll(void);
int boot_mode_allow_tx(uint32_t id, unsigned armed_address);
#endif
