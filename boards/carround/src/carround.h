#ifndef __BOARDS_CARROUND_SRC_CARROUND_H
#define __BOARDS_CARROUND_SRC_CARROUND_H

#include <nuttx/config.h>

/* GC9A01 display, SCK 6, MOSI 7 and CS 10 are set in the defconfig.
 * The DC pin is SPI2 MISO, it is driven by esp_spi2_cmddata().
 */

#define DISPLAY_SPI   2
#define DISPLAY_DC    CONFIG_ESPRESSIF_SPI2_MISOPIN
#define DISPLAY_BCKL  3

/* BOOT button, pulled up, low when pressed */

#define BUTTON_BOOT   9

#ifndef __ASSEMBLY__

int esp_bringup(void);

#endif /* __ASSEMBLY__ */
#endif /* __BOARDS_CARROUND_SRC_CARROUND_H */
