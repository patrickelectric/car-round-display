#include <nuttx/config.h>

#include <errno.h>
#include <syslog.h>

#include <nuttx/board.h>
#include <nuttx/spi/spi.h>
#include <nuttx/lcd/lcd.h>
#include <nuttx/lcd/gc9a01.h>

#include "espressif/esp_gpio.h"
#include "espressif/esp_spi.h"

#include "carround.h"

static struct lcd_dev_s *g_lcd;

int board_lcd_initialize(void)
{
  struct spi_dev_s *spi = esp_spibus_initialize(DISPLAY_SPI);
  if (spi == NULL)
    {
      return -ENODEV;
    }

  /* The bus sets MISO as input, DC must be an output */

  esp_configgpio(DISPLAY_DC, OUTPUT);
  esp_gpiowrite(DISPLAY_DC, true);

  esp_configgpio(DISPLAY_BCKL, OUTPUT);
  esp_gpiowrite(DISPLAY_BCKL, true);

  g_lcd = gc9a01_lcdinitialize(spi);
  return g_lcd ? OK : -ENODEV;
}

struct lcd_dev_s *board_lcd_getdev(int devno)
{
  return g_lcd;
}

void board_lcd_uninitialize(void)
{
  g_lcd->setpower(g_lcd, 0);
}
