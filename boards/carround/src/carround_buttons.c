#include <nuttx/config.h>

#include <nuttx/board.h>

#include "espressif/esp_gpio.h"

#include "carround.h"

uint32_t board_button_initialize(void)
{
  esp_configgpio(BUTTON_BOOT, INPUT_PULLUP | CHANGE);
  return 1;
}

uint32_t board_buttons(void)
{
  return esp_gpioread(BUTTON_BOOT) ? 0 : 1;
}

#ifdef CONFIG_ARCH_IRQBUTTONS
int board_button_irq(int id, xcpt_t irqhandler, void *arg)
{
  return esp_gpio_irq(BUTTON_BOOT, irqhandler, arg);
}
#endif
