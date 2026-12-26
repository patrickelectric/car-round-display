#include <nuttx/config.h>

#include "carround.h"

void esp_board_initialize(void)
{
}

#ifdef CONFIG_BOARD_LATE_INITIALIZE
void board_late_initialize(void)
{
  esp_bringup();
}
#endif
