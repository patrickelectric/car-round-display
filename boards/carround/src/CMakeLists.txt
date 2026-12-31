target_sources(board PRIVATE carround_boot.c carround_bringup.c carround_lcd.c)

if(CONFIG_ARCH_BUTTONS)
  target_sources(board PRIVATE carround_buttons.c)
endif()

# Linker scripts from the ESP32-C3 common board directory (../../common)

string(REPLACE "\"" "" CHIP_SERIES "${CONFIG_ESPRESSIF_CHIP_SERIES}")
set(SCRIPTS "${NUTTX_BOARD_DIR}/../common/scripts")

set(LDSCRIPTS "${SCRIPTS}/${CHIP_SERIES}_aliases.ld"
              "${SCRIPTS}/${CHIP_SERIES}_flat_memory.ld")

if(CONFIG_ESPRESSIF_BOOTLOADER_MCUBOOT OR CONFIG_ESPRESSIF_SIMPLE_BOOT)
  list(APPEND LDSCRIPTS "${SCRIPTS}/${CHIP_SERIES}_sections.ld")
else()
  list(APPEND LDSCRIPTS "${SCRIPTS}/${CHIP_SERIES}_legacy_sections.ld")
endif()

set_property(GLOBAL APPEND PROPERTY LD_SCRIPT ${LDSCRIPTS})
