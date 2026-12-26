if(CONFIG_CAR)
  nuttx_add_application(
    NAME
    car
    PRIORITY
    100
    STACKSIZE
    8192
    SRCS
    car_main.c
    INCLUDE_DIRECTORIES
    $<GENEX_EVAL:$<TARGET_PROPERTY:nimble,INCLUDE_DIRECTORIES>>
    DEPENDS
    lvgl
    nimble)

  # The GC9A01 driver sends RGB565 in memory order, the panel wants MSB first
  target_compile_definitions(lvgl PRIVATE LV_COLOR_16_SWAP=1)
endif()
