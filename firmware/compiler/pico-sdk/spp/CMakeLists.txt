# ----------------------------------------------------------------
# spp — Platform-independent SPP library
# ----------------------------------------------------------------

set(SPP_ROOT "${CMAKE_CURRENT_LIST_DIR}/../../../spp")

# ----------------------------------------------------------------
# Core sources — always compiled
# ----------------------------------------------------------------

set(SPP_SRC_FILES
    "${SPP_ROOT}/core/core.c"
    "${SPP_ROOT}/core/pubsub/pubsub.c"
    "${SPP_ROOT}/core/commonbit.c"
    "${SPP_ROOT}/hal/hal.c"
    "${SPP_ROOT}/hal/spi/spi.c"
    "${SPP_ROOT}/hal/uart/uart.c"
    "${SPP_ROOT}/hal/gpio/gpio.c"
    "${SPP_ROOT}/hal/storage/storage.c"
    "${SPP_ROOT}/hal/time/time.c"
    "${SPP_ROOT}/services/service.c"
    "${SPP_ROOT}/services/databank/databank.c"
    "${SPP_ROOT}/services/log/log.c"
    "${SPP_ROOT}/services/fsm/fsm.c"
    "${SPP_ROOT}/util/crc.c"
)

# ----------------------------------------------------------------
# SPP library
# ----------------------------------------------------------------

add_library(spp STATIC
    ${SPP_SRC_FILES}
)

target_include_directories(spp PUBLIC
    "${SPP_ROOT}/.."
)