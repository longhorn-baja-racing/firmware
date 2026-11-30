idf_component_register(
    SRCS "main.c"
    INCLUDE_DIRS "."
    REQUIRES lbr_base lbr_links
    PRIV_REQUIRES esp_driver_uart esp_timer freertos log
)
include("${CMAKE_CURRENT_LIST_DIR}/../../../../lbrlib/cmake/warnings.cmake")
lbr_apply_warnings(${COMPONENT_LIB})
