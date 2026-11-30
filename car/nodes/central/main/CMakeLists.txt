idf_component_register(
    SRCS "main.c" "central_plan.c"
    INCLUDE_DIRS "."
    REQUIRES lbr_core lbr_hw lbr_central logic
)
include("${CMAKE_CURRENT_LIST_DIR}/../../../../lbrlib/cmake/warnings.cmake")
lbr_apply_warnings(${COMPONENT_LIB})
