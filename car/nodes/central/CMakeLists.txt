cmake_minimum_required(VERSION 3.16)

# Shared lbr components plus the settings every node starts from.
set(EXTRA_COMPONENT_DIRS "${CMAKE_CURRENT_LIST_DIR}/../../../lbrlib/components"
                         "${CMAKE_CURRENT_LIST_DIR}/../../catalog"
                         "${CMAKE_CURRENT_LIST_DIR}/../../logic")
set(SDKCONFIG_DEFAULTS "${CMAKE_CURRENT_LIST_DIR}/../sdkconfig.common;sdkconfig.defaults")
# Optional overlays (";"-separated), e.g. -DLBR_SDKCONFIG_EXTRA=dev/ci/sdkconfig.linkcheck,
# empty = none (lbr_deploy.py always sets it, so no stale value stays cached).
if(LBR_SDKCONFIG_EXTRA)
    list(APPEND SDKCONFIG_DEFAULTS "${LBR_SDKCONFIG_EXTRA}")
endif()
# Build only main and what it depends on.
set(COMPONENTS main)

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
# Refuse to build with any ESP-IDF other than the one pinned in .idf-version.
include("${CMAKE_CURRENT_LIST_DIR}/../../cmake/idf_version.cmake")
project(lbr_central)
