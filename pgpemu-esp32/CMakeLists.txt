# The following lines of boilerplate have to be in your project's CMakeLists
# in this exact order for cmake to work correctly
cmake_minimum_required(VERSION 3.5)

include($ENV{IDF_PATH}/tools/cmake/project.cmake)

# ESP-IDF v5.x promotes -Wformat to an error; this codebase logs uint32_t/TickType_t
# with %d (warned-only on v4.4). Keep it a warning so the v5.x build succeeds.
# TODO: proper cleanup is %d -> %"PRIu32" across ESP_LOGx calls, then drop this.
idf_build_set_property(COMPILE_OPTIONS "-Wno-error=format" APPEND)

project(pgpemu)
