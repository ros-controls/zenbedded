cmake_minimum_required(VERSION 3.28.0)

# Load the transport module so the test uses its Zenoh settings.
get_filename_component(WORKSPACE_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../.. ABSOLUTE)
list(APPEND ZEPHYR_EXTRA_MODULES ${WORKSPACE_DIR}/zenbedded_transport)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(zenoh_e2e)

target_sources(app PRIVATE src/main.c)
