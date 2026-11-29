cmake_minimum_required(VERSION 3.20.0)

zephyr_library()
set(ZENBEDDED_TRANSPORT_TARGET ${ZEPHYR_CURRENT_LIBRARY})
zephyr_include_directories(include)

zephyr_library_sources(src/zenoh_transport.c)
zephyr_library_compile_definitions(Z_CONFIG_SOCKET_TIMEOUT=1)

zephyr_compile_definitions(
  Z_FEATURE_UNSTABLE_API=1
  Z_TRANSPORT_LEASE=60000
)

if(CONFIG_ZENBEDDED_TIER_1)
  zephyr_library_sources(src/serialization.c)
endif()

if(CONFIG_ZENBEDDED_TIER_2)
  set(GEN_SCRIPT "${CMAKE_CURRENT_SOURCE_DIR}/tools/generate_tier2_payload.py")

  if(DEFINED CONFIG_ZENBEDDED_TIER2_SCHEMA_PATH AND NOT "${CONFIG_ZENBEDDED_TIER2_SCHEMA_PATH}" STREQUAL "")
    set(SCHEMA_FILE "${APPLICATION_SOURCE_DIR}/${CONFIG_ZENBEDDED_TIER2_SCHEMA_PATH}")
  elseif(EXISTS "${APPLICATION_SOURCE_DIR}/config/interface_schema.yaml")
    set(SCHEMA_FILE "${APPLICATION_SOURCE_DIR}/config/interface_schema.yaml")
  elseif(EXISTS "${APPLICATION_SOURCE_DIR}/interface_schema.yaml")
    set(SCHEMA_FILE "${APPLICATION_SOURCE_DIR}/interface_schema.yaml")
  else()
    set(SCHEMA_FILE "")
  endif()

  if(SCHEMA_FILE AND EXISTS "${SCHEMA_FILE}")
    set(GEN_OUTPUT_DIR "${ZEPHYR_BINARY_DIR}/include/zenbedded_transport/generated")
    set(GEN_HEADER "${GEN_OUTPUT_DIR}/interface_data.h")

    add_custom_command(
      OUTPUT "${GEN_HEADER}"
      COMMAND ${CMAKE_COMMAND} -E make_directory "${GEN_OUTPUT_DIR}"
      COMMAND ${PYTHON_EXECUTABLE} "${GEN_SCRIPT}"
              --yaml "${SCHEMA_FILE}"
              --output "${GEN_HEADER}"
      DEPENDS "${SCHEMA_FILE}" "${GEN_SCRIPT}"
      COMMENT "[zenbedded] Generating Tier 2 payload struct from ${SCHEMA_FILE}"
    )

    add_custom_target(zenbedded_tier2_header_gen ALL DEPENDS "${GEN_HEADER}")
    add_dependencies(zephyr_interface zenbedded_tier2_header_gen)
    zephyr_include_directories("${ZEPHYR_BINARY_DIR}/include")
  else()
    message(FATAL_ERROR "[zenbedded] CONFIG_ZENBEDDED_TIER_2=y but schema YAML not found! "
                          "Place 'interface_schema.yaml' in app root/config or set CONFIG_ZENBEDDED_TIER2_SCHEMA_PATH.")
  endif()
endif()

if(CONFIG_ZENBEDDED_IDL_TYPES)
  set(IDL_GEN_SCRIPT "${CMAKE_CURRENT_SOURCE_DIR}/tools/generate_idl_codecs.py")

  if(DEFINED CONFIG_ZENBEDDED_IDL_TYPES_PATH AND NOT "${CONFIG_ZENBEDDED_IDL_TYPES_PATH}" STREQUAL "")
    set(IDL_MODEL_FILE "${APPLICATION_SOURCE_DIR}/${CONFIG_ZENBEDDED_IDL_TYPES_PATH}")
  elseif(EXISTS "${APPLICATION_SOURCE_DIR}/config/idl_types.json")
    set(IDL_MODEL_FILE "${APPLICATION_SOURCE_DIR}/config/idl_types.json")
  elseif(EXISTS "${APPLICATION_SOURCE_DIR}/idl_types.json")
    set(IDL_MODEL_FILE "${APPLICATION_SOURCE_DIR}/idl_types.json")
  else()
    set(IDL_MODEL_FILE "")
  endif()

  if(IDL_MODEL_FILE AND EXISTS "${IDL_MODEL_FILE}")
    # Generated headers land next to the Tier 2 output so both live under one
    # include root: zenbedded_idl/<type>.hpp and zenbedded_generated/rihs_entries.inc.
    set(IDL_OUTPUT_DIR "${ZEPHYR_BINARY_DIR}/include")
    set(IDL_STAMP "${IDL_OUTPUT_DIR}/zenbedded_idl/idl_types.hpp")

    add_custom_command(
      OUTPUT "${IDL_STAMP}"
      COMMAND ${CMAKE_COMMAND} -E make_directory "${IDL_OUTPUT_DIR}"
      COMMAND ${PYTHON_EXECUTABLE} "${IDL_GEN_SCRIPT}"
              --types "${IDL_MODEL_FILE}"
              --out "${IDL_OUTPUT_DIR}"
      DEPENDS "${IDL_MODEL_FILE}" "${IDL_GEN_SCRIPT}"
      COMMENT "[zenbedded] Generating IDL codecs from ${IDL_MODEL_FILE}"
    )

    add_custom_target(zenbedded_idl_header_gen ALL DEPENDS "${IDL_STAMP}")
    add_dependencies(zephyr_interface zenbedded_idl_header_gen)
    # rihs_ledger.h (compiled into this library) includes the generated .inc, so the
    # transport library itself must wait for the generator, not just the app.
    add_dependencies(${ZENBEDDED_TRANSPORT_TARGET} zenbedded_idl_header_gen)
    zephyr_include_directories("${ZEPHYR_BINARY_DIR}/include")
  else()
    message(FATAL_ERROR "[zenbedded] CONFIG_ZENBEDDED_IDL_TYPES=y but IDL model JSON not found! "
                          "Place 'idl_types.json' in app root/config or set CONFIG_ZENBEDDED_IDL_TYPES_PATH.")
  endif()
endif()
