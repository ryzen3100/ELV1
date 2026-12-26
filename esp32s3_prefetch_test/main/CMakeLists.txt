# The decoder is the player's own code, in internal RAM like there; only main.cpp and timing_hook.h belong to the test.
set(player ../../esp32s3_player/main)
idf_component_register(
  SRCS "main.cpp" "${player}/frame_decoder.cpp" "${player}/decode.cpp" "../../decoder/elv_pie.S"
  INCLUDE_DIRS "." "${player}" "../../decoder"
  LDFRAGMENTS linker.lf
  REQUIRES esp_partition esp_timer esp_mm heap spi_flash)

target_compile_options(${COMPONENT_LIB} PRIVATE
  -O3 -fno-schedule-insns -fwrapv -Wno-misleading-indentation -Wno-missing-field-initializers
  $<$<COMPILE_LANGUAGE:CXX>:-include${CMAKE_CURRENT_LIST_DIR}/timing_hook.h>)
target_compile_definitions(${COMPONENT_LIB} PRIVATE ELV_PIE ELV_ROW_WORKER ELV_PREFETCH ELV_MAXW=800)
