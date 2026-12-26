idf_component_register(
  SRCS "main.cpp" "board.cpp" "source.cpp" "reader.cpp" "decoder_tasks.cpp" "frame_decoder.cpp" "audio.cpp" "screen.cpp" "interface.cpp" "decode.cpp" "ui.cpp" "yuv_rgb565.S" "../../decoder/elv_pie.S"
  INCLUDE_DIRS "." "../../decoder"
  LDFRAGMENTS linker.lf
  REQUIRES elv_audio esp_lcd esp_driver_i2c esp_driver_sdspi esp_driver_spi esp_driver_gpio esp_driver_tsens fatfs sdmmc
           esp_partition esp_timer esp_mm heap spi_flash)

target_compile_options(${COMPONENT_LIB} PRIVATE
  -O3 -fno-schedule-insns -fwrapv -Wno-misleading-indentation -Wno-missing-field-initializers)

# ELV_ROW_WORKER: filtering and PSRAM writes run on the other core (row_task)
target_compile_definitions(${COMPONENT_LIB} PRIVATE ELV_PIE ELV_ROW_WORKER ELV_MAXW=800)

# Reference pixels copied to internal RAM by DMA ahead of use (decoder/elv_prefetch.h). Off until it has been timed on
# the board with esp32s3_prefetch_test. On: idf.py -DELV_PREFETCH=1 build, off again: idf.py -DELV_PREFETCH=0 build
if(ELV_PREFETCH)
  target_compile_definitions(${COMPONENT_LIB} PRIVATE ELV_PREFETCH)
endif()
