// Timing test for the reference prefetch (decoder/elv_prefetch.h). Needs only the ESP32-S3 board with its PSRAM:
// it drives no screen and reads the film from the "video" flash partition. Takes a few minutes.
//
// It answers two questions about the player's decoder, first with the PSRAM otherwise idle, then with the traffic
// of a screen refresh on top (the same DMA reads as screen.cpp, 48 times per second):
//   1. How long does the decoding core wait for reference pixels today?
//   2. Is a frame decoded faster with the prefetch?
// The prefetch costs about half a million instructions per frame: it can only win if the wait it removes is longer.
// Not simulated: the CPU load of color conversion and audio on core 0. The final word is the player itself:
// idf.py -DELV_PREFETCH=1 build, and its statistics screen.
#include <stdio.h>
#include <string.h>

#include "esp_cpu.h"
#include "esp_heap_caps.h"
#include "esp_partition.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "frame_decoder.h"
#include "memory_dma.h"
#include "player.h"

int video_w, video_h;
uint8_t* slots[elv::NREF];
PredictionTiming prediction_timing;

static const uint8_t* film;
static size_t film_size;
static const uint32_t PACKET_BYTES = 256 << 10;
static uint8_t* packet;  // PSRAM: the player's packets are there too

static bool map_film() {
  const esp_partition_t* partition =
      esp_partition_find_first(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_ANY, "video");
  const void* data = nullptr;
  esp_partition_mmap_handle_t handle;
  if (!partition ||
      esp_partition_mmap(partition, 0, partition->size, ESP_PARTITION_MMAP_DATA, &data, &handle) != ESP_OK)
    return false;
  film = (const uint8_t*)data;
  film_size = partition->size;
  return true;
}

// ---- Screen traffic -----------------------------------------------------------------------------

static const int STRIP_LINES = 10, SCREEN_LINES = 500, REFRESH_HZ = 48;  // see screen.cpp
static DRAM_ATTR MemoryDma screen_dma;
static uint8_t* strip;
static volatile bool screen_on;
static volatile int shown_slot;
static volatile uint32_t late_strips;

static void fetch_strip(void*) {
  static int line;
  if (screen_on && line < video_h) {
    const int W = video_w, H = video_h;
    const int rows = video_h - line < STRIP_LINES ? video_h - line : STRIP_LINES;
    const uint8_t* pixels = slots[shown_slot];
    const uint8_t* chroma = pixels + W * H + line / 2 * (W / 2);
    const uint32_t start = esp_cpu_get_cycle_count();
    screen_dma.wait();
    if (esp_cpu_get_cycle_count() - start > 2400) late_strips = late_strips + 1;  // the previous read is not done yet
    screen_dma.add(strip, pixels + line * W, rows * W);
    screen_dma.add(strip + rows * W, chroma, rows / 2 * (W / 2));
    screen_dma.add(strip + rows * W * 5 / 4, chroma + W * H / 4, rows / 2 * (W / 2));
    screen_dma.start();
  }
  line += STRIP_LINES;
  if (line >= SCREEN_LINES) line = 0;
}

// ---- Measurement --------------------------------------------------------------------------------

static uint32_t area_wait_cycles;
static void (*wait_area)(void*, int);

static void IRAM_ATTR timed_wait_area(void* ctx, int buffer) {
  const uint32_t start = esp_cpu_get_cycle_count();
  wait_area(ctx, buffer);
  area_wait_cycles += esp_cpu_get_cycle_count() - start;
}

struct Result {
  double average, waiting;  // Mcycles per frame
  uint32_t worst;           // cycles
  uint32_t hash;
  bool ok;
};

enum Mode { CACHE, CACHE_TWICE, PREFETCH };

static Result decode_film(const char* label, Mode mode) {
  elv::FileHeader header;
  elv::read_file_header(film, header);
  use_prefetch(mode == PREFETCH);
  if (mode == PREFETCH) {
    wait_area = decoder.prefetch->fetcher.wait;
    decoder.prefetch->fetcher.wait = timed_wait_area;
  }
  prediction_timing = {mode == CACHE_TWICE, 0, 0};
  area_wait_cycles = 0;

  Result result = {};
  int64_t total = 0, waiting = 0;
  const uint8_t* data = film + elv::FILE_HDR;
  uint32_t frame = 0;
  for (; frame < header.frames; frame++) {
    data = elv::skip_group_header(data, film_size - (data - film));
    const uint32_t bytes = elv::HDR + elv::Decoder::peek(data).size;
    if (bytes > PACKET_BYTES || bytes > film_size - (data - film)) break;
    memcpy(packet, data, bytes);
    uint32_t cycles = esp_cpu_get_cycle_count();
    const elv::FrameInfo info = decode_frame(decoder, packet, bytes);
    cycles = esp_cpu_get_cycle_count() - cycles;
    if (!info.ok) break;
    data += bytes;
    total += cycles;
    if (cycles > result.worst) result.worst = cycles;
    if (mode == CACHE_TWICE) waiting += (int32_t)(prediction_timing.first - prediction_timing.second);
    if (mode == PREFETCH) waiting += area_wait_cycles;
    prediction_timing.first = prediction_timing.second = area_wait_cycles = 0;
    shown_slot = info.store;
    if (frame % 16 == 0) {
      uint32_t hash = 0;
      const elv::PixelWord* words = (const elv::PixelWord*)slots[info.store];
      for (int k = 0; k < video_w * video_h * 3 / 8; k++) hash = hash * 31 + words[k];
      result.hash = result.hash * 31 + hash;
      vTaskDelay(1);
    }
  }
  result.ok = frame == header.frames;
  result.average = total / 1e6 / header.frames;
  result.waiting = waiting / 1e6 / header.frames;
  if (!result.ok) printf("  %s: FAILED at frame %lu\n", label, (unsigned long)frame);
  else if (mode == CACHE_TWICE) printf("  %-34s %6.3f Mcycles/frame\n", label, result.waiting);
  else
    printf("  %-34s %6.3f Mcycles/frame, worst %6.2f\n", label, result.average, result.worst / 1e6);
  return result;
}

static void test_task(void*) {
  bool correct = true;
  uint32_t hash = 0;
  for (int busy = 0; busy < 2; busy++) {
    screen_on = busy;
    printf("\nPSRAM %s:\n", busy ? "shared with screen refresh traffic" : "used only by the decoder");
    const Result cache = decode_film("prefetch off", CACHE);
    const Result twice = decode_film("  waiting for reference pixels", CACHE_TWICE);
    const Result prefetch = decode_film("prefetch on", PREFETCH);
    printf("  %-34s %6.3f Mcycles/frame\n", "  waiting for the prefetch", prefetch.waiting);
    printf("  => the prefetch changes decode time by %+.1f%%, the worst frame by %+.1f%%\n",
           100 * (prefetch.average / cache.average - 1), 100.0 * prefetch.worst / cache.worst - 100);
    if (!busy) hash = cache.hash;
    for (const Result& r : {cache, twice, prefetch}) correct &= r.ok && r.hash == hash;
  }
  screen_on = false;
  printf("\nscreen reads that took longer than their time slot: %lu\n", (unsigned long)late_strips);
  printf("pictures %s, hash %08lx (sample film: 11d5c25c)\nDONE\n", correct ? "IDENTICAL" : "DIFFER: BUG",
         (unsigned long)hash);
  vTaskDelete(nullptr);
}

extern "C" void app_main() {
  elv::FileHeader header;
  if (!map_film() || !elv::read_file_header(film, header)) {
    printf("no ELV3 film in the video partition\n");
    return;
  }
  if (header.W % 32 || header.W > elv::MAXW) {
    printf("the width must be a multiple of 32, at most %d\n", elv::MAXW);
    return;
  }
  video_w = header.W;
  video_h = header.H;
  packet = (uint8_t*)heap_caps_malloc(PACKET_BYTES, MALLOC_CAP_SPIRAM);
  strip = (uint8_t*)heap_caps_aligned_alloc(16, video_w * STRIP_LINES * 3 / 2, MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA);
  if (!packet || !strip || !init_decoder() || !init_prefetch()) {
    printf("out of memory\n");
    return;
  }
  start_row_task();
  screen_dma.init();
  esp_timer_handle_t timer;
  esp_timer_create_args_t timer_args = {};
  timer_args.callback = fetch_strip;
  timer_args.name = "screen";
  ESP_ERROR_CHECK(esp_timer_create(&timer_args, &timer));
  ESP_ERROR_CHECK(esp_timer_start_periodic(timer, 1000000 / REFRESH_HZ * STRIP_LINES / SCREEN_LINES));
  printf("%dx%d, %lu frames. A frame may take 10 Mcycles at 24 fps.\n", video_w, video_h, (unsigned long)header.frames);
  xTaskCreatePinnedToCore(test_task, "test", 8192, nullptr, 10, nullptr, 1);
}
