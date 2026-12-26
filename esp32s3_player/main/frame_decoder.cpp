// The decoder with its hardware: core 1 decodes MB rows, core 0 filters them (row_task) and DMA writes them to
// PSRAM. With ELV_PREFETCH, another DMA brings the reference pixels to internal RAM.
#include "frame_decoder.h"

#include "esp_attr.h"
#include "esp_cache.h"
#include "esp_heap_caps.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "rom/cache.h"

#include "memory_dma.h"
#include "player.h"
#ifdef ELV_PREFETCH
#include "reference_dma.h"
#endif

static elv::Work* work;
elv::Decoder decoder;
static DRAM_ATTR MemoryDma row_dma;

// Task that finishes on core 0 the MB rows decoded by core 1 (elv::RowWorker)
static TaskHandle_t row_task_handle;
static volatile int posted_row = -1, finished_row = -1;  // a finished row's DMA may still be running

// finish_row() passes the row's planes here; they are all started together.
static struct {
  void* data[3];
  uint32_t bytes[3];
} written[2];  // [row % 2]

static void IRAM_ATTR write_plane(void*, void* dst, const void* src, uint32_t n) {
  static int plane;
  if (plane == 0) row_dma.wait();
  const int row = finished_row + 1;
  written[row & 1].data[plane] = dst;
  written[row & 1].bytes[plane] = n;
  row_dma.add(dst, src, n);
  if (++plane == 3) {
    plane = 0;
    row_dma.start();
  }
}

static void row_task(void*) {
  for (;;) {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    while (finished_row < posted_row) {
      __sync_synchronize();
      finish_row(decoder, finished_row + 1);
      __sync_synchronize();
      finished_row = finished_row + 1;
    }
  }
}

static void IRAM_ATTR post_row(void*, int row) {
  if (row == 0) finished_row = posted_row = -1;  // the previous frame was done
  __sync_synchronize();
  posted_row = row;
  xTaskNotifyGive(row_task_handle);
}

static void IRAM_ATTR wait_row(void*, int row) {
  if (row < 0) return;
  while (finished_row < row) {}
  __sync_synchronize();
  if (finished_row == row) row_dma.wait();  // if the next row has started, this copy is already done
  // Drop what is left in the cache from the slot's previous frame
  static int invalidated_row;
  if (row == 0) invalidated_row = -1;
  while (invalidated_row < row) {
    const auto& w = written[++invalidated_row & 1];
    for (int plane = 0; plane < 3; plane++) Cache_Invalidate_Addr((uint32_t)w.data[plane], w.bytes[plane]);
  }
}

bool init_decoder() {
  work = (elv::Work*)heap_caps_aligned_alloc(64, sizeof(elv::Work), MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA);
  if (!work) return false;
  const size_t bytes = (elv::slot_bytes(video_w, video_h) + 63) & ~63;
  for (auto& slot : slots) {
    slot = (uint8_t*)heap_caps_aligned_calloc(elv::SLOT_ALIGN, 1, bytes, MALLOC_CAP_SPIRAM);
    if (!slot) return false;
    // keep calloc's cached zeros from later overwriting what DMA wrote
    esp_cache_msync(slot, bytes, ESP_CACHE_MSYNC_FLAG_DIR_C2M | ESP_CACHE_MSYNC_FLAG_INVALIDATE);
  }
  row_dma.init();
  decoder.init(work, video_w, video_h, slots);
  decoder.worker = {nullptr, post_row, wait_row, write_plane};
  return true;
}

void start_row_task() {
  xTaskCreatePinnedToCore(row_task, "row", 4096, nullptr, 15, &row_task_handle, 0);
}

#ifdef ELV_PREFETCH
static DRAM_ATTR ReferenceDma reference_dma;
static elv::Prefetch* prefetch;

static void IRAM_ATTR fetch_area(void*, int buffer, const elv::RefFetcher::Plane* planes) {
  reference_dma.fetch(buffer, planes);
}
static bool IRAM_ATTR poll_areas(void*) { return reference_dma.poll(); }
static void IRAM_ATTR wait_area(void*, int buffer) { reference_dma.wait(buffer); }

bool init_prefetch() {
  prefetch = (elv::Prefetch*)heap_caps_aligned_alloc(16, sizeof(elv::Prefetch), MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA);
  if (!prefetch) return false;
  reference_dma.init();
  return true;
}

void use_prefetch(bool on) {
  if (on) decoder.start_prefetch(prefetch, {nullptr, fetch_area, poll_areas, wait_area});
  else decoder.prefetch = nullptr;
}
#endif
