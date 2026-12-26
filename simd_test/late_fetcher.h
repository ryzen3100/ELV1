// Stand-in for the DMA of decoder/elv_prefetch.h on PC, as unhelpful as the interface allows: a copy is made
// only when it is waited for, and until then its buffer holds garbage. Pixels that are used without waiting, or
// overwritten while still needed, change the frame hashes.
#pragma once
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace late_fetcher {

static elv::Prefetch memory;
static elv::RefFetcher::Plane queued[elv::Prefetch::AREAS][3];
static bool pending[elv::Prefetch::AREAS];
static long areas, rows, bytes, polls;

static void fetch(void*, int buffer, const elv::RefFetcher::Plane* planes) {
  if (pending[buffer]) abort();
  pending[buffer] = true;
  areas++;
  int total_rows = 0;
  for (int i = 0; i < 3; i++) {
    const auto& p = queued[buffer][i] = planes[i];
    if (((uintptr_t)p.dst | (uintptr_t)p.src | p.bytes | p.stride) & 15) abort();
    memset(p.dst, 0xA5, p.bytes * p.rows);
    total_rows += p.rows;
    bytes += p.bytes * p.rows;
  }
  rows += total_rows;
  if (total_rows > 2 * elv::Prefetch::AREA_ROWS) abort();
}

// Answers in an irregular pattern, so that areas are closed at all sizes.
static bool poll(void*) { return (++polls * 2654435761u >> 13 & 3) == 0; }

static void wait(void*, int buffer) {
  if (!pending[buffer]) return;
  pending[buffer] = false;
  for (const auto& p : queued[buffer])
    for (int y = 0; y < p.rows; y++) memcpy(p.dst + y * p.bytes, p.src + y * p.stride, p.bytes);
}

static void start(elv::Decoder& decoder) { decoder.start_prefetch(&memory, {nullptr, fetch, poll, wait}); }

static void print_statistics(int frames) {
  fprintf(stderr, "prefetch, per frame: %ld areas, %ld rows, %ld bytes\n", areas / frames, rows / frames, bytes / frames);
}

}  // namespace late_fetcher
