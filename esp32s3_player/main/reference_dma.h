// DMA for the reference prefetch (elv_prefetch.h): PSRAM -> internal RAM.
//
// An area is many short rows, each with a descriptor of its own. Areas that are queued while the DMA is busy are
// chained and started together when it is done; there is no interrupt, the decoder asks after every MB.
#pragma once
#include "elv_dec.h"
#include "hal/gdma_ll.h"
#include "memory_dma.h"

class ReferenceDma : public DmaChannelPair {
 public:
  void init() {
    DmaChannelPair::init();
    int group;
    ESP_ERROR_CHECK(gdma_get_group_channel_id(rx_, &group, &pair_));
    for (auto& rows : in_)
      for (auto& row : rows) row.next = &row + 1;
  }
  void IRAM_ATTR fetch(int buffer, const elv::RefFetcher::Plane* planes) {
    // The chain that ended with this buffer is done; its descriptor must not look busy again.
    if (running_ == &out_[buffer][2]) running_ = nullptr;
    // Rows stay chained between uses, except for the last one.
    dma_descriptor_t* const first = in_[buffer];
    dma_descriptor_t* in = first;
    if (last_row_[buffer]) last_row_[buffer]->next = last_row_[buffer] + 1;
    for (int i = 0; i < 3; i++) {
      const elv::RefFetcher::Plane& plane = planes[i];
      dma_descriptor_t row = {};
      set(row, nullptr, plane.bytes);
      const elv::PixelWord header = *(elv::PixelWord*)&row.dw0;  // this loop runs about 10,000 times per frame
      uint8_t* src = (uint8_t*)plane.src;
      const int stride = plane.stride;
      for (int rows = plane.rows; rows > 0; rows--, src += stride, in++) {
        *(elv::PixelWord*)&in->dw0 = header;
        in->buffer = src;
      }
      set(out_[buffer][i], plane.dst, plane.bytes * plane.rows);
      out_[buffer][i].next = i < 2 ? &out_[buffer][i + 1] : nullptr;
    }
    in[-1].next = nullptr;
    last_row_[buffer] = in - 1;
    if (queued_in_) {
      last_in_->next = first;
      last_out_->next = out_[buffer];
    } else {
      queued_in_ = first;
      queued_out_ = out_[buffer];
    }
    last_in_ = in - 1;
    last_out_ = &out_[buffer][2];
    poll();
  }
  // Start what is queued if the DMA is free. Returns true if there is nothing to do.
  bool IRAM_ATTR poll() {
    if (running_ && in_progress(running_)) return false;
    running_ = nullptr;
    if (!queued_in_) return true;
    last_in_->dw0.suc_eof = 1;
    running_ = last_out_;
    // What gdma_start() does, without its locks and calls (about 700 instructions, 250 times per frame). Only the
    // decoder's core uses these registers.
    __sync_synchronize();
    gdma_ll_rx_set_desc_addr(&GDMA, pair_, (uint32_t)queued_out_);
    gdma_ll_rx_start(&GDMA, pair_);
    gdma_ll_tx_set_desc_addr(&GDMA, pair_, (uint32_t)queued_in_);
    gdma_ll_tx_start(&GDMA, pair_);
    queued_in_ = nullptr;
    return false;
  }
  void IRAM_ATTR wait(int buffer) {
    while (in_progress(&out_[buffer][2])) poll();
  }

 private:
  int pair_;
  static_assert(elv::Prefetch::AREA_BYTES * 2 / 3 <= 4095, "a plane must fit in one descriptor");
  static bool IRAM_ATTR in_progress(const volatile dma_descriptor_t* out) {
    return out->dw0.owner == DMA_DESCRIPTOR_BUFFER_OWNER_DMA;
  }
  dma_descriptor_t in_[elv::Prefetch::AREAS][elv::Prefetch::AREA_ROWS * 2];  // one per row
  dma_descriptor_t out_[elv::Prefetch::AREAS][3];                             // one per plane
  dma_descriptor_t* last_row_[elv::Prefetch::AREAS] = {};                     // the one with next = 0
  dma_descriptor_t *queued_in_ = nullptr, *queued_out_ = nullptr;             // not started yet
  dma_descriptor_t *last_in_ = nullptr, *last_out_ = nullptr;                 // last ones queued
  dma_descriptor_t* running_ = nullptr;                                       // last one of the running chain
};
