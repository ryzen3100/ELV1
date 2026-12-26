// Video decoding task: takes packets, waits for a free frame slot, decodes on core 1. The decoder itself: frame_decoder.cpp.
#include <stdio.h>

#include "esp_cpu.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "frame_decoder.h"
#include "packets.h"
#include "player.h"

static void decoder_task(void*) {
  int held_until[elv::NREF];  // frame number in the slot; freed once a later frame is on screen
  for (int& number : held_until) number = -1000;

  for (int count = 0;; count++) {
    Packet packet;
    video_packets.pop(packet);
    if (flushing) {
      video_packets.release(packet);
      continue;
    }
    if (packet.restart) {
      for (int& number : held_until) number = -1000;
    } else if (packet.first) {
      // The start of the film does not reference its end but uses the same slots. Sorting the slots by
      // release order keeps the wait for the last frames from stalling the first ones.
      for (int i = 0; i < elv::NREF; i++)
        for (int k = i + 1; k < elv::NREF; k++)
          if (held_until[k] < held_until[i]) {
            const int number = held_until[i];
            held_until[i] = held_until[k];
            held_until[k] = number;
            uint8_t* slot = decoder.slot[i];
            decoder.slot[i] = decoder.slot[k];
            decoder.slot[k] = slot;
          }
    }
    const int store = elv::Decoder::peek(packet.data).store;
    while (shown_frame <= held_until[store] && !flushing) vTaskDelay(1);
    if (flushing) {
      video_packets.release(packet);
      continue;
    }

    uint32_t cycles = esp_cpu_get_cycle_count();
    const auto info = decode_frame(decoder, packet.data, packet.size);
    cycles = esp_cpu_get_cycle_count() - cycles;
    if (!info.ok) stats.bad_frames++;
    stats.video_bytes += packet.size;
    stats.decode_cycles += cycles;
    stats.decode_count++;
    if (cycles > stats.decode_max) stats.decode_max = cycles;

    const int number = packet.number + info.disp;
    held_until[store] = number;
    ReadyFrame& frame = ready[number % READY_COUNT];
    frame.pixels = decoder.slot[store];
    frame.number = number;
    decoded_frames = decoded_frames + 1;
    video_packets.release(packet);  // last: if the queue is drained, the decoder has stopped too
    if (count % 32 == 0) vTaskDelay(1);  // give the idle task some time
  }
}

void start_decoder() {
  start_row_task();
#ifdef ELV_PREFETCH
  // Last, once the other buffers have their internal RAM: the player also works without it.
  if (!init_prefetch()) printf("no memory for the reference prefetch, continuing without\n");
  else use_prefetch(true);
#endif
  xTaskCreatePinnedToCore(decoder_task, "decoder", 8192, nullptr, 10, nullptr, 1);
}
