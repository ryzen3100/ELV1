// The decoder with its hardware (frame_decoder.cpp). Used by the player and by esp32s3_prefetch_test.
#pragma once
#include <stddef.h>

#include "elv_dec.h"

extern elv::Decoder decoder;  // init_decoder() (player.h) prepares it
void start_row_task();        // needed before the first frame

// decode.cpp. decode_frame() runs on core 1.
elv::FrameInfo decode_frame(elv::Decoder& decoder, const uint8_t* data, size_t size);
void finish_row(elv::Decoder& decoder, int row);

#ifdef ELV_PREFETCH
bool init_prefetch();  // false: not enough internal RAM
void use_prefetch(bool on);  // between two frames
#endif
