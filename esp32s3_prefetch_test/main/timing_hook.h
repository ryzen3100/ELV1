// Included before every C++ file of the test. Lets main.cpp time each motion compensation call of the decoder.
#pragma once
#include <stdint.h>

#include "esp_cpu.h"

struct PredictionTiming {
  bool enabled;
  uint32_t first, second;  // cycles
};
extern PredictionTiming prediction_timing;

// When enabled, every prediction runs twice. The second run gives the same result, but finds its reference pixels
// in the cache: the difference is the time the first one spent waiting for PSRAM.
#define ELV_PREDICT(call)                                      \
  do {                                                         \
    if (!prediction_timing.enabled) {                          \
      call;                                                    \
    } else {                                                   \
      const uint32_t start_ = esp_cpu_get_cycle_count();       \
      call;                                                    \
      const uint32_t middle_ = esp_cpu_get_cycle_count();      \
      call;                                                    \
      prediction_timing.second += esp_cpu_get_cycle_count() - middle_; \
      prediction_timing.first += middle_ - start_;             \
    }                                                          \
  } while (0)
