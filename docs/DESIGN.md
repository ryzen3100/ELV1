# How ELV1 works

## Codec
A deliberately chosen subset of the ideas in H.264 and HEVC, picked for what an ESP32-S3 can decode cheaply.

- 16x16 macroblocks with 16x16, 16x8, 8x16 and 8x8 motion partitions; forward, backward and bidirectional prediction; merge and skip with 4 candidates
- Quarter-pel luma with a multiplication-free 6-tap filter, 1/8-pel chroma
- 4x4, 8x8 and 16x16 integer DCT, 12 intra modes, in-loop deblocking
- Context-adaptive binary range coder with two-rate probabilities
- Hierarchical B pyramid of 8 frames, 16 where little changes; 12 frame slots
- The decoder uses no heap, no floating point and no division

### The encoder knows the chip
Every mode decision minimises `J = distortion + λ·bits + μ·cycles`. The cycle term comes from a model fitted to 2,877
frames timed on a real ESP32-S3; 90% of its frame predictions are within ±10%. The encoder also simulates the
player's frame queue and predicts whether the rest of a group will be on time. Small misses are corrected frame by
frame; after a large one the group is encoded again with cheaper choices for all its frames.

This is the main difference from using an existing encoder: x264 can restrict its tools, but it does not know what
a particular block costs on this CPU and this memory bus.

## File format
Header (32 bytes), groups, seek index. Each group starts with an I frame (at most 240 frames), decodes on its own and
carries the audio of the same time span: standard Opus packets, CELT-only, mono, 48 kHz, 20 ms. Groups store the number
of their first frame and first audio packet, so sound and picture stay aligned after a seek or a damaged section.
The four-byte signature is `ELV3` (third revision of the container). Field layout: `FileHeader` and `GroupHeader`
in `decoder/elv_dec.h`. Sides are multiples of 16, up to 2048.

## Player

    SD -> PSRAM ring -> core 1: entropy decoding, prediction, inverse DCT
                          | one macroblock row, internal RAM
                        core 0: deblocking -> DMA -> frame slot (PSRAM)
                        frame slot -> DMA -> core 0: YUV to RGB (SIMD) -> RGB panel

- **No full-screen framebuffer.** The panel is fed from 10-line buffers in internal RAM. Only the YUV frame is read from PSRAM.
- **The panel refreshes at a multiple of the film rate** (47.95 Hz for 23.976 fps), so every frame stays up equally long.
- **The frame queue absorbs peaks.** A single frame may take longer than its 42 ms slot without a visible stall.

## What made the encoder fast
720 frames of Tears of Steel (five scenes, 800x448, `-q 22`), 22 threads on a Xeon X5650, before and after:

| | Before | After |
|---|---|---|
| Wall time | 57.7 s | 9.3 s |
| CPU time | 231 s | 35 s |
| Peak memory | 940 MB | 688 MB |
| File size | 1.693 MB | 1.677 MB |
| PSNR Y / YUV | 39.07 / 39.91 dB | 39.10 / 39.97 dB |
| Frames predicted to arrive late | 8 | 0 |

At equal quality over `-q 19..28` the bitrate changes by +0.8% (YUV PSNR), -0.3% (SSIM) and +2.8% (VMAF): compression
is about the same, not better.

- **Correcting frames instead of groups.** Half of all encoding work used to be thrown away.
- **Effort follows the bits** (`EFFORT` in `frame_encoder.cpp`). P frames are 1 in 8 but take 40% of the bits.
- **Blocks that must quantize to zero are recognized** from their energy, before any transform.
- **Integer SIMD transform**, cost tables for quantization, and 8 search planes per frame instead of 16.

**Tried and dropped:** stopping SATD once it exceeds the best cost (slower, and 1% larger files), profile-guided and
link-time optimization (no gain), taking skip in B frames whenever coding the residual does not pay off (visible blocks in
dark areas), raising QP only for the frames left in a group (the same). Averages hid the last two; look at single frames.

## What made the decoder fast
Measured on the board, on different scenes and versions, so the rows do not add up.

| Change | Effect |
|---|---|
| Run the decoder from internal RAM instead of flash | Decode time roughly halved in heavy scenes |
| SIMD for the inverse DCT and deblocking | About 11% faster decoding |
| Deblocking and PSRAM writes on the second core | 8.33 → 7.34 Mcycles/frame |
| DMA for PSRAM writes and display reads | 7.45 → 6.66 Mcycles/frame, core 0 load 79% → 52% |
| Ten times larger μ in the encoder | 7–9% less CPU for 3% more bits |

PSRAM is the bottleneck: before DMA, about 45% of the decode time was PSRAM traffic. It also bounds what is left to gain.
The bus moves at most 160 MB/s; reading and writing one 800x448 frame takes 6.7 ms of that, or 1.6 Mcycles. Even a
decoder that computed nothing could be only about 4 times faster than the 6.66 Mcycles above.

### Not yet timed on the board
These are measured as instructions executed in Espressif's emulator, which does not model PSRAM or cache delays:

| Change | Instructions per frame, decoding core |
|---|---|
| Stages kept out of line (`ELV_STAGE`), skipped MBs predicted in runs, cheaper row bookkeeping | 2.97 M -> 2.42 M (quiet scene), 3.86 M -> 3.25 M (busy) |

The compiler used to merge the decoder into one function whose stack frame was too large for short loads. The code in
internal RAM is also 9 KB smaller. The encoder's cycle model (`cost_model.h`) still describes the older decoder: it is on
the safe side, and refitting it to new timings should turn the saving into picture quality.

### Reference prefetch: built, off, waiting for a measurement
`ELV_PREFETCH` (`decoder/elv_prefetch.h`) parses a row ahead of its reconstruction and lets a DMA copy the reference
areas to internal RAM meanwhile, so that the core does not stand still on cache misses. The format and the pictures are
the same. **Nobody has timed it on a board yet**, and an earlier attempt at prefetching was slower (below). Known so far:

| Per frame | Quiet scene | Busy scene | Sample film |
|---|---|---|---|
| Extra instructions, decoding core (emulator) | 0.45 M | 0.50 M | 0.55 M |
| Reference bytes, cache misses (simulated 64 KB cache) | 672 KB | 614 KB | 745 KB |
| Reference bytes, prefetch | 833 KB | 739 KB | 918 KB |

So it pays off only if the core waits for reference pixels for clearly longer than about 0.7 Mcycles per frame.
`esp32s3_prefetch_test` measures that wait and compares both ways, with the player's own decoder code:

    cd esp32s3_prefetch_test && idf.py build flash
    parttool.py --port PORT write_partition --partition-name video --input ../sample/tears_of_steel_60s.elv
    idf.py monitor

Everything it needs to decide is in the lines starting with `=>`; the last lines must say `IDENTICAL` and `DONE`. In the
player, `idf.py -DELV_PREFETCH=1 build` turns it on and `-DELV_PREFETCH=0` off. It takes 35 KB more internal RAM (23 KB of
buffers, 12 KB of code and descriptors) and the last free pair of DMA channels, which an I2S amplifier would also want.
If the buffers do not fit, the player says so and runs without. The width must be a multiple of 32.

Rows are short and each one is a PSRAM access of its own, so areas are joined across neighboring MBs and kept aligned.
Alignment also avoids a [reported](https://github.com/lovyan03/LovyanGFX/releases/tag/1.2.31) stall of the S3's GDMA on
PSRAM reads that start 8-15 bytes before a 64-byte boundary.

**Tried and dropped:** PSRAM at 120 MHz (5% faster, experimental in ESP-IDF, sensitive to temperature), prefetching
reference blocks (slower), removing bidirectional prediction (9% more bits for 4–5% CPU), removing 8x8 partitions (no gain).

**Traps:** `ee.vldbc.8` does not advance its address register. SIMD stores silently ignore the low address bits.
Raising the priority of our own DMA channel starves the panel. The panel does not accept a 25 Hz refresh reliably.

**Larger blocks, looked at but not built:** in the 720 test frames, 33% of the picture lies in aligned 32x32 blocks that are
skipped with identical motion, and 12% in 64x64 ones. Skipped macroblocks take only 6% of the bits and are already predicted in
runs of 3.6 on average, and larger blocks do not reduce PSRAM traffic. 32x32 skip and merge might save 3-15% (an estimate,
not a measurement); 64x64 does not look worth its cost.

## Using the decoder in your own project
`decoder/` is self-contained. Include `elv_dec.h`, add `elv_pie.S`, define `ELV_PIE`, and set `ELV_MAXW` to your widest
video (it sizes internal RAM). `esp32s3_bench/main/main.cpp` is the smallest complete example.

- Frames need 12 × width × height × 1.5 bytes of PSRAM, 6.5 MB at 800x448.
- `Work` must be 16-byte aligned, frame slots 64-byte aligned with 64 spare bytes at the end. Do not call from an ISR.
- Before `slot[store]` is overwritten, the frame it held must be off the screen. Frames arrive in decode order; show them by `disp`.
- `ELV_ROW_WORKER` moves deblocking and PSRAM writes to the other core through `Decoder::worker`. With a DMA `write`
  callback, allocate `Work` with `MALLOC_CAP_DMA` and invalidate the cache for the written range before `wait` returns.
- Check `ok` after `decode(data, bytes_left)`. The decoder was fuzzed under ASan, but it has not had a security audit.

## Tests
The SIMD assembly is generated by `simd_test/gen_pie.py` and can be run on a PC: a small simulator executes
`elv_pie.S` and the result is compared with plain C++, frame by frame.

    cd decoder
    for t in hash pietest; do g++ -std=c++17 -O2 -w -I. -I../simd_test -o ../simd_test/$t ../simd_test/$t.cpp; done
    ../simd_test/hash ../sample/tears_of_steel_60s.elv > /tmp/a
    ../simd_test/pietest ../sample/tears_of_steel_60s.elv | cut -d' ' -f1 > /tmp/b && cmp /tmp/a /tmp/b && echo identical

`simd_test/late_fetcher.h` stands in for the DMA when the tests are built with `-DELV_PREFETCH`: it copies as late as the
interface allows and fills the buffer with garbage until then.

On the board (the expected picture hash for the sample is `11d5c25c`):

    cd esp32s3_bench && idf.py build flash
    parttool.py write_partition --partition-name=video --input ../sample/tears_of_steel_60s.elv
    parttool.py write_partition --partition-name=audio --input ../sample/tears_of_steel_60s.ela
    idf.py monitor

The same firmware runs without a board in Espressif's QEMU (release 9.2.2-20261109 or later, for the SIMD instructions).
With `-icount shift=2,sleep=off`, the cycle counter advances by a fixed amount per instruction (1 per 6.2):

    qemu-system-xtensa -nographic -machine esp32s3 -m 8M -global driver=ssi_psram,property=is_octal,value=true \
      -drive file=flash.bin,if=mtd,format=raw -icount shift=2,sleep=off

The benchmark is there to check correctness and compare decoder changes. It does not use the player's DMA transfers or
its placement of the decoder in internal RAM, so it is slower than the player: the sample takes about 10.2 Mcycles per
frame here with two cores, just over the real-time budget of 10, and frames are reported as late.
