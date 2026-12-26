# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

ELV1 is a custom video codec that plays 800x448, 24 fps film on an ESP32-S3 in software: a PC encoder, a portable decoder with ESP32-S3 SIMD (PIE) kernels, and a player for the Waveshare ESP32-S3-Touch-LCD-7. `docs/DESIGN.md` covers the codec, file format, player pipeline, measured gains and ideas already tried and dropped; read it before proposing optimisations.

## Commands

PC tools (Linux/macOS, SSE2 or NEON):

```sh
make -C encoder                                   # elvenc, elvdec
tools/encode.sh movie.mp4 FILM.ELV [quality]      # full conversion; needs ffmpeg and libopus
encoder/elvenc in.y4m -q 22 -o out.elv            # sides must be multiples of 16; options: encoder/options.cpp
encoder/elvdec out.elv in.y4m [out.y4m [out.ela]] # decode and print PSNR against the original
python3 tools/compare.py source.mov [work_dir]    # rate-distortion comparison with x264/x265
```

Firmware (ESP-IDF 5.5): `cd esp32s3_player && idf.py build flash monitor`. Same for `esp32s3_bench`, which reads the sample from flash partitions; `docs/DESIGN.md` has the `parttool.py` commands and the expected picture hash.

### Tests

There is no test framework, linter or CI. The main check is that the plain C++ decoder and the SIMD kernels (run on the PC by an interpreter) give identical frame hashes. Run from `decoder/`, because the tests load `elv_pie.S` from the current folder:

```sh
cd decoder
for t in hash pietest; do g++ -std=c++17 -O2 -w -I. -I../simd_test -o ../simd_test/$t ../simd_test/$t.cpp; done
../simd_test/hash ../sample/tears_of_steel_60s.elv > /tmp/a & \
../simd_test/pietest ../sample/tears_of_steel_60s.elv | cut -d' ' -f1 > /tmp/b & wait
cmp /tmp/a /tmp/b && echo identical
```

`pietest` takes about 30 s on the sample. Build variants:

- `pietest.cpp` with `-DLATE`: the `ELV_ROW_WORKER` path, with rows finished as late as allowed. Output must match too.
- any of them with `-DELV_PREFETCH`: the reference prefetch, with a worst-case stand-in for the DMA. Output must match too.
- `fuzz.cpp` with `-fsanitize=address`: corrupt streams through the scalar decoder; add `-DPIEF` for the SIMD path (much slower, use fewer runs). Usage `fuzz input.elv seed runs`; the input must be 480x272, so the bundled sample does not work.

Identical hashes only show that scalar and SIMD agree. To see whether a change altered decoding itself, compare `hash` output from before and after it.

## Architecture

**The decoder is shared source, not a library.** `decoder/elv.h` holds the bitstream constants and includes all arithmetic that encoder and decoder must compute bit-exactly: `elv_motion.h` (motion compensation, SIMD declarations), `elv_idct.h`, `elv_intra.h`, `elv_deblock.h`, `elv_mvpred.h`. `decoder/elv_dec.h` adds parsing and the `Decoder` class. The encoder, `elvdec.cpp`, the tests and both firmware projects include these headers directly.

- Changing arithmetic in these headers changes the bitstream: existing files, including `sample/`, stop decoding correctly.
- The syntax writers in `encoder/syntax.h` mirror the readers in `elv_dec.h`; change both together.
- Keep `ELV_STAGE` functions out of line: if GCC merges them, the decoder gets about 10% slower on the chip.
- The decoder must stay free of heap, floating point, division and libc.
- Compile-time switches: `ELV_PIE` (SIMD kernels), `ELV_ROW_WORKER` (deblocking and frame writes on the other core), `ELV_PREFETCH` (reference pixels copied to internal RAM ahead of use, `elv_prefetch.h`; off in the player until timed with `esp32s3_prefetch_test`), `ELV_MAXW` (sizes `Work`, which lives in internal RAM).

**SIMD kernels.** `decoder/elv_pie.S` is generated; edit `simd_test/gen_pie.py` and run `cd decoder && python3 ../simd_test/gen_pie.py`. A new or changed kernel touches its declaration in `elv_motion.h`, the host shim in `simd_test/pie_host.h`, and possibly the interpreter in `simd_test/pie_sim.h` if it uses a new instruction. `esp32s3_player/main/yuv_rgb565.S` is separate from the generator.

**The encoder models the chip.** Decisions minimise `distortion + λ·bits + μ·cycles`. The cycle model in `encoder/cost_model.h` was fitted to timings on the board, with deblocking costed at zero because it runs on the other core. `gop.cpp` also simulates the player's frame queue, picks the quality of each frame so that none arrives late, and re-encodes what misses. `EFFORT` in `frame_encoder.cpp` sets how thoroughly each frame type is searched. Judge changes by worst single frames too, not only by averages: these hid visible blocks before. The module list is at the top of `elvenc.cpp`. A change to decoder speed or to how work is split between the cores can make this model stale. Encoder output must not depend on the thread count.

**Player** (`esp32s3_player/main/`; tasks and their files are listed at the top of `main.cpp`, shared state is in `player.h`). Core 1 decodes into macroblock rows in internal RAM; core 0 deblocks, writes to PSRAM by DMA, and converts YUV to RGB straight into the panel's bounce buffers. There is no RGB framebuffer. `linker.lf` places whole files (`decode`, `ui`, `elv_pie`, `yuv_rgb565`) in internal RAM, so hot code belongs in those files; running the decoder from flash roughly doubles decode time in heavy scenes. The bench project does not use this placement or DMA, so its timings are slower than the player's.

**Audio.** `esp32s3_bench/components/elv_audio` is a fixed-point, CELT-only decoder trimmed from libopus (BSD license) and is also used by the player through `EXTRA_COMPONENT_DIRS`. `audio_enc/elvaenc.c` produces the `.ela` packets that `elvenc -audio` interleaves into the `.elv`. `audio_enc/cmpa.c` compares the trimmed decoder with full libopus.

The container's magic is `ELV3` (third container revision), although the project is called ELV1.
