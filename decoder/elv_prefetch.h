// ELV decoder: prefetching of reference pixels. Part of elv_dec.h, only with ELV_PREFETCH.
//
// Without it, motion compensation reads the reference frames from PSRAM through the cache and the core
// stands still on every miss. With it, the row is parsed ahead: the motion and coefficients of inter MBs are
// queued, a DMA copies the reference areas they need to internal RAM, and the MBs are reconstructed as late as
// the buffers allow. Results are the same, only the source of the pixels and the order of the work differ.
//
//   queue_run()         parsing: find or open areas that cover the MBs
//   RefFetcher::fetch   area complete: queue its copy
//   reconstruct_oldest  wait for the copy, predict, add the residual
//
// Short rows are expensive to fetch: every row is a PSRAM access of its own. So the windows of neighboring MBs
// are joined into one area as long as that does not fetch more than separate areas would.
//
// Intra MBs read the reconstructed pixels on their left: the queue is emptied before them and at the row end.
#pragma once

namespace elv {

// Copies areas of reference frames to internal RAM, in the background.
struct RefFetcher {
  struct Plane {
    uint8_t* dst;        // internal RAM, 16-byte aligned; rows are packed one after the other
    const uint8_t* src;  // frame slot, 16-byte aligned
    int stride, bytes, rows;  // step between rows of src; bytes per row, a multiple of 16
  };
  void* ctx;
  // Queue the copy of the three planes of an area. Returns immediately. A buffer (0..AREAS-1) is queued again
  // only after wait() returned for it.
  void (*fetch)(void* ctx, int buffer, const Plane* planes);
  // Called often: start what is queued if the last copies are done. Returns true if nothing is in progress.
  bool (*poll)(void* ctx);
  // Wait until the copy to `buffer` is done
  void (*wait)(void* ctx, int buffer);
};

// Working memory of the prefetch; internal RAM that the DMA can write, 16-byte aligned.
struct Prefetch {
  enum {
    AREAS = 4,           // at least 4: two lists of the MB being parsed + the last area of each list
    AREA_BYTES = 4608,   // luma + chroma of 128x24, see longest_run()
    AREA_ROWS = 32,      // luma; most rows of an area. Limits the DMA descriptors: AREA_ROWS * 2 per area
    ROW_COST = 48,       // cost of starting a row, in bytes
    IDLE_WIDTH = 96,     // if the DMA is idle, areas at least this wide do not wait to grow
    MAX_MB_WORDS = 424,  // residual of one MB, worst case: sixteen 4x4 blocks and chroma
    RESIDUAL_WORDS = 1024,
    NO_AREA = 255,
  };
  struct Area {
    RefPic pic;
    int x0, y0, x1, y1;   // luma pixels
    uint8_t users;        // queued MBs that read it
    bool open;            // may still grow; not fetched yet
  };
  // An inter MB, or a run of skipped MBs with the same motion. The motion stays in Window::mi.
  struct Entry {
    uint8_t mx, count;
    bool whole;           // one motion for the whole MB
    uint8_t blocks;       // number of residual blocks
    uint8_t area[2];      // per list; NO_AREA: read the frame slot
    uint16_t residual;    // first word
  };

  // Small members first: Xtensa reaches only the first 1020 bytes with one instruction.
  int first, count;      // entries [first, count) are queued; both return to 0 when the queue is empty
  int residual_pos;      // where the next MB's residual goes
  Macroblock row;        // position of the row's first MB
  uint8_t last_area[2];  // per list: the most recent area
  Area areas[AREAS];
  RefFetcher fetcher;
  Entry entries[MAXW / 16];
  // Residual blocks. First word: size (log2) | plane << 4 | x << 8 | y << 16 (pixels), second: magnitude, third:
  // max_x | max_y << 8 | number of coefficients << 16; then the coefficients: position | level << 8.
  uint32_t residual[RESIDUAL_WORDS];
  uint8_t pixels[AREAS][AREA_BYTES] ELV_ALIGN16;
  uint8_t padding[SLOT_PAD];  // SIMD reads overrun
};

// ---- Areas --------------------------------------------------------------------------------------

struct Box {
  int x0, y0, x1, y1;
  int cost() const { return (x1 - x0 + Prefetch::ROW_COST) * (y1 - y0); }
  bool contains(const Box& b) const { return b.x0 >= x0 && b.y0 >= y0 && b.x1 <= x1 && b.y1 <= y1; }
  void add(const Box& b) {
    if (b.x0 < x0) x0 = b.x0;
    if (b.y0 < y0) y0 = b.y0;
    if (b.x1 > x1) x1 = b.x1;
    if (b.y1 > y1) y1 = b.y1;
  }
  bool fits() const {
    const int w = x1 - x0, h = y1 - y0;
    return h <= Prefetch::AREA_ROWS && w * h * 3 / 2 <= Prefetch::AREA_BYTES;
  }
};

// Area complete: assign its memory and queue the copy.
ELV_STAGE void fetch_area(FrameState& fs, int list, int index) {
  Prefetch& p = *fs.prefetch;
  const RefPic& frame = fs.refs[list];
  Prefetch::Area& area = p.areas[index];
  const int w = area.x1 - area.x0, h = area.y1 - area.y0;
  area.open = false;
  area.pic.W = w;
  area.pic.H = h;
  area.pic.x = area.x0;
  area.pic.y = area.y0;
  RefFetcher::Plane planes[3];
  uint8_t* dst = p.pixels[index];
  for (int i = 0; i < 3; i++) {
    const int s = i ? 1 : 0, stride = fs.W >> s;
    area.pic.plane[i] = dst;
    planes[i].dst = dst;
    planes[i].src = frame.plane[i] + (area.y0 >> s) * stride + (area.x0 >> s);
    planes[i].stride = stride;
    planes[i].bytes = w >> s;
    planes[i].rows = h >> s;
    dst += (w >> s) * (h >> s);
  }
  p.fetcher.fetch(p.fetcher.ctx, index, planes);
}

// ---- Queue --------------------------------------------------------------------------------------

template <int Log2N>
ELV_AI void add_queued_block(Work& work, const uint32_t* block, int qstep, uint8_t* dst, int stride) {
  const int max_x = block[2] & 255, max_y = block[2] >> 8 & 255;
  const uint32_t *in = block + 3, *end = in + (block[2] >> 16);
  int32_t* const coef = work.coef;
  do {
    const int32_t entry = *in++;
    coef[entry & 255] = (entry >> 8) * qstep;
  } while (in != end);
  idct_add<(1 << Log2N)>(coef, max_x, max_y, block[1], dst, stride);
}

// Predict an inter MB (or a run of them) and add its residual.
ELV_STAGE void reconstruct_oldest(FrameState& fs) {
  Prefetch& p = *fs.prefetch;
  const Prefetch::Entry& entry = p.entries[p.first];
  RefPic refs[2];
  for (int l = 0; l < 2; l++) {
    if (entry.area[l] == Prefetch::NO_AREA) {  // list not used, or outside the frame: from the frame slot
      refs[l] = fs.refs[l];
      continue;
    }
    Prefetch::Area& area = p.areas[entry.area[l]];
    if (area.open) fetch_area(fs, l, entry.area[l]);
    p.fetcher.wait(p.fetcher.ctx, entry.area[l]);
    refs[l] = area.pic;
  }

  Macroblock mb;
  mb.mx = entry.mx;
  mb.my = p.row.my;
  mb.mi = p.row.mi + entry.mx * 2;
  mb.y = p.row.y + entry.mx * 16;
  mb.u = p.row.u + entry.mx * 8;
  mb.v = p.row.v + entry.mx * 8;
  ELV_T(STAGE_MOTION);
  if (entry.whole) {
    ELV_PREDICT(predict_run<true>(refs, fs.W, fs.H, mb.mi[0], mb.mx * 16, mb.my * 16, entry.count, mb.y, fs.y_stride,
                                  mb.u, mb.v, fs.c_stride, fs.work.scratch));
  } else {
    predict_split<true>(fs, refs, mb);
  }

  ELV_T(STAGE_IDCT);
  const uint32_t* block = p.residual + entry.residual;
  for (int i = entry.blocks; i > 0; i--) {
    const int plane = block[0] >> 4 & 3, x = block[0] >> 8 & 255, y = block[0] >> 16;
    const int stride = plane ? fs.c_stride : fs.y_stride;
    uint8_t* dst = (plane == 0 ? mb.y : plane == 1 ? mb.u : mb.v) + y * stride + x;
    switch (block[0] & 15) {
      case 4: add_queued_block<4>(fs.work, block, fs.qstep, dst, stride); break;
      case 3: add_queued_block<3>(fs.work, block, fs.qstep, dst, stride); break;
      default: add_queued_block<2>(fs.work, block, fs.qstep, dst, stride);
    }
    block += 3 + (block[2] >> 16);
  }
  ELV_T(STAGE_OTHER);

  for (int l = 0; l < 2; l++)
    if (entry.area[l] != Prefetch::NO_AREA) p.areas[entry.area[l]].users--;
  if (++p.first == p.count) p.first = p.count = p.residual_pos = 0;
}

// Reconstruct everything that is queued.
ELV_AI void drain(FrameState& fs) {
  while (fs.prefetch->count) reconstruct_oldest(fs);
}

// A buffer for a new area of `list`; reconstructs MBs until one is free.
ELV_AI int free_area(FrameState& fs, int list) {
  Prefetch& p = *fs.prefetch;
  p.last_area[list] = Prefetch::NO_AREA;  // about to be replaced
  for (;;) {
    for (int i = 0; i < Prefetch::AREAS; i++)
      if (!p.areas[i].users && i != p.last_area[!list]) return i;
    reconstruct_oldest(fs);
  }
}

// Find an area with the pixels of the box, or open one. The caller is counted as a user.
ELV_STAGE int place_window(FrameState& fs, int list, int x0, int y0, int x1, int y1) {
  Prefetch& p = *fs.prefetch;
  Box box = {x0, y0, x1, y1};
  if (box.x0 < 0 || box.y0 < 0 || box.x1 > fs.W || box.y1 > fs.H) return Prefetch::NO_AREA;
  // Even rows for chroma. 32 pixels keep the rows of all planes 16-byte aligned (W is a multiple of 32): SIMD uses
  // that, and GDMA has been reported to stall on PSRAM reads that start 8-15 bytes before a 64-byte boundary.
  box.x0 &= ~31;
  box.y0 &= ~1;
  box.x1 = (box.x1 + 31) & ~31;
  box.y1 = (box.y1 + 1) & ~1;
  if (!box.fits()) return Prefetch::NO_AREA;

  int index = p.last_area[list];
  if (index != Prefetch::NO_AREA) {
    Prefetch::Area& area = p.areas[index];
    const Box covered = {area.x0, area.y0, area.x1, area.y1};
    bool usable = covered.contains(box);
    if (!usable && area.open) {
      Box joined = covered;
      joined.add(box);
      usable = joined.fits() && joined.cost() <= covered.cost() + box.cost();
      if (usable) {
        area.x0 = joined.x0;
        area.y0 = joined.y0;
        area.x1 = joined.x1;
        area.y1 = joined.y1;
      }
    }
    if (usable) {
      area.users++;
      return index;
    }
    if (area.open) fetch_area(fs, list, index);
  }

  index = free_area(fs, list);
  Prefetch::Area& area = p.areas[index];
  area.x0 = box.x0;
  area.y0 = box.y0;
  area.x1 = box.x1;
  area.y1 = box.y1;
  area.users = 1;
  area.open = true;
  p.last_area[list] = index;
  return index;
}

// The luma pixels that a block needs; chroma needs no more than the corresponding ones.
ELV_AI Box motion_window(const MotionInfo& m, int list, int x, int y, int w, int h) {
  const int mvx = m.mv[list][0], mvy = m.mv[list][1];
  Box box;
  box.x0 = x + (mvx >> 2);
  box.y0 = y + (mvy >> 2);
  box.x1 = box.x0 + w;
  box.y1 = box.y0 + h;
  if (mvx & 3) box.x0 -= 2, box.x1 += 3;
  if (mvy & 3) box.y0 -= 2, box.y1 += 3;
  return box;
}

ELV_AI Prefetch::Entry& add_entry(Prefetch& p, int mx, int count, bool whole) {
  Prefetch::Entry& entry = p.entries[p.count++];
  entry.mx = mx;
  entry.count = count;
  entry.whole = whole;
  entry.blocks = 0;
  entry.residual = p.residual_pos;
  return entry;
}

// Queue `count` MBs with one motion. More than longest_run() of them may not fit in an area.
ELV_STAGE void queue_run(FrameState& fs, const MotionInfo& motion, int mx, int count) {
  Prefetch& p = *fs.prefetch;
  const MotionInfo m = motion;
  uint8_t areas[2] = {Prefetch::NO_AREA, Prefetch::NO_AREA};
  for (int l = first_list(m); l <= last_list(m); l++) {
    const Box box = motion_window(m, l, mx * 16, p.row.my * 16, count * 16, 16);
    areas[l] = place_window(fs, l, box.x0, box.y0, box.x1, box.y1);
  }
  Prefetch::Entry& entry = add_entry(p, mx, count, true);
  entry.area[0] = areas[0];
  entry.area[1] = areas[1];
}

// Longest run that fits in an area wherever it starts. Aligned to 32 pixels, 5 MBs are at most 128 x 22, 7 MBs 160 x 18.
ELV_AI int longest_run(const MotionInfo& m) { return (m.mv[0][1] | m.mv[1][1]) & 3 ? 5 : 7; }

// Queue an MB with several motions.
ELV_STAGE void queue_split(FrameState& fs, const Macroblock& mb) {
  Prefetch& p = *fs.prefetch;
  uint8_t areas[2] = {Prefetch::NO_AREA, Prefetch::NO_AREA};
  for (int l = 0; l < 2; l++) {
    Box box;
    bool used = false;
    for (int b = 0; b < 4; b++) {
      const int bx = b & 1, by = b >> 1;
      const MotionInfo& m = mb.mi[by * fs.mi_stride + bx];
      if (l < first_list(m) || l > last_list(m)) continue;
      const Box part = motion_window(m, l, mb.mx * 16 + bx * 8, mb.my * 16 + by * 8, 8, 8);
      if (used) box.add(part);
      else box = part;
      used = true;
    }
    if (used) areas[l] = place_window(fs, l, box.x0, box.y0, box.x1, box.y1);
  }
  Prefetch::Entry& entry = add_entry(p, mb.mx, 1, false);
  entry.area[0] = areas[0];
  entry.area[1] = areas[1];
}

// Read a transform block of the MB queued last, instead of decode_residual().
template <int Log2N>
ELV_STAGE void queue_residual(FrameState& fs, int cls, int plane, int x, int y) {
  Prefetch& p = *fs.prefetch;
  uint32_t* block = p.residual + p.residual_pos;
  int max_x, max_y, magnitude;
  ELV_T(STAGE_COEFS);
  uint32_t* end = read_coefs<true>(fs.work, fs.c, cls, Log2N, fs.qstep, max_x, max_y, magnitude, block + 3);
  ELV_T(STAGE_OTHER);
  block[0] = Log2N | plane << 4 | x << 8 | y << 16;
  block[1] = magnitude;
  block[2] = max_x | max_y << 8 | (uint32_t)(end - block - 3) << 16;
  p.residual_pos = end - p.residual;
  p.entries[p.count - 1].blocks++;
}

// Make room for the residual of one MB in the ring buffer; reconstructs MBs until it fits.
ELV_AI void reserve_residual(FrameState& fs) {
  Prefetch& p = *fs.prefetch;
  const int need = Prefetch::MAX_MB_WORDS;
  while (p.count - p.first > 1) {  // the last entry is the MB being parsed
    const int used_from = p.entries[p.first].residual;
    if (p.residual_pos >= used_from) {
      if (p.residual_pos + need <= Prefetch::RESIDUAL_WORDS) break;
      if (need < used_from) {
        p.residual_pos = 0;
        break;
      }
    } else if (p.residual_pos + need < used_from) {
      break;
    }
    reconstruct_oldest(fs);
  }
  if (p.count - p.first == 1) p.residual_pos = 0;
  p.entries[p.count - 1].residual = p.residual_pos;
}

ELV_AI void start_frame(Prefetch& p) {
  for (auto& area : p.areas) area.users = 0, area.open = false;
  p.last_area[0] = p.last_area[1] = Prefetch::NO_AREA;
  p.first = p.count = p.residual_pos = 0;
}

ELV_AI void start_row(Prefetch& p, int my, MotionInfo* mi, uint8_t* y, uint8_t* u, uint8_t* v) {
  p.row.my = my;
  p.row.mi = mi;
  p.row.y = y;
  p.row.u = u;
  p.row.v = v;
}

// After an MB: keep the DMA busy.
ELV_AI void poll_fetcher(FrameState& fs) {
  Prefetch& p = *fs.prefetch;
  if (!p.fetcher.poll(p.fetcher.ctx)) return;
  for (int l = 0; l < 2; l++) {
    const int index = p.last_area[l];
    if (index != Prefetch::NO_AREA && p.areas[index].open &&
        p.areas[index].x1 - p.areas[index].x0 >= Prefetch::IDLE_WIDTH)
      fetch_area(fs, l, index);
  }
}

}  // namespace elv
