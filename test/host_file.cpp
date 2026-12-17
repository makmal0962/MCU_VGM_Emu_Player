#include <stdio.h>
#include <string.h>
#include <vector>
#include "../src/VgmCore.h"

int main(int argc, char** argv) {
  FILE* f = fopen(argv[1], "rb");
  std::vector<uint8_t> v; int c; while ((c = fgetc(f)) != EOF) v.push_back(c); fclose(f);
  auto u32 = [&](uint32_t o) { return (uint32_t)v[o] | (uint32_t)v[o+1] << 8 | (uint32_t)v[o+2] << 16 | (uint32_t)v[o+3] << 24; };
  uint32_t ver = u32(8);
  VgmHeader h;
  h.psgClock = u32(0x0C) & 0x3FFFFFFF;
  h.ymClock = ver >= 0x110 ? (u32(0x2C) & 0x3FFFFFFF) : 0;
  uint32_t loop = u32(0x1C);
  h.loopOffset = loop ? 0x1C + loop : 0;
  uint32_t data = ver >= 0x150 ? u32(0x34) : 0;
  h.dataOffset = data ? 0x34 + data : 0x40;
  static Ring ring; static VgmCore core(ring);
  size_t pos = h.dataOffset;
  auto feed = [&]() { while (ring.writable() && pos < v.size()) { uint32_t n = ring.writable(); if (n > 512) n = 512; if (n > v.size()-pos) n = v.size()-pos; memcpy(ring.writePtr(), v.data()+pos, n); pos += n; ring.commit(n);} if (pos >= v.size()) ring.eof = true; };
  feed();
  core.start(h, atoi(argv[2]));
  std::vector<int16_t> out; int seeks = 0;
  while (!core.finished() && out.size() < 20000000) {
    if (ring.seekReq) { pos = ring.seekTo; ring.head = ring.tail = 0; ring.eof = false; seeks++; feed(); ring.seekReq = false; }
    feed();
    int16_t l, r; core.render(l, r); out.push_back(l); out.push_back(r);
  }
  FILE* o = fopen("/tmp/f.raw", "wb"); fwrite(out.data(), 2, out.size(), o); fclose(o);
  printf("sr=%u samples=%zu seeks=%d\n", core.sampleRate(), out.size()/2, seeks);
}
