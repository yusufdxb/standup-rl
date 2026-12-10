// On-device inference benchmark over representative MLP sizes. Runs in the
// caller's task (loop), so the control task may preempt it: the minimum and
// median are the meaningful numbers, the max includes preemption.
#include <algorithm>

#include "app.h"

String bench_run(int iters) {
  iters = constrain(iters, 10, 5000);
  struct Arch { const char* name; int dims[5]; int nl; uint8_t act; };
  static const Arch archs[] = {
      {"10-32-32-2 tanh", {10, 32, 32, 2}, 3, sc::ACT_TANH},
      {"10-64-64-2 tanh", {10, 64, 64, 2}, 3, sc::ACT_TANH},
      {"10-64-64-2 relu", {10, 64, 64, 2}, 3, sc::ACT_RELU},
      {"10-128-128-2 tanh", {10, 128, 128, 2}, 3, sc::ACT_TANH},
      {"10-128-128-2 relu", {10, 128, 128, 2}, 3, sc::ACT_RELU},
      {"10-256-256-2 relu", {10, 256, 256, 2}, 3, sc::ACT_RELU},
      {"10-32-32-2 relu", {10, 32, 32, 2}, 3, sc::ACT_RELU},
      {"10-64-64-64-2 elu", {10, 64, 64, 64, 2}, 4, sc::ACT_ELU},
  };
  String s = "{\"iters\":" + String(iters) + ",\"cpu_mhz\":" + ESP.getCpuFreqMHz() + ",\"results\":[";
  uint32_t* t = (uint32_t*)malloc(4 * iters);
  if (!t) return "{\"ok\":false,\"msg\":\"oom\"}";
  float in[10], out[256];
  for (int i = 0; i < 10; ++i) in[i] = 0.1f * i - 0.4f;
  bool first = true;
  for (int qi = 0; qi < 2; ++qi)
  for (const Arch& a : archs) {
    const bool q8 = qi == 1;
    sc::BenchNet net;
    uint32_t heap0 = ESP.getFreeHeap();
    if (!net.build(a.dims, a.nl, 42, q8)) {
      s += String(first ? "" : ",") + "{\"arch\":\"" + a.name + "\",\"q8\":" + (q8 ? "true" : "false") + ",\"error\":\"oom\"}";
      first = false;
      continue;
    }
    uint32_t bytes = heap0 - ESP.getFreeHeap();
    uint32_t params = 0;
    for (int l = 0; l < a.nl; ++l) params += a.dims[l] * a.dims[l + 1] + a.dims[l + 1];
    for (int k = 0; k < iters; ++k) {
      uint32_t t0 = micros32();
      net.run(in, out, a.act);
      t[k] = micros32() - t0;
      if ((k & 15) == 15) yield();
    }
    std::sort(t, t + iters);
    uint32_t spol = 160;
    for (int l = 0; l < a.nl; ++l) spol += q8 ? ((a.dims[l] * a.dims[l + 1] + 3) & ~3) + 8 * a.dims[l + 1] : 4 * (a.dims[l] * a.dims[l + 1] + a.dims[l + 1]);
    s += String(first ? "" : ",") + "{\"arch\":\"" + a.name + "\",\"q8\":" + (q8 ? "true" : "false") + ",\"params\":" + params + ",\"ram_bytes\":" + bytes +
         ",\"flash_bytes_spol\":" + spol + ",\"us_min\":" + t[0] + ",\"us_med\":" + t[iters / 2] +
         ",\"us_p99\":" + t[(iters * 99) / 100] + ",\"us_max\":" + t[iters - 1] + ",\"out0\":" + String(out[0], 6) + "}";
    first = false;
    net.free_all();
  }
  free(t);
  return s + "],\"heap_free\":" + ESP.getFreeHeap() + "}";
}
