#include "policy.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "checksum.h"

namespace sc {

static float tanh_lut[1025];
static bool tanh_ready = false;
static void tanh_init() {
  if (tanh_ready) return;
  for (int i = 0; i <= 1024; ++i) tanh_lut[i] = tanhf((float)i * (6.0f / 1024.0f));
  tanh_ready = true;
}

float fast_tanh(float x) {
  float ax = fabsf(x);
  if (!(ax < 6.0f)) return isnan(x) ? x : (x > 0 ? tanh_lut[1024] : -tanh_lut[1024]);
  float t = ax * (1024.0f / 6.0f);
  int i = (int)t;
  float f = t - (float)i;
  float y = tanh_lut[i] + (tanh_lut[i + 1] - tanh_lut[i]) * f;
  return x < 0 ? -y : y;
}

void q8_layer(const float* x, int in, int out, const int8_t* Wq, const float* S, const float* B, uint8_t act,
              int16_t* xq, float* y) {
  float amax = 0.f;
  for (int i = 0; i < in; ++i) {
    float a = fabsf(x[i]);
    if (a > amax) amax = a;
  }
  const float s_in = amax > 0.f ? amax / 32767.0f : 1.0f;
  const float inv = amax > 0.f ? 32767.0f / amax : 0.0f;
  for (int i = 0; i < in; ++i) {
    long v = lrintf(x[i] * inv);
    xq[i] = (int16_t)(v > 32767 ? 32767 : (v < -32767 ? -32767 : v));
  }
  for (int o = 0; o < out; ++o) {
    const int8_t* row = Wq + (size_t)o * in;
    int32_t acc = 0;
    for (int i = 0; i < in; ++i) acc += (int32_t)row[i] * xq[i];
    y[o] = activate((float)acc * (S[o] * s_in) + B[o], act);
  }
}

float activate(float x, uint8_t act) {
  switch (act) {
    case ACT_RELU: return x > 0.f ? x : 0.f;
    case ACT_TANH: return fast_tanh(x);
    case ACT_ELU: return x > 0.f ? x : expf(x) - 1.f;
    default: return x;
  }
}

namespace {

struct Layout {
  size_t dims_off, mean_off, std_off, clip_off, scale_off, offset_off, w_off[kMaxLayers], s_off[kMaxLayers], b_off[kMaxLayers],
      tests_off, crc_off;
  uint32_t params;
};

#define FAIL(...)                                   \
  do {                                              \
    if (err) snprintf(err, errlen, __VA_ARGS__);    \
    return false;                                   \
  } while (0)

bool layout(const uint8_t* buf, size_t len, Layout* L, char* err, size_t errlen) {
  if (len < sizeof(PolicyHeader) + 4) FAIL("file too short (%u bytes)", (unsigned)len);
  if (len > kMaxPolicyBytes) FAIL("file too large (%u > %u bytes)", (unsigned)len, (unsigned)kMaxPolicyBytes);
  PolicyHeader h;
  memcpy(&h, buf, sizeof(h));
  if (memcmp(h.magic, "SPOL", 4) != 0) FAIL("bad magic");
  if (h.format_version != 1) FAIL("unsupported format_version %u", h.format_version);
  if (h.header_size != sizeof(PolicyHeader)) FAIL("bad header_size %u", h.header_size);
  if (h.total_len != len) FAIL("length mismatch: header %u, got %u", (unsigned)h.total_len, (unsigned)len);
  if (h.n_layers < 1 || h.n_layers > kMaxLayers) FAIL("n_layers %u out of range", h.n_layers);
  if (h.hidden_act > ACT_ELU || h.output_act > ACT_ELU) FAIL("unknown activation");
  if (h.control_hz < 10 || h.control_hz > 200) FAIL("control_hz %u out of range", h.control_hz);
  if (h.n_test > 64) FAIL("too many test vectors");
  if (h.flags & ~kFlagQ8) FAIL("unknown flags 0x%x", (unsigned)h.flags);
  const bool q8 = h.flags & kFlagQ8;
  size_t off = sizeof(PolicyHeader);
  L->dims_off = off;
  off += ((h.n_layers + 1) * 2 + 3) & ~(size_t)3;
  if (off > len) FAIL("truncated dims");
  uint16_t dims[kMaxLayers + 1];
  memcpy(dims, buf + L->dims_off, (h.n_layers + 1) * 2);
  if (dims[0] != h.obs_dim || dims[h.n_layers] != h.act_dim) FAIL("dims do not match obs/act dims");
  for (int i = 0; i <= h.n_layers; ++i)
    if (dims[i] < 1 || dims[i] > kMaxWidth) FAIL("layer width %u out of range", dims[i]);
  L->mean_off = off; off += 4 * h.obs_dim;
  L->std_off = off; off += 4 * h.obs_dim;
  L->clip_off = off; off += 4;
  L->scale_off = off; off += 4 * h.act_dim;
  L->offset_off = off; off += 4 * h.act_dim;
  uint32_t params = 0;
  for (int l = 0; l < h.n_layers; ++l) {
    uint32_t n = (uint32_t)dims[l] * dims[l + 1];
    L->w_off[l] = off;
    off += q8 ? ((n + 3) & ~(size_t)3) : 4 * n;
    L->s_off[l] = off;
    if (q8) off += 4 * dims[l + 1];
    L->b_off[l] = off; off += 4 * dims[l + 1];
    params += n + dims[l + 1];
  }
  L->tests_off = off;
  off += 4 * (size_t)h.n_test * (h.obs_dim + h.act_dim);
  L->crc_off = off;
  if (off + 4 != len) FAIL("size mismatch: expected %u bytes, got %u", (unsigned)(off + 4), (unsigned)len);
  uint32_t crc_file;
  memcpy(&crc_file, buf + off, 4);
  uint32_t crc = crc32(buf, off);
  if (crc != crc_file) FAIL("CRC mismatch (file %08x, computed %08x)", (unsigned)crc_file, (unsigned)crc);
  // All float regions must be finite; std and Q8 scales must be positive.
  auto finite = [&](size_t a, size_t b, bool positive) {
    for (size_t p = a; p < b; p += 4) {
      float v;
      memcpy(&v, buf + p, 4);
      if (!isfinite(v) || (positive && !(v > 0.f))) return p;
    }
    return (size_t)0;
  };
  size_t bad = finite(L->mean_off, L->w_off[0], false);
  for (int l = 0; !bad && l < h.n_layers; ++l) {
    if (q8) bad = finite(L->s_off[l], L->b_off[l], true);
    if (!bad) bad = finite(q8 ? L->b_off[l] : L->w_off[l], L->b_off[l] + 4 * dims[l + 1], false);
  }
  if (!bad) bad = finite(L->tests_off, L->crc_off, false);
  if (bad) FAIL("non-finite value at byte %u", (unsigned)bad);
  for (int i = 0; i < h.obs_dim; ++i) {
    float s;
    memcpy(&s, buf + L->std_off + 4 * i, 4);
    if (!(s > 1e-8f)) FAIL("obs_std[%d] must be > 0", i);
  }
  float clip;
  memcpy(&clip, buf + L->clip_off, 4);
  if (!(clip > 0.f)) FAIL("obs_clip must be > 0");
  L->params = params;
  return true;
}

bool header_checks(const uint8_t* buf, uint32_t contract, int eo, int ea, char* err, size_t errlen) {
  PolicyHeader h;
  memcpy(&h, buf, sizeof(h));
  if (contract && h.contract_id != contract)
    FAIL("contract_id %u incompatible (firmware expects %u)", (unsigned)h.contract_id, (unsigned)contract);
  if (eo && h.obs_dim != eo) FAIL("obs_dim %u != %d", h.obs_dim, eo);
  if (ea && h.act_dim != ea) FAIL("act_dim %u != %d", h.act_dim, ea);
  return true;
}

}  // namespace

bool Policy::check(const uint8_t* buf, size_t len, uint32_t contract, int eo, int ea, char* err,
                   size_t errlen) {
  Layout L;
  if (!layout(buf, len, &L, err, errlen)) return false;
  return header_checks(buf, contract, eo, ea, err, errlen);
}

Policy::~Policy() { release(); }

void Policy::release() {
  free(buf_);
  free(inv_std_);
  free(x0_);
  free(x1_);
  free(xq_);
  xq_ = nullptr;
  buf_ = nullptr;
  inv_std_ = x0_ = x1_ = nullptr;
  hdr_ = nullptr;
  len_ = 0;
}

bool Policy::load(uint8_t* buf, size_t len, uint32_t contract, int eo, int ea, char* err, size_t errlen) {
  release();
  Layout L;
  if (((uintptr_t)buf & 3) != 0 || !layout(buf, len, &L, err, errlen) ||
      !header_checks(buf, contract, eo, ea, err, errlen)) {
    if (((uintptr_t)buf & 3) != 0 && err) snprintf(err, errlen, "buffer misaligned");
    free(buf);
    return false;
  }
  const PolicyHeader* h = (const PolicyHeader*)buf;
  int maxw = 0;
  const uint16_t* dims = (const uint16_t*)(buf + L.dims_off);
  for (int i = 0; i <= h->n_layers; ++i) maxw = dims[i] > maxw ? dims[i] : maxw;
  inv_std_ = (float*)malloc(4 * h->obs_dim);
  x0_ = (float*)malloc(4 * maxw);
  x1_ = (float*)malloc(4 * maxw);
  xq_ = (int16_t*)malloc(2 * maxw);
  tanh_init();
  if (!inv_std_ || !x0_ || !x1_ || !xq_) {
    free(buf);
    release();
    if (err) snprintf(err, errlen, "out of memory");
    return false;
  }
  buf_ = buf;
  len_ = len;
  hdr_ = h;
  dims_ = dims;
  mean_ = (const float*)(buf + L.mean_off);
  const float* sd = (const float*)(buf + L.std_off);
  for (int i = 0; i < h->obs_dim; ++i) inv_std_[i] = 1.f / sd[i];
  memcpy(&clip_, buf + L.clip_off, 4);
  act_scale_ = (const float*)(buf + L.scale_off);
  act_offset_ = (const float*)(buf + L.offset_off);
  for (int l = 0; l < h->n_layers; ++l) {
    W_[l] = (const float*)(buf + L.w_off[l]);
    Wq_[l] = (const int8_t*)(buf + L.w_off[l]);
    S_[l] = (const float*)(buf + L.s_off[l]);
    B_[l] = (const float*)(buf + L.b_off[l]);
  }
  tests_ = (const float*)(buf + L.tests_off);
  params_ = L.params;
  sha256_hex(buf, len, sha_);
  return true;
}

bool Policy::infer(const float* obs, float* out) {
  if (!buf_) return false;
  const int nl = hdr_->n_layers;
  float* a = x0_;
  float* b = x1_;
  for (int i = 0; i < hdr_->obs_dim; ++i) {
    float v = (obs[i] - mean_[i]) * inv_std_[i];
    a[i] = v > clip_ ? clip_ : (v < -clip_ ? -clip_ : v);
  }
  for (int l = 0; l < nl; ++l) {
    const int in = dims_[l], on = dims_[l + 1];
    const float* W = W_[l];
    const float* B = B_[l];
    const uint8_t act = (l == nl - 1) ? hdr_->output_act : hdr_->hidden_act;
    if (hdr_->flags & kFlagQ8) {
      q8_layer(a, in, on, Wq_[l], S_[l], B, act, xq_, b);
      float* t = a; a = b; b = t;
      continue;
    }
    for (int o = 0; o < on; ++o) {
      const float* row = W + (size_t)o * in;
      float s = B[o];
      for (int i = 0; i < in; ++i) s += row[i] * a[i];
      b[o] = activate(s, act);
    }
    float* t = a; a = b; b = t;
  }
  bool ok = true;
  for (int i = 0; i < hdr_->act_dim; ++i) {
    float v = a[i];
    if (!isfinite(v)) { ok = false; v = 0.f; }
    out[i] = v > 1.f ? 1.f : (v < -1.f ? -1.f : v);
  }
  return ok;
}

float Policy::selftest(int* n) {
  *n = 0;
  if (!buf_) return INFINITY;
  const int od = hdr_->obs_dim, ad = hdr_->act_dim;
  float out[kMaxWidth];
  float maxerr = 0.f;
  for (int t = 0; t < hdr_->n_test; ++t) {
    const float* in = tests_ + (size_t)t * (od + ad);
    const float* exp = in + od;
    if (!infer(in, out)) return INFINITY;
    for (int i = 0; i < ad; ++i) {
      float e = fabsf(out[i] - exp[i]);
      if (!(e <= maxerr)) maxerr = e;  // also propagates NaN
    }
    ++*n;
  }
  return maxerr;
}

bool BenchNet::build(const int* d, int nl, uint32_t seed, bool quantized) {
  free_all();
  tanh_init();
  n_layers = nl;
  q8 = quantized;
  size_t nf = 0, nw = 0;
  int maxw = 0;
  for (int i = 0; i <= nl; ++i) {
    dims[i] = d[i];
    maxw = d[i] > maxw ? d[i] : maxw;
  }
  for (int l = 0; l < nl; ++l) {
    nw += (size_t)d[l] * d[l + 1];
    nf += q8 ? 2 * d[l + 1] : (size_t)d[l] * d[l + 1] + d[l + 1];
  }
  w = (float*)malloc(4 * nf);
  if (q8) {
    wq = (int8_t*)malloc(nw);
    xq = (int16_t*)malloc(2 * maxw);
  }
  x0 = (float*)malloc(4 * maxw);
  x1 = (float*)malloc(4 * maxw);
  if (!w || !x0 || !x1 || (q8 && (!wq || !xq))) { free_all(); return false; }
  uint32_t s = seed ? seed : 1;
  auto rnd = [&]() { s ^= s << 13; s ^= s >> 17; s ^= s << 5; return (float)(s & 0xFFFF) / 65535.f - 0.5f; };
  for (size_t i = 0; i < nf; ++i) w[i] = q8 ? 0.002f + 0.001f * rnd() : 0.2f * rnd();
  for (size_t i = 0; q8 && i < nw; ++i) wq[i] = (int8_t)(254 * rnd());
  return true;
}

void BenchNet::run(const float* in, float* out, uint8_t act) {
  memcpy(x0, in, 4 * dims[0]);
  float* a = x0;
  float* b = x1;
  const float* p = w;
  const int8_t* pq = wq;
  for (int l = 0; l < n_layers; ++l) {
    const int ni = dims[l], no = dims[l + 1];
    const uint8_t la = l == n_layers - 1 ? ACT_TANH : act;
    if (q8) {
      q8_layer(a, ni, no, pq, p, p + no, la, xq, b);
      pq += (size_t)ni * no;
      p += 2 * no;
    } else {
      const float* B = p + (size_t)ni * no;
      for (int o = 0; o < no; ++o) {
        const float* row = p + (size_t)o * ni;
        float acc = B[o];
        for (int i = 0; i < ni; ++i) acc += row[i] * a[i];
        b[o] = activate(acc, la);
      }
      p = B + no;
    }
    float* t = a; a = b; b = t;
  }
  memcpy(out, a, 4 * dims[n_layers]);
}

void BenchNet::free_all() {
  free(w); free(x0); free(x1); free(wq); free(xq);
  w = x0 = x1 = nullptr;
  wq = nullptr;
  xq = nullptr;
}

}  // namespace sc
