// Compact MLP policy: binary format parser, validator and float32 inference.
// Format spec: docs/POLICY_FORMAT.md. Writer: robot/standup_robot/policy_format.py.
#pragma once
#include <stddef.h>
#include <stdint.h>

namespace sc {

enum Act : uint8_t { ACT_NONE = 0, ACT_RELU = 1, ACT_TANH = 2, ACT_ELU = 3 };

#pragma pack(push, 1)
struct PolicyHeader {
  char magic[4];          // "SPOL"
  uint16_t format_version;  // 1
  uint16_t header_size;     // 64
  uint32_t contract_id;
  uint16_t obs_dim;
  uint16_t act_dim;
  uint16_t n_layers;      // dense layers
  uint8_t hidden_act;
  uint8_t output_act;
  uint16_t control_hz;
  uint16_t n_test;
  uint32_t policy_version;
  uint32_t created_unix;
  char name[24];
  uint32_t total_len;     // whole file incl. trailing CRC32
  uint32_t flags;         // bit0: Q8 (int8 weights, per-row scale, int16 activations)
};
#pragma pack(pop)
static_assert(sizeof(PolicyHeader) == 64, "header must be 64 bytes");

constexpr uint32_t kFlagQ8 = 1u;
constexpr int kMaxLayers = 8;
constexpr int kMaxWidth = 256;
constexpr size_t kMaxPolicyBytes = 160 * 1024;

class Policy {
 public:
  Policy() = default;
  ~Policy();
  Policy(const Policy&) = delete;
  Policy& operator=(const Policy&) = delete;

  // Takes ownership of buf (allocated with malloc). On failure buf is freed
  // and err holds a reason. expect_obs/expect_act/contract: 0 = don't check.
  bool load(uint8_t* buf, size_t len, uint32_t contract, int expect_obs, int expect_act,
            char* err, size_t errlen);
  // Validates without taking ownership (used before writing to flash).
  static bool check(const uint8_t* buf, size_t len, uint32_t contract, int expect_obs,
                    int expect_act, char* err, size_t errlen);

  bool loaded() const { return buf_ != nullptr; }
  // obs: raw observation (obs_dim). out: normalized action (act_dim), clipped to [-1,1].
  // Returns false if any output is non-finite.
  bool infer(const float* obs, float* out);
  // Runs embedded test vectors. Returns max abs error; sets n (tests run).
  float selftest(int* n);

  const PolicyHeader& hdr() const { return *hdr_; }
  const float* act_scale() const { return act_scale_; }
  const float* act_offset() const { return act_offset_; }
  const char* sha() const { return sha_; }
  uint32_t param_count() const { return params_; }
  size_t size() const { return len_; }
  const uint16_t* dims() const { return dims_; }
  bool q8() const { return hdr_ && (hdr_->flags & kFlagQ8); }

 private:
  void release();
  uint8_t* buf_ = nullptr;
  size_t len_ = 0;
  const PolicyHeader* hdr_ = nullptr;
  const uint16_t* dims_ = nullptr;
  const float* mean_ = nullptr;
  float* inv_std_ = nullptr;
  float clip_ = 5.f;
  const float* act_scale_ = nullptr;
  const float* act_offset_ = nullptr;
  const float* W_[kMaxLayers] = {};     // float32 weights (non-Q8)
  const int8_t* Wq_[kMaxLayers] = {};   // int8 weights (Q8)
  const float* S_[kMaxLayers] = {};     // per-row weight scale (Q8)
  const float* B_[kMaxLayers] = {};
  int16_t* xq_ = nullptr;
  const float* tests_ = nullptr;
  uint32_t params_ = 0;
  float* x0_ = nullptr;
  float* x1_ = nullptr;
  char sha_[65] = {0};
};

// Benchmark helper: random MLP built in RAM (no file); used by the on-device
// inference benchmark. dims has n_layers+1 entries.
struct BenchNet {
  int n_layers = 0;
  int dims[kMaxLayers + 1];
  bool q8 = false;
  float* w = nullptr;  // float: W,b per layer; q8: scale,b per layer
  int8_t* wq = nullptr;
  int16_t* xq = nullptr;
  float* x0 = nullptr;
  float* x1 = nullptr;
  bool build(const int* d, int nl, uint32_t seed, bool quantized = false);
  void run(const float* in, float* out, uint8_t act);
  void free_all();
};

float activate(float x, uint8_t act);
// tanh via 1024-entry table on [0,6] with linear interpolation (|err| < 3e-5).
// Mirrored exactly by robot/standup_robot/policy_format.py.
float fast_tanh(float x);
// One Q8 dense layer: y = act(scale[o] * s_in * sum(Wq[o,i] * xq[i]) + b[o]).
void q8_layer(const float* x, int in, int out, const int8_t* Wq, const float* S, const float* B, uint8_t act,
              int16_t* xq, float* y);

}  // namespace sc
