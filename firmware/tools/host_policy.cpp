// Host build of the firmware inference code for Python parity tests.
//   host_policy <policy.spol> [vectors.f32]
// Prints selftest result, then one line of outputs per input vector.
#include <stdio.h>
#include <stdlib.h>

#include "contract.h"
#include "policy.h"

int main(int argc, char** argv) {
  if (argc < 2) return 2;
  FILE* f = fopen(argv[1], "rb");
  if (!f) return 2;
  fseek(f, 0, SEEK_END);
  long n = ftell(f);
  fseek(f, 0, SEEK_SET);
  uint8_t* b = (uint8_t*)malloc(n);
  if (fread(b, 1, n, f) != (size_t)n) return 2;
  fclose(f);
  sc::Policy p;
  char err[128];
  if (!p.load(b, n, sc::kContractId, sc::kObsDim, sc::kActDim, err, sizeof err)) {
    printf("LOAD_FAIL %s\n", err);
    return 1;
  }
  int nt;
  float e = p.selftest(&nt);
  printf("SELFTEST %d %.9g %s\n", nt, e, p.sha());
  if (argc > 2) {
    FILE* v = fopen(argv[2], "rb");
    float obs[sc::kObsDim], out[sc::kActDim];
    while (fread(obs, 4, sc::kObsDim, v) == (size_t)sc::kObsDim) {
      p.infer(obs, out);
      for (int i = 0; i < sc::kActDim; ++i) printf("%.9g%c", out[i], i + 1 < sc::kActDim ? ' ' : '\n');
    }
    fclose(v);
  }
  return 0;
}
