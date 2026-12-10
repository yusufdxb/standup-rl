#include <stdio.h>
#include <math.h>
#include "standup_policy.h"
int main(void) {
  FILE *fo = fopen("test_obs.txt", "r"), *fa = fopen("test_act.txt", "r");
  float o[STANDUP_OBS_DIM], a[2], ref[2], worst = 0.f;
  for (int k = 0; k < 256; ++k) {
    for (int i = 0; i < STANDUP_OBS_DIM; ++i) if (fscanf(fo, "%f", &o[i]) != 1) return 2;
    if (fscanf(fa, "%f %f", &ref[0], &ref[1]) != 2) return 2;
    standup_policy(o, a);
    for (int j = 0; j < 2; ++j) { float d = fabsf(a[j] - ref[j]); if (d > worst) worst = d; }
  }
  printf("max_abs_err %.3g\n", worst);
  return worst < 1e-4f ? 0 : 1;
}
