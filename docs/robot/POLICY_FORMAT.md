# SPOL policy file (format_version 1)

Little-endian. Writer: `robot/standup_robot/policy_format.py`. Parser and validator:
`firmware/lib/core/src/policy.cpp`. Maximum 160 KB.

| Offset | Type | Field |
|---|---|---|
| 0 | char[4] | magic `SPOL` |
| 4 | u16 | format_version = 1 |
| 6 | u16 | header_size = 64 |
| 8 | u32 | contract_id (must equal the firmware's) |
| 12 | u16, u16 | obs_dim, act_dim |
| 16 | u16 | n_layers (dense, 1..8) |
| 18 | u8, u8 | hidden_act, output_act (0 none, 1 relu, 2 tanh, 3 elu) |
| 20 | u16 | control_hz (training rate) |
| 22 | u16 | n_test (embedded test vectors, <= 64) |
| 24 | u32 | policy_version |
| 28 | u32 | created_unix |
| 32 | char[24] | name |
| 56 | u32 | total_len (whole file) |
| 60 | u32 | flags: bit0 = Q8 |

Body: `u16 dims[n_layers+1]` padded to 4 bytes; `f32 obs_mean[obs]`, `f32 obs_std[obs]`, `f32 obs_clip`,
`f32 act_scale[act]`, `f32 act_offset[act]`; per layer either `f32 W[out][in]`, `f32 b[out]` (float) or
`i8 W[out][in]` (padded to 4), `f32 row_scale[out]`, `f32 b[out]` (Q8); then `n_test x (f32 obs[obs],
f32 expected_action[act])`; trailing `u32 CRC32` (IEEE) over everything before it.

## Validation on upload (firmware)

1. Upload is streamed to `/policy/staged.spol`; refused while armed, during OTA, or above 160 KB.
2. Magic, version, sizes, layer widths (1..256), activations, flags, contract id, obs/act dims.
3. CRC32; every float finite; obs_std > 0; Q8 row scales > 0.
4. Self-test: runs all embedded vectors, max abs error must be < 1e-4.
5. Only then: active -> previous, staged -> active, swapped into the control task (disarmed only).

`validated` is a separate operator decision recorded per SHA-256 (`/policy/validated.txt`). Physical
actuators run only validated policies. Rollback swaps active and previous and keeps each file's own
validation state.
