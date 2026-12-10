# Public-release redactions

The private tag `v1.0-continuous-recovery` (commit a0fca47) is the unmodified baseline. For the public
candidate, text files were scrubbed of private network identifiers (Wi-Fi name, LAN address, chip MAC),
workstation names, user names and absolute home paths. Numbers, measurements and code behaviour are
unchanged. The substitutions are listed in `docs/PUBLIC_AUDIT.md`.

- `robot_status_live.json`: `net.ip`, `net.ssid` and `net.mac` set to `<redacted>`.
- `records/trials/*/summary.json`: `twin_record` changed from an absolute path to a repo-relative one
  (the twin recordings themselves are not in git; see docs/TWIN.md).
- `baseline/frozen_20261205/bench/*.log`: GPU name and cache path generalized.
- Scripts and docs: host addresses replaced by `standup.local` or `$STANDUP_HOST`.
- `baseline/frozen_20261205/{robust,nominal}_s1_best.pt`: the stored training arguments contained the
  training workstation path (`args.root`); it is set to `<repo root>` and the tensors are saved as CPU
  tensors. Actor and critic weights are bit-identical (checked with `torch.equal`); the file sha256 changed
  (robust_s1 was bbac00d5... at the tag).
- `scratch/model_rl/` removed: it duplicated `baseline/frozen_20261205/model_rl/` with absolute mesh paths;
  the scripts now use `model/rl/` (same files, sha256 in the manifest).

Campaign records merged from tag `v1.2-validation-campaign` (`records/campaign/`) were scrubbed the same way
(absolute paths in runner logs and summaries, robot address).

`baseline/frozen_20261205.SHA256SUMS` and `records.sha256` were updated for the scrubbed files. The table
gives the original (tag) and public sha256 of every changed file.

| File | sha256 at tag | sha256 public |
|---|---|---|
| `README.md` | `4bf3e2b11711c7aa...` | `2ba93e95dc9d1b06...` |
| `baseline/frozen_20261205/bench/bench_1024.log` | `36b46b1f46cb5fac...` | `3e2bb043b61a9458...` |
| `baseline/frozen_20261205/bench/bench_2048.log` | `3ed9c0a4cb37136c...` | `ce27ce514c4d3f2b...` |
| `baseline/frozen_20261205/bench/bench_256.log` | `78a2f6df2250d9c3...` | `5c5bd69d1ea01373...` |
| `baseline/frozen_20261205/bench/bench_4096.log` | `d0674e93b9b07a49...` | `a8c009287f1e00d3...` |
| `baseline/frozen_20261205/bench/bench_512.log` | `bbc4351c74f8123c...` | `8ed2da5fb3ce95b1...` |
| `baseline/frozen_20261205/bench/bench_8192.log` | `d0a39db22ddb908f...` | `5b55da12110476c1...` |
| `baseline/frozen_20261205/docs/REPORT.md` | `c6b9ddfc3323326e...` | `f55276d5d1e521f5...` |
| `baseline/frozen_20261205/src/bench_all.sh` | `964d5de5c727795b...` | `cdccf1d328a4f842...` |
| `baseline/frozen_20261205/src/envcount_sweep.sh` | `38b9a8807e4d5629...` | `9901d1a4ebd5abb2...` |
| `baseline/frozen_20261205/src/eval_all.sh` | `22bd860d42c354f9...` | `790b2e9459ca99ae...` |
| `baseline/frozen_20261205/src/pipeline_train.sh` | `a93c30e007c3e3ec...` | `ba5e3950ade89d95...` |
| `baseline/frozen_20261205/src/run.sh` | `360fcf02037eea7d...` | `b8c6b57516484e09...` |
| `baseline/frozen_20261205/src/validate.py` | `a5c0d74262f7fd30...` | `b8a66f129643df18...` |
| `docs/EMBEDDED.md` | `79908fd7158cce75...` | `350f12fd0b6fc1ad...` |
| `docs/MECH_STUDY.md` | `4a0655b4b55bff39...` | `9109c72d8a91110a...` |
| `docs/REPORT.md` | `7fdc96f942e6a2f3...` | `198cff79bb804897...` |
| `docs/robot/OPERATIONS.md` | `58bddd421d371c2e...` | `5b80fb80eed4bc0a...` |
| `docs/robot/README.md` | `e7b4d488da0829bf...` | `800c654900f3bb73...` |
| `docs/robot/WIRING_TEMPLATE.md` | `9b3cf6617a1e2ca4...` | `df751f564d1b7015...` |
| `records/trials/20261210_130839/summary.json` | `330ef71eee600f4f...` | `30de298094210aba...` |
| `records/trials/20261210_130919/summary.json` | `eabca80e09cf98da...` | `a9a051aec89a534a...` |
| `records/trials/20261210_130945/summary.json` | `e623b45c055279fd...` | `e37a2ff9ab1932f2...` |
| `records/trials/20261210_131018/summary.json` | `e03a78304692714c...` | `2ed6337e80090b95...` |
| `records/trials/20261210_131051/summary.json` | `408fa5e1e4b736f6...` | `bb97b615bdc2bee6...` |
| `records/trials/20261210_131750/summary.json` | `debeb2eb4b4c9ecd...` | `d8a095d3de95bc93...` |
| `records/trials/20261210_131955/summary.json` | `76df01f34d2d6587...` | `8f101d19e33f7e2d...` |
| `records/trials/20261210_132249/summary.json` | `49fc7af4d9c564eb...` | `7319ab8734163fcd...` |
| `records/trials/20261210_132310/summary.json` | `9281cfe81d707fcd...` | `af56549aa84101ba...` |
| `records/trials/20261210_132454/summary.json` | `03683b0b0a462f20...` | `c2cfe061df972256...` |
| `records/trials/20261210_132752/summary.json` | `ace24009dc09b0b8...` | `8992d28b65247197...` |
| `records/trials/20261210_132837/summary.json` | `c02211a049821ed0...` | `f79ee8a28c7b83c4...` |
| `records/trials/20261210_132919/summary.json` | `a0e97ee20617825a...` | `576e6fdd5b7a2471...` |
| `records/trials/20261210_133030/summary.json` | `501a27c409c9877b...` | `69beb69b67395d80...` |
| `records/trials/20261210_133121/summary.json` | `8cf03528652c29d6...` | `1cd1cd50ddcf66d8...` |
| `records/trials/20261210_133444/summary.json` | `6eea0efc0722adba...` | `8823289d66fc6ba0...` |
| `records/trials/20261210_133506/summary.json` | `a4452dbc12d5a0a2...` | `26e73557c03fb490...` |
| `records/trials/20261210_133544/summary.json` | `1168d6cc639426be...` | `777a6eb56466c30d...` |
| `records/trials/20261210_133617/summary.json` | `eef06b098933d677...` | `a28bdcb70a023f52...` |
| `records/trials/20261210_133717/summary.json` | `26110e5b2b7579e1...` | `13f969fb684cb3a8...` |
| `records/trials/20261210_133743/summary.json` | `dd2836230577d3fd...` | `4224ef09b8498577...` |
| `records/trials/20261210_134014/summary.json` | `40ad8a51c37d29a2...` | `094e8337df0559bc...` |
| `records/trials/20261210_140128/summary.json` | `26c72bdfc2265ee0...` | `bf175e7c5c74bfc6...` |
| `releases/v1.0-continuous-recovery/robot_status_live.json` | `901d6ee9fb8458fd...` | `768477ad6efcbc00...` |
| `robot/hil/test_device.py` | `13947b713bfbb692...` | `8badb04c0ee5bc81...` |
| `robot/requirements.lock` | `02c52d2a7b84bcc6...` | `e4fa25d40dc4151b...` |
| `robot/scripts/imu_calib.py` | `40bc592cdb08f265...` | `455ad1c3ced06f32...` |
| `robot/scripts/servo_commission.py` | `6463c24d414c2b09...` | `1084a230d5bf13fc...` |
| `scratch/sim_checks_20261210/run_series_trial.sh` | `9da91c98eb63690c...` | `e35dc393e6176fdf...` |
| `src/bench_all.sh` | `964d5de5c727795b...` | `cdccf1d328a4f842...` |
| `src/eval_all.sh` | `22bd860d42c354f9...` | `790b2e9459ca99ae...` |
| `src/validate.py` | `a5c0d74262f7fd30...` | `b8a66f129643df18...` |
| `twin/README.md` | `4bc9b17e1cd2c77b...` | `6e92e47cce34bba1...` |
| `twin/twin.py` | `7203ee0abfaa0717...` | `2993c9b7c740fb85...` |
| `records/campaign/falls/20261210_141955/runner_console.log` | `57f2aa31a18f3196...` | `faf69e17992009f1...` |
| `records/campaign/falls/20261210_141955/summary.json` | `34827b176298de7e...` | `3088cfb3a268d4f1...` |
| `records/campaign/falls/20261210_142602/runner_console.log` | `afe36e572ac8e665...` | `495e8cd4071face4...` |
| `records/campaign/falls/20261210_142602/summary.json` | `db30ba98744bb631...` | `95df7ec9810ccaae...` |
| `records/campaign/inverted/20261210_142650/runner_console.log` | `7acfc238e4c85330...` | `bcf239e7d47a79ff...` |
| `records/campaign/inverted/20261210_143002/runner_console.log` | `0c513c8fb4194eda...` | `51894a179f07052c...` |
| `records/campaign/inverted/20261210_143002/summary.json` | `911658b40d5db81b...` | `13f31d05c754c618...` |
| `records/campaign/joints/20261210_143839/summary.json` | `6e7fdcd7d035f17a...` | `1acc5b229179cac9...` |
| `records/campaign/joints/20261210_143856/summary.json` | `91c204799c7aa24c...` | `e0dc01f4a6f5b09b...` |
| `records/campaign/joints/20261210_143926/summary.json` | `3fdbb8a59f5b2643...` | `546f5e2baf0e5f1d...` |
| `records/campaign/joints/20261210_143955/summary.json` | `ef6cd6325f34e12c...` | `2b175c54fcf45c4a...` |
| `records/campaign/joints/20261210_144026/summary.json` | `a255ae9bf03f0ba2...` | `b7f083746f4d6a91...` |
| `records/campaign/joints/20261210_144116/summary.json` | `6e5be57d5ecf8848...` | `b702dba2675a6d9d...` |
| `records/campaign/joints/20261210_144147/summary.json` | `9409c5022605ec60...` | `016b7fca1950602d...` |
| `records/campaign/joints/20261210_144212/summary.json` | `53944e0a01bcd73d...` | `fd3feffb19c17971...` |
| `records/campaign/joints/runner_console.log` | `6e3f58b13b4d56b0...` | `5fc8207d2a082650...` |
| `robot/scripts/campaign.py` | host default `STANDUP_HOST` or `standup.local` | |
| `baseline/frozen_20261205/robust_s1_best.pt` | `bbac00d52eae67ed...` | `c7c9955f16ac46a3...` |
| `baseline/frozen_20261205/nominal_s1_best.pt` | `d4767a9e7af20df1...` | `75e47c8732707248...` |
