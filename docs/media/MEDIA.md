# Media: sources and regeneration

Every image and video in `docs/media/` with its source and the command that produces it (run from the
repository root). Environments: `.venv-sim` (env/requirements-sim.txt), `twin/.venv` (env/requirements-twin.txt,
plus Google Chrome for the headless captures), ffmpeg.

Style: white or light neutral backgrounds, Helvetica/DejaVu Sans. One resolution per class: twin UI screenshots
3200x2000 (1600x1000 at device scale 2), simulation renders 1600x1000 (strip 2400x1000), CAD stills 1920x1080
(teaser frames), figures from matplotlib.

| File | What | Source record | Command |
|---|---|---|---|
| `hardware_demo_thumb.jpg` | Two frames (robot down, then standing) of the 28 s phone video of the physical robot, with a play button drawn on top; links to the video | [owner's video on YouTube](https://youtube.com/shorts/btpTydog7Jg), not in the repository; not tied to a trial record | cropped and composed from the video's YouTube still images |
| `teaser_720p_silent.mp4` | Teaser, 60 s, 1280x720 H.264, no audio | owner presentation video `SELF_STANDING_RL_teaser_backup.mp4` (1920x1080, 74 MB, sha256 of the original not published; audio track of unknown origin removed) | `ffmpeg -i SELF_STANDING_RL_teaser_backup.mp4 -an -map_metadata -1 -vf scale=1280:720 -c:v libx264 -preset slow -crf 26 -pix_fmt yuv420p -movflags +faststart docs/media/teaser_720p_silent.mp4` |
| `teaser_preview.gif` | Looping preview, first 6 s, 960 px, 12 fps | same video | `ffmpeg -t 6 -i SELF_STANDING_RL_teaser_backup.mp4 -an -vf "fps=12,scale=960:-1:flags=lanczos,split[a][b];[a]palettegen=max_colors=128:stats_mode=diff[p];[b][p]paletteuse=dither=bayer:bayer_scale=4" -loop 0 docs/media/teaser_preview.gif` |
| `cad/teaser_render_standing.png`, `teaser_render_assembly.png`, `teaser_render_exploded.png` | CAD render stills (presentation renders, not photographs) | teaser video at 2.5 s, 20.5 s, 53.5 s | `ffmpeg -ss 2.5 -i <teaser> -frames:v 1 docs/media/cad/teaser_render_standing.png` (20.5 s assembly, 53.5 s exploded) |
| `hero.png` | presentation image of the assembled robot; not used as experimental evidence. sha256 `3448f1c584c647eccec664f3734589778485403266e59b29b140880cc9913725`, copied unchanged | owner-supplied | none |
| `twin/C2_fall.png`, `C2_recovery.png`, `C2_standing.png` | Twin UI, trial replay of session C2, fall 7 of 15, at trial times 33.25 s, 33.55 s, 35.66 s | `records/trials/20261210_140128` | `twin/.venv/bin/python tools/media/capture_twin.py C2 docs/media/twin --fall 7 --fall-offset 0.05 --recovery-offset 0.35` |
| `twin/J1_standing.png` | Twin UI, trial J1 standing, trial time 3.36 s (joints at commanded limits) | `records/trials/20261210_130839` | `twin/.venv/bin/python tools/media/capture_twin.py J1 docs/media/twin` (keep `J1_standing.png`) |
| `twin_replay_C2_session_x10.mp4` | **Twin replay** of C2, 300 s at 10x (not camera footage) | `records/trials/20261210_140128` | `twin/.venv/bin/python twin/export_video.py C2 docs/media/twin_replay_C2_session_x10.mp4 --speed 10 --win 30` |
| `twin_replay_J1_recovery_realtime.mp4` | **Twin replay** of J1 in real time (not camera footage) | `records/trials/20261210_130839` | `twin/.venv/bin/python twin/export_video.py J1 docs/media/twin_replay_J1_recovery_realtime.mp4 --speed 1 --win 8` |
| `twin_vs_sim_J1.mp4`, `twin_vs_sim_J1.gif` | Trial J1 side by side, real time: **twin replay** pane (left, cropped from `twin_replay_J1_recovery_realtime.mp4`) and closed-loop CPU simulation of `export/ft4_s0/actor_only.pt` (right, twin pane camera), 1004x524, 15 fps. Sim start: accelerometer up vector during ARMED_HOLD (0.722 to 0.742 s) of `run_0001.bin`, joints at the commanded 0, `robot/profiles/two_joint.json` limits, slew 20 rad/s; policy start t0 = 0.764 s | `records/trials/20261210_130839` | `.venv-sim/bin/python -I tools/media/render_sim_from_trial.py --out work/sim_frames --up 0.026,-1.005,-0.0075 --q0 0 0 --lo -1.51 -1.27 --hi 1.40 1.55 --rate 20 --secs 4.4`; `twin/.venv/bin/python tools/media/twin_tilt.py records/trials/20261210_130839 work/twin_tilt.json`; `ffmpeg -i docs/media/twin_replay_J1_recovery_realtime.mp4 -vf crop=660:992:0:48 -start_number 0 work/twin_frames/f%05d.png`; `.venv-sim/bin/python -I tools/media/compose_twin_vs_sim.py --twin-frames work/twin_frames --twin-fps 30 --t0 0.764 --twin-tilt work/twin_tilt.json --sim-frames work/sim_frames --out work/composite --fps 15 --secs 4.4 --lead 0.5 --hold 1.0 --crop 0 220 660 554`; `ffmpeg -framerate 15 -i work/composite/c%05d.png -an -map_metadata -1 -c:v libx264 -preset slow -crf 22 -pix_fmt yuv420p -movflags +faststart docs/media/twin_vs_sim_J1.mp4`; `ffmpeg -i docs/media/twin_vs_sim_J1.mp4 -an -vf "fps=15,split[a][b];[a]palettegen=max_colors=128:stats_mode=diff[p];[b][p]paletteuse=dither=bayer:bayer_scale=4" -loop 0 docs/media/twin_vs_sim_J1.gif` |
| `sim/start_nominal.png`, `start_on_side.png`, `start_upside_down.png` | Initial states of the held-out sets, seed 10000, CPU reference model | `model/rl/standup_c3_r3d_rl.xml`, `src/standup/config.py` | `.venv-sim/bin/python -I tools/media/render_sim.py --out docs/media/sim` |
| `sim/recovery_strip.png`, `recovery_strip.json` | Pretrained policy (export/ft4_s0/actor_only.pt) recovering, upside_down seed 10000, at 0, 0.2, 0.4, 0.6, 1.0, 2.0 s | same | same command |
| `sim/training_milestones.png` | Steps to 50/80/90/95% training success per run (first campaign) | `baseline/frozen_20261205/bench/learning_{robust,nominal}_s0.json` | `.venv-sim/bin/python -I tools/media/training_milestones.py docs/media/sim/training_milestones.png` |

Notes:

- The simulation renders lighten the floor texture and paint the background white for display only; physics and
  the model files are unchanged.
- Training curves: only the milestone summaries exist in the repository; the TensorBoard logs of the training
  runs are not available, so no curves are shown.
- Physical recovery footage: only the linked phone video above, which is a demonstration. No footage of the recorded
  trials is in the project files, and no measured result is taken from the video.
- Figures `docs/figures/fig1` to `fig8`: `analysis/make_figures.py` (see `docs/figures/FIGURES.md`).
- Photographs, drawings and slicer screenshots in `assets/` are the owner's original files (`assets/SHA256SUMS`).
  Evidence figures and the build guide use only these original photographs; `hero.png` is a presentation image.
