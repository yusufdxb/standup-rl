# Simulation

Moved word for word from the front page on 2026-12-23.

Everything in this section is simulated or rendered, except the panes and curves marked as recorded.

<p align="center"><a href="media/teaser_720p_silent.mp4"><img src="media/teaser_preview.gif" alt="Teaser, opening seconds" width="100%"></a></p>
<p align="center"><sub><i>Opening seconds of the 60 s teaser (rendered CAD and simulation animation, not experimental footage). Click for the full silent video.</i></sub></p>

**Held-out sets.** With the full +-90 deg joint travel, the policy recovers in 99 to 100% of 200 episodes on each of ten
held-out sets; the rate is lower with the robot's calibrated joint limits ([comparison](BASELINE_COMPARISON.md)).

### Simulation and known gaps to the robot

The policy was trained with PPO on MuJoCo Warp (GPU) with domain randomization of servo strength, speed and
latency, friction, masses, sensor noise, joint travel, backlash and cable force, and is evaluated on a CPU reference
model with 40 convex hulls.

<p align="center">
<img src="media/sim/start_nominal.png" alt="Nominal start" width="32%">
<img src="media/sim/start_on_side.png" alt="On-side start" width="32%">
<img src="media/sim/start_upside_down.png" alt="Upside-down start" width="32%">
</p>
<p align="center"><sub><i>Start states of three held-out evaluation sets (nominal, on its side, upside down; seed 10000), offscreen MuJoCo renders of the CPU reference model.</i></sub></p>

<img src="media/sim/recovery_strip.png" alt="Pretrained policy recovering in simulation" width="100%">
<p align="center"><sub><i>The deployed policy recovering from an upside-down start in simulation (deterministic, CPU; first stable upright at 1.7 s).</i></sub></p>

<img src="media/sim/training_milestones.png" alt="Training milestones" width="100%">
<p align="center"><sub><i>Environment steps at which training success first reached 50, 80, 90 and 95% in the first training campaign (recorded summaries; full learning curves are not available).</i></sub></p>

<p align="center"><a href="media/twin_vs_sim_J1.mp4"><img src="media/twin_vs_sim_J1.gif" alt="Twin replay of trial J1 next to a simulation from the same start attitude" width="100%"></a></p>
<p align="center"><sub><i>Trial J1, real time. Left: twin replay of the recorded telemetry (not camera footage). Right: closed-loop MuJoCo simulation of the same policy from the same measured start attitude (on its side) and joint limits, with the joints assumed at neutral. The robot is upright at 0.4 s in one throw; the simulation falls back several times and is upright at 3.8 s. This is not the same start state: the servos were armed less than 0.1 s before the policy started, so the real joint angles are unknown, and the simulated outcome depends strongly on them.</i></sub></p>

**The simulator does not reproduce the robot in at least three known ways:** the start joint angles of the side-on
trials are unknown; the simulated robot rests 20 to 24 deg away from the attitudes recorded in the other two start poses;
and the robot starts to move later than the simulation does at its nominal 20 ms latency (the recordings fit a
delay above 35 ms, upper end untested). Simulated and recorded recovery times also differ ([fig6](figures/fig6_sim_vs_real.png)). Simulated results
in this repository are therefore not predictions for the robot. Planned experiments to close the gaps:
[servo identification](SERVO_SYSID.md), [independent validation](MODEL_VALIDATION.md). Training details:
[docs/TRAINING.md](TRAINING.md).

### Was reinforcement learning needed? (simulation only)

A scripted controller with the same sensors, rate and joint limits was tuned on about 1.1 million simulated episodes and compared
with the exact deployed policy on held-out seeds. In this unvalidated simulator, over its registered mix of randomized starts, the deployed policy recovers more
often than this one tuned script (92.3% against 84.5%, paired difference 7.8 points [5.3, 10.2]), entirely because of
-Y-up starts. From the other simulated resting
faces the script is level or better, but not from the recorded lower-horn-up attitude, nor with calibration errors, and a
different start mix or actuator delay can change the ranking. The protocol was registered in local git before scoring (private
history, no outside timestamp). The script has not run on the robot, and these numbers do not predict what would happen
there. Details, model gaps and the robot experiment needed: [BASELINE_COMPARISON](BASELINE_COMPARISON.md).

### Randomization ablation (simulation only)

Policies trained with no, half and full domain randomization (three seeds each) recover in 88.1, 91.4 and 97.7% of episodes
when many parameters vary together. Full randomization also has costs: 91.3% against 100% without randomization at
friction 0.3, and 87.5% against 100% at 10 ms latency (a cell added after the registered list). This says nothing about
transfer to the robot ([details](BASELINE_COMPARISON.md#does-domain-randomization-matter)).
