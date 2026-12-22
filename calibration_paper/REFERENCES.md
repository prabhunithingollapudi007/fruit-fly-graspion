# References for the RA-L paper: what has been read (2026-12-16)

PLAN.md section 7, item 7. The paper cites only what has been read in full; anything else is dropped or obtained
first. "Local" = a PDF in graspion-calibration `papers/` (text in `papers/txt/`); "fleet" = read for
`docs/fleet-adaptation-plan.md` on 2026-12-14/15 (graspion-calibration `data/2026-12-14_fleet_adaptation/literature.md`).

## Read in full

| reference | where read | the sentence it may support |
|---|---|---|
| Berger, Schott, Paul 2022, Bayesian sensor calibration | local | population prior, I/G-optimal reduced calibration of a further unit, held-out specimens (refs.bib still says "abstract only": outdated) |
| Chaloner, Verdinelli 1995 | local | Bayesian design criteria (refs.bib "abstract only": outdated) |
| Krause, Singh, Guestrin 2008; MacKay 1992 | local | prediction-oriented design; evidence-based model choice |
| Baril et al. 2024, DRIVE | local | random uniform commands, error against driving time, on heavy UGVs |
| Sorocky et al. 2020; Helwa, Schoellig 2017; Hewing et al. 2020 | local | source robot as GP prior mean; transfer between units; nominal model plus GP residual |
| Saemundsson et al. 2018; Harrison et al. 2018 (ALPaCA); Nagabandi et al. 2019 | local | latent-variable GP; meta-learned prior; meta-learned dynamics with far more data |
| Rubenstein et al. 2012 (Kilobot); Reina et al. 2017 (ARK); Kilobot exoskeleton 2021 | local | per-robot motor calibration of vibration robots, done by hand or by a camera loop |
| Peng et al. 2018; Molchanov et al. 2019; Zhang et al. 2023; Kumar et al. 2021 (RMA); Lee et al. 2026 (SPACE); Yu et al. 2017, 2019, 2020; Chen et al. 2018; Kaufmann et al. 2023; Tan et al. 2018; Xie et al. 2021; Gruenstein et al. 2021; Ohnishi et al. 2019; Xing et al. 2026; Rimon et al. 2022; Verstraeten et al. 2019 | fleet | one policy across dynamics and units; adaptation from a latent or a short calibration; the training recipe |
| Altshuler et al. 2013, Vibrot (PLoS ONE) | read 2026-12-16 | a shaken device's rotation has a threshold, then rises, then saturates; the drive is an external shaker. "Dead zone" and "ceiling" are our words, not the paper's. |
| Dardeno et al. 2024 (arXiv 2307.06263) | read 2026-12-16 | partial pooling across four nominally identical helicopter blades (real FRFs, 11-281 points per blade): a blade with little data borrows from the others. Qualitative only: no number for the benefit. |
| Belkhale et al. 2021 (arXiv 2004.11345) | read 2026-12-16 | corrected sentence: a dynamics model with a per-payload latent, meta-trained on 1.1 h of real flight, the latent inferred online from the flight data so far, control by MPC, on a real quadrotor. Not "a few seconds of flight" (the abstract says "within seconds"; the text gives no sample count). |
| Forgione, Pura, Piga 2023 (arXiv 2308.13380) | read 2026-12-16 | one transformer trained on simulated systems of a class adapts in context (a 400-sample input-output record), no weight update; simulation only, no hardware. |
| Klingner, Kanakia, Farrow, Reishus, Correll 2014, IROS (Droplets) | full text, 2026-12-16 (`papers/`, university access) | corrected sentence: per-unit calibration of the Droplet, a robot with **three** vibration motors, by a hardware-in-the-loop Nelder-Mead search over each motor's pulse-timing offsets, with IR commands and an overhead webcam tracking a fiducial; scored by the radius of a circle fitted to the motion. Four robots calibrated; a convergence plot per robot over optimisation passes (not against time or drives); the calibrated values differ widely between robots; open-loop square and triangle runs end 1.4-3.3 cm off. No drift measured; the authors note the calibration still needs significant manual labour per robot. It calibrates pulse timings to equalise pivots, not a motion model over the drive range. |
| Da, Kutralingam, Xiang, Wei 2026, ICLR, "Latent Adaptation of Foundation Policies for Sim-to-Real Transfer" | full text, 2026-12-16 (`papers/`) | a foundation policy pi(a\|s, z), trained on unlabelled offline trajectories (zero-shot RL, Hilbert representations), stays frozen; a latent z is fitted from target-domain transitions (least squares on the representation, plus a dynamics signature and a small adapter network). All experiments are sim-to-sim: the "real" domain is the same simulated Walker benchmark with changed gravity or friction; no hardware, no units of a robot model. Nearest work for the latent arm (L) in mechanism, not in setting. |

## Cited as the source of a tool or the platform, not for a finding

Novkoski et al. 2026 (the robot; full text read in 2026-10/11, PLAN_2026-10-29.md section 5); Schulman et al. 2017 (PPO)
and Garrido-Jurado et al. 2014 (ArUco), **not read in full**: named only as what was used.

Ben Zion et al. 2023 (local, `kilobot_exoskeleton2021`): Kilobots need lengthy calibration of each vibrator, and the
calibration is said to drift, without data. Dropped on 2026-12-22 because they were not read in full: O'Connell et al.
2022 (Neural-Fly), Rubenstein et al. 2014, Raoufi et al. 2023.

## Not reachable here: dropped from the RA-L paper

Vartholomeos and Papadopoulos 2006; Bócsi et al. 2013; Bull et al. 2021 (Dardeno 2024 carries the population idea);
Berger et al. 2023 (Berger 2022, read, carries the method). Klingner 2014 and Da et al. 2026 were obtained through
the university's access on 2026-12-16 and read (above).

The odometry-calibration entries of refs.bib (Antonelli, Censi, Martínez, Mandow, Yi, Martinelli, Roy, Jung, Chaika)
and the system-identification ones (Hammerstein, dead-zone motors) are abstract-only and outside the RA-L paper's
related work (half a page): not cited.
