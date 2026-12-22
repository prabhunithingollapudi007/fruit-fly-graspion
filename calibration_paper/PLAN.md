# Combined paper for RA-L: plan (2026-12-16, revised after an independent review the same day)

**Claims frozen on 2026-12-16 (the owner):** sections 1-6 below, and the post-hoc analyses the paper may use (section
7, item 2). Writing does not add claims or analyses; a change is logged in section 9 with its date and reason.

**Decided 2026-12-16 (the owner):** one paper for IEEE RA-L that combines the few-shot calibration work with the fleet
adaptation RL study as its downstream result; not a standalone RL paper, not a top journal (section 8). This replaces
the calibration-only, pre-hardware plan of 2026-10-29, kept as [PLAN_2026-10-29.md](PLAN_2026-10-29.md) for its
literature notes (its section 5 is still the reading list). Every number comes from a stored file in the
graspion-calibration repository (`GC/` below), named in section 4; a number marked "prose" has no stored output yet
and is recomputed by a stored script before it is used (section 7). The first version of this plan was reviewed
independently on 2026-12-16; its changes are listed in section 9.

## 1. The idea

That units of a minimal two-vibration-motor robot (GRASPion brainbot) differ is the premise (the owner, 2026-12-03).
The question is the owner's (2026-12-04): a model of a further unit, continuous in the drive pair (L, R), built from
earlier units' recorded motion as a base and corrected with a few of the unit's own drives, for a downstream task of
moving with intent (MPC, RL or other). How few drives does it take, what do the earlier units contribute, and does the
downstream task gain from it? Seven units, two studies whose tests were fixed and committed before either was scored:

- **Open loop.** With 8 drives, a two-parameter-per-output basis on a fleet prior did not reliably beat no calibration,
  and was far from the unit's own grid (six units). The earlier units help only at small k: a base of four is worth
  0.49 at 8 drives, 0.08 at 16 and nothing from 32 on. At 48 drives (about 7 min) a GP on the unit's own drives matches
  its grid with or without the base (six units, exploratory: own GP 4.21, base + correction 4.26, the grid's table
  4.23); on the one unit calibrated by a short session, likewise (2.73, 2.88, against 3.23). A meta-learned
  latent-variable GP did not pass its comparison with base + correction.
- **Downstream (RL tracking of one path).** Policies trained in simulation on three other units (two training triples,
  three seeds) tracked a 40-s figure-8 at 0.53-1.03 cm on six units held out from their training, 48 of 48 runs done.
  Fine-tuning on a model from a 16-drive calibration (on a three-unit base) was not shown to improve tracking: median d
  -0.04 cm, p 0.61; post hoc, d has mean -0.01 cm and a 95 % t-interval of (-0.13, +0.10) cm, below epsilon 0.23 cm.

**Thesis (candidate):** on seven units of a two-vibration-motor robot, earlier units' maps helped a further unit's model
only below about 16 of its own drives; about 48 own drives matched its full grid with or without them; and policies
trained in simulation on three other units tracked a figure-8 at 0.5-1.0 cm on six held-out units, where a 16-drive
calibration was not shown to help. 48-drive calibrations and model-based control were not tested downstream.

**Title (candidate):** "What Earlier Units Tell About the Next: Few-Shot Calibration and Policy Tracking on Seven
Vibration-Driven Robots."

It is an evaluation paper with nulls, stated as such: the methods are known (Bayesian sensor calibration, GP
correction, latent-variable GPs, randomised PPO); the contribution is a planned hardware evaluation of the owner's
question, with the answer it gave.

**Framing and venue test (the owner, 2026-12-16).** The paper's value is a usable rule, stated with its uncertainty,
made credible by the method (tests fixed before scoring, blind scoring downstream, frozen code, re-scored from raw logs); it is
not presented as a method paper. The test: the abstract states the rule in two sentences without hedging every clause.
If it can, the paper goes to RA-L; if it cannot, it is an arXiv data report or a workshop paper. Draft of the two
sentences (every number in section 4):

> On seven units of a two-vibration-motor robot, earlier units' maps helped a further unit's model only below about
> 16 of its own drives, and about 48 own drives (7 min) matched its full grid with or without them (one unit, and
> exploratory on six). For tracking a figure-8, policies trained in simulation on three other units tracked six
> held-out units at 0.5-1.0 cm, and a 16-drive calibration was not shown to help (post hoc, mean gain -0.01 cm,
> 95 % interval -0.13 to +0.10 cm).

Reading of the test on this draft (to be repeated on the final abstract): it passes with one qualified clause (the
48-drive result: one unit, exploratory on six); every other clause is a measured statement.

## 2. Contributions (three)

1. **Seven full grids and how the units differ** (the setting): noise, battery window, between-unit spread; no
   low-dimensional structure fits every unit. Descriptive; released with the paper.
2. **How many of a further unit's drives, and what the earlier units add** (open loop): the pre-registered
   leave-one-unit-out tests and their nulls, and why (the basis; one-motor drives carry 78 % of the grid's own error
   on the validation drives); the base's value by k; 48 own drives against the grid, with or without a base; the
   latent-variable GP. Pre-registered, then exploratory (data seen), then one further unit (descriptive).
3. **Does a short calibration help a tracking policy** (downstream): the fixed, blind 3/3 split of six units over two
   rounds, four arms per unit in one charge, nothing shown. Pre-registered.

## 3. Structure and page budget

RA-L, as read on ieee-ras.org on 2026-12-16 (confirm before writing): six pages including figures and references, two
more at an over-length charge, eight at most; no appendices or supplementary text; one video; double-anonymous review.
Plan for eight pages, anonymised.

| section | pages | content |
|---|---|---|
| I. Introduction | 0.6 | the owner's question; the answer from both sides; three contributions |
| II. Related work | 0.5 | fleet calibration and transfer (Bayesian sensor calibration, DRIVE, Neural-Fly, Sorocky); unit variation in swarm robots; one policy across units (dynamics randomisation, Molchanov 2019, Zhang 2023, RMA) and short-calibration adaptation (SPACE, which found the opposite sign) |
| III. Robot, rig, data | 0.8 | robot, camera and IR rig, grid sessions, noise, battery window; contribution 1; Fig. 1 |
| IV. Open loop | 2.0 | models (B0, M1, M2, base + correction, own GP, LV-GP), designs, the pre-registered tests, the base's value by k, the further unit; Fig. 2, Table I |
| V. Downstream: tracking | 2.0 | training (PPO, continuous actions, generated units, 3/3 split), arms, the blind one-charge protocol, the result, the post-hoc interval, the leave-one-out pilot beside it; Fig. 3, Table II |
| VI. Discussion, limitations, conclusion | 1.0 | why the halves do not meet (16 drives tested downstream, 48 needed in open loop); the headroom question; scope; section 6 |
| references | 0.8 | about 40 |

**Figures:** (1) robot and rig; the seven grids as deviation from the fleet mean. (2) Open-loop error against own drives
(k = 0-48, minutes on a second axis): B0, M1, M2, base + correction, own GP, LV-GP, with two grid lines (raw table 4.23,
GP on the full grid 3.94); the further unit's points. (3) Downstream: per-unit error of the four arms, d = Z - F against
epsilon, one figure-8 trace.

**Tables:** I, the eight primary tests of both studies (statistic, signs per unit, p, verdict); the C-2/C-3, design,
battery and base-size tables stay in the repository's README. II, the per-unit downstream table (Z0, Z, L, F, lost
runs), with the leave-one-out pilot's figure-8 scores beside it where units overlap, scorer and policy differences
named.

## 4. Evidence map (claim -> number -> file in GC)

| claim | number | file | tier |
|---|---|---|---|
| Noise | the evaluation's noise floor (pooled within-cell sd), e.g. udZn9_10 0.45 cm/s, 0.16 rad/s | `data/2026-12-02_fewshot/all.txt` | measured |
| Battery window | full performance to about 3.7 V under load | `battery/README.md` | measured, 1 unit |
| Units differ | between-unit sd per cell (noise in): 1.09 cm/s, 0.48 rad/s with both motors on; 0.83 cm/s, 0.60 rad/s with one | `data/2026-12-03_fewshot_exploratory/structure.txt` | measured |
| No low-dimensional structure | a per-motor gain explains 6-66 % of a unit's deviation (pooled 43 %); all four components of the other five 41 %; noise alone 20 % | `data/2026-12-03_fewshot_exploratory/structure.txt` | exploratory |
| C-1: 8 drives (M1, I-optimal) beat B0 | mean x +0.89, 3 of 6, p 0.125: not confirmed | `data/2026-12-02_fewshot/all.txt` | pre-registered |
| C-0: within the margin of the grid | M1 1.76 worse than B1 on average, margin 0.42: far from holding | same | pre-registered, descriptive after C-1 |
| The basis limits it | M1 on the whole grid 5.68 against B1 4.23 | same | descriptive |
| One-motor drives dominate B1's error | 78 % of its squared error over the five units that drove the fixed validation list (77 % over six); 15-90 % per unit | `data/2026-12-16_paper/paper_numbers.txt` | descriptive |
| Without udZn9_10 | C-1 mean x +0.94 (3 of 5) | `data/2026-12-02_fewshot/without_udZn9_10.txt` | sensitivity |
| The base's value by k | base of four worth 0.49 at k = 8, 0.08 at 16, none from 32 | `data/2026-12-04_fewshot_meta/poc.txt` | exploratory |
| Base size | 2 to 5 base units move k = 48 from 4.47 to 4.26 | same | exploratory |
| 48 own drives against the grid | own GP 4.21, base + correction 4.26 (base of five), B1 4.23; per-unit 10 % counts depend on base size and margin definition | `lvgp.txt`, `poc.txt` | exploratory |
| B1 is a weak yardstick | GP on the full grid 3.94 against the raw table's 4.23 | `data/2026-12-03_fewshot_exploratory/owncal.txt` | descriptive |
| LV-GP against base + correction | -0.06 at k = 8 (2 of 6, p 0.562), -0.17 at k = 16 (2 of 6, p 0.609): did not pass | `data/2026-12-04_fewshot_meta/lvgp.txt` | comparison fixed beforehand |
| The further unit (Y8Uif_16), 48 drives | base + correction 2.88, own GP 2.73, LV-GP 2.72, its grid 3.23; at 16 drives 3.33 against own GP 4.09 | `data/2026-12-08_Y8Uif_16/analysis/score.txt` | 1 unit, descriptive |
| Daily check | stored model plus correction: ratio 1.00 on XDSqQ_11 | `data/2026-12-08_daily_check/XDSqQ_11/` | 1 unit |
| Downstream: runs | 48 of 48 done, none lost, no fallback | `data/2026-12-14_fleet_adaptation/charges/`, `score.txt` | pre-registered |
| Z on held-out units | 0.53-1.03 cm | `score.txt` | descriptive |
| F | median d -0.04 cm, closer on 2 of 6, p 0.61: not shown; udZn9_10 alone +0.16 | `score.txt` | pre-registered |
| Z0 against Z | median d +0.03 cm: not shown | `score.txt` | pre-registered |
| L against Z | median d -0.20 cm, closer on 2 of 6, p 0.91: not shown; L 1.29 cm worse on DB_pK_12 | `score.txt` | pre-registered |
| F's effect size | residual SD 0.033-0.145 cm (pooled 0.085); d mean -0.01, 95 % t-interval (-0.13, +0.10) cm | `posthoc.txt` | post hoc |
| Power fixed beforehand | 80 % only for 0.5-1.0 cm | `power.txt` | design |
| The simulator's prediction for F | median d +0.16 cm | `predict.txt` | simulation |
| Pivot drift (fleet plan, section 9) | 0.57-1.89 of the stored models, most recorded on the earlier rig; fzZjN_13 (new legs) 3.75 | `score.txt` | descriptive |
| A base at 16 drives on three units | 5.13 (B0 7.14, B1 4.23) | `poc.txt` | exploratory |
| The leave-one-out pilot | own-grid policies beat leave-one-out by 0.28-1.03 cm on three of four units, worse on udZn9_10; four of seven units run, the planned seven-unit test never ran | `data/2026-12-09_rl_fleet_robots/runs/score.txt` | decided "not confirmed"; flaws logged in `GC/docs/fleet-policy-plan.md` (2026-12-16) |

## 5. Wording rules (binding; from both studies' plans)

- Units are "held out from policy training" or "not in the base", never "new robots", "unseen" or "generalises"
  (fleet plan, section 2).
- A failed test is "not shown" or "not confirmed", never "no effect"; the post-hoc interval is labelled post hoc and
  given as an interval, not as "under 0.1 cm".
- L (the latent arm) is worded as the fleet plan's section 2 fixes: "L, trained with a latent input and given the
  latent identified from the calibration, against Z, trained the same way without one" (two policies). Da et al.,
  ICLR 2026, read on 2026-12-16 (REFERENCES.md), is its nearest work in mechanism (a frozen policy steered by a latent
  fitted from target data), in simulation only (sim-to-sim gravity and friction changes), not on units of a robot.
- LV-GP "did not pass its comparison (2 of 6)"; never "not better", and its Y8Uif_16 score (2.72 against 2.88) is
  given beside it.
- Results on units beyond the six are "reported per unit, descriptive" (fewshot plan, section 10, 2026-12-04); never
  "confirmed".
- "The policy" is six networks (two training triples, three seeds).
- "Fixed and committed before it was scored (hashes)" for the open-loop study (its drives were already recorded and its
  plan changed during recording, logged), "frozen before its first scored charge" for the downstream one (an unscored
  rehearsal on XDSqQ_11 came before); and "re-scored from the raw logs"; not "pre-registered" without that
  explanation, and the method is not sold as the strength.
- The leave-one-out study is reported as decided "not confirmed", four of seven units run, with its flaws.
- One path (40-s figure-8), seven units of one robot model, one charge per unit, on one day.

## 6. Limitations the paper states

- The six-unit open-loop curves are subsamples of grid sessions; only Y8Uif_16 ran a short session, and its validation
  drives followed that session on the same charge (15:08-15:15, 15:15-15:21) while its grid came 18-42 min later,
  which favours the short session's score.
- Battery voltage not recorded for most sessions (calibration: four units; downstream: none); charge-start state and
  whether the charging unit was in the IR remote's range not recorded.
- v4ZGu_14 was left out before the draw (right-turn fault); fzZjN_13's legs were replaced after the simulated
  predictions showed every arm losing it; "48 of 48" rests on both.
- The confirmation sessions and the day-to-day repeat of the calibration plan never ran.
- Downstream, F's calibration ran at minutes 0-3 and its runs at 18-25 of the charge; 16 drives on a three-unit base
  sit between B0 and B1 in open loop (5.13), so 48-drive calibrations were not tested downstream.
- Blinding was procedural; seed is confounded with unit; round 1 trained on fzZjN_13's old legs.
- The calibration evaluation's flags: six units (the minimum), validation drives a day after two grids, grid halves
  without a recharge on three units.

## 7. Before writing (in order; no robot time)

1. **GRASP lab and authorship** (robot, rig, platform paper): later, not a blocker (the owner, 2026-12-22).
2. **Claims frozen (done, 2026-12-16):** sections 1-6. The post-hoc analyses the paper may use are exactly two:
   `posthoc.txt` (F's interval, the residual SDs) and the leave-one-out pilot's figure-8 scores beside Table II. No
   other analysis is added.
3. **Closed the leave-one-out study's record (done, 2026-12-16)** as a dated change-log entry in `GC/docs/fleet-policy-plan.md` (four of
   seven run, the seven-unit test never ran, the `--init` leak, the margin below the noise, the post-hoc exclusion)
   and its section of `GC/data/README.md`; not a rewrite.
4. **Prose numbers (done, 2026-12-16):** the one-motor share recomputed by a stored script (B1 reproduced exactly);
   the rest dropped or replaced by stored ones (section 9).
5. **Da et al. (done, 2026-12-16):** the owner saved the PDF (OpenReview's check had blocked every fetch); read in
   full; L's sentence may now be written in section 5's form.
6. **Figure scripts (done, 2026-12-16):** `GC/data/2026-12-16_paper/figures.py` draws Figs. 1-3 from stored outputs
   only (palette validated for colour-vision deficiency; marker shapes as a second code for print). Fig. 1 has the
   seven grids' deviations; the robot and rig photo is still to come from the lab. Captions must say that Fig. 2(a)'s
   M1 uses I-optimal drives and the other curves space-filling ones, and that Fig. 1's axes are the grid's levels
   (0, 55, 60, ..., 120) as equal steps.
   Fig. 3(c) is one forward lap under Z and F on the unit whose Z score is nearest the six units' median Z
   (DB_pK_12). Table II: `GC/data/2026-12-16_paper/table2.py` (`table2.txt`, `table2.tex`), the study's arms and, where
   a unit also ran in it, the leave-one-out pilot's figure-8 scores, all with the same camera scorer; the pilot's
   differences named in its note.
   **Video:** no study charge recorded video (only per-frame poses in `tracker.csv`); RA-L allows one video, anonymised.
   Animations (done, 2026-12-16): `GC/data/2026-12-16_paper/animate.py` renders a unit's Z lap beside its F lap from
   the logged sightings, labelled in every frame as a rendering, not footage (DB_pK_12, both directions).
   Demonstration recording (to do; needs the camera, the remote and DB_pK_12 on a full charge):
   `GC/data/2026-12-16_paper/demo.py`, one charge, unscored, outside the study: the 16 calibration drives and one
   Z and one F lap each way, the overhead camera recorded at half size, 25 frames/s, off the tracking loop (new
   options: `run --video-scale`, `deploy.py --record`; tested with simulated frames: the loop kept 47 of 49
   frames/s, none dropped). A phone view from the side is optional; nothing in either view may identify the lab.
7. **References (done, 2026-12-16):** [REFERENCES.md](REFERENCES.md) lists what the paper may cite and where each
   was read; six were read in full that day, including Klingner et al. 2014 and Da et al. 2026 from PDFs the owner
   obtained (two planned sentences corrected: Belkhale, Klingner), and four unreadable, non-essential ones are dropped.
8. **Map the old draft** (`paper/`, 13 pages, pre-hardware): keep the rig and the prior method, condensed; replace the
   synthetic-population study and every `\hw{}` slot; rewrite abstract, introduction, discussion; drop the variance
   decomposition (never run) and the identifiability derivation unless a sentence needs it.
9. **Anonymised release snapshot:** `charges/*/calibrated.json` and the console logs hold absolute user paths; strip
   them in the released copy, not in the recorded files.

## 8. Robot time, if any (decision rule)

More units scored by the 48-drive rule would be descriptive (fewshot plan, section 10) and the own GP passes it with no
base, so they cannot confirm base plus residual or lift the paper to T-RO or IJRR. If one or two more sessions are
recorded, spend them on the paper's weak points, before submission (RA-L gives about 30 days for a revision): the
validation drives both before and after the short session, the grid in counterbalanced order, fresh charges, and base
+ correction against own GP at k = 16, the one place the base was ahead (Y8Uif_16: 3.33 against 4.09). If base +
correction is ahead at k = 16 on both units, the paper states the base's value with three units of evidence; if not,
it states it with one.

## 9. Changes after the independent review (2026-12-16)

The first version credited the 48-drive result to the base (the own GP does as well), claimed a value for model-based
use that nothing tested, wrote a sentence on the latent arm before Da et al. was read, called a further unit's result
"confirmed", left out limitations (short-session proximity, the exclusions, untested 48-drive downstream), listed two
numbers with the wrong base or margin, budgeted 0.3 pages for references, and offered T-RO through two more units,
which the plans' own rules do not allow. All are corrected above.

2026-12-16, after the review: the reviewer proposed a drift analysis on the six charges' 96 calibration drives (stored
models against the other units' mean). Not done, the owner's decision: it was suggested by a scratch run (chosen
after a look), it is confounded (five of six stored models were recorded on the rig before the camera turned; no
charge-start battery state; fzZjN_13's new legs), and the paper has no room for it. Drift, if wanted, needs its own
planned measurement on the current rig. The claims were frozen the same day.

2026-12-16, the prose numbers (section 7, item 4): the one-motor drives' share of B1's squared error is recomputed by
`GC/data/2026-12-16_paper/paper_numbers.py` (B1 reproduced on all six units; 78 % over the five that drove the
fixed validation list, as the README said; 77 % over six). Dropped, as one unit with no stored output: the grid map's
error on held-out drives and the day-to-day change (contribution 1 no longer lists day-to-day change). Replaced by a
stored number: "units differ" now uses `structure.txt`'s between-unit sd per cell, and "noise" the evaluation's noise
floor (`all.txt`) instead of the README's median scatter.

2026-12-16, references: Da et al. read in full (sim-to-sim only), so L's sentence is written in the fleet plan's
section 2 form and its evidence-map row gives its numbers; no claim changes. Klingner et al. 2014 read in full: the
Droplet has three vibration motors and is calibrated by timing offsets, not a motion model; the sentence is corrected.

2026-12-22, the draft `paper_ral/` (written 2026-12-18) checked by two independent reviewers (an audit against the
stored files, and a cold RA-L review) and corrected, on the owner's go:
- **A claim of this plan was wrong and is corrected** (sections 1 and 5): the open-loop study's tests were not fixed
  "before its data". Its plan was committed on 2026-11-24, after the first unit's grid and validation drives
  (2026-11-12), and changed during recording (logged; one interim look at B1 on three units). True: the evaluation was
  frozen and committed (`04f1a21`) before its single scored run. The downstream study was frozen before its first
  scored charge, after two unscored rehearsals, one on XDSqQ_11.
- Errors in the draft: the own GP's settings come from its own drives; the base's worth now uses the base of five that
  Fig. 2a plots (0.56 at 8 drives, 0.14 at 16; section 4 lists the base of four, 0.49 and 0.08); Z trained on 128
  generated units per round; an unsourced camera frame rate dropped; DRIVE is not said to use an uninformative prior.
- Overstatements removed: that calibration was "unnecessary" or that its value "lies in the model" (the fixed decision
  of the fleet plan's section 10 is stated instead); "only below about 16" is now "up to about 16"; Z0 against Z.
- Two clarifications added from stored outputs, both narrowing: per unit at 48 drives, the own GP is within C-0's
  margin of the unit's table on 6 of 6 and base + correction on 5 of 6 (`owncal.txt`, exploratory); C-1's planned
  t-interval (-0.60, +2.39) (`all.txt`). Not added: an interval for L, the noise floor in score units, the
  simulator's prediction against F's interval (each would be a further post-hoc analysis).
- Citations not read in full dropped (Neural-Fly, Rubenstein 2014, Raoufi 2023); I-optimal design cites Berger 2022.
- `GC/data/2026-12-16_paper/check_draft.py` recomputes 52 of the draft's numbers from the stored outputs and finds each
  in the text; run it after every edit of the draft.

2026-12-22, the order of the paper (proposed by Claude after a review of the project; the owner: "focus on what we have
on our plate", no further experiments). No claim, analysis or experiment added:
- The tracking study comes first (title, abstract, introduction, `04-tracking.tex`), the open-loop study second
  (`05-open-loop.tex`); section 3's order and section 1's candidate title are superseded. The new title, "Policy
  Tracking on Held-Out Units of a Vibration-Driven Robot, With and Without a Short Calibration", awaits the owner's yes.
- "Earlier units helped up to about 16 drives" is narrowed to "on average, not on every unit": against the own GP the base
  is worth 0.56 at 8 drives (3 of 6 units) and 0.14 at 16 (4 of 6), counted from the stored per-unit scores (`lvgp.json`).
- The discussion states that how long a calibration lasts was not tested. The joint table of tests is split by study.
- `check_draft.py` follows the new section numbers and checks the two unit counts (54 numbers).
- v4ZGu_14 stays in the open-loop study (the owner, 2026-12-22). It is out of the tracking study only
  (`GC/docs/fleet-adaptation-plan.md`, section 3): its grid and validation drives of 2026-11-25 are complete and come
  before its right-turn fault was seen (2026-12-10).

2026-12-22, rewrite after a comparison with published papers and an independent agent review (5/10, major revision). The
owner chose to reopen the claims frozen on 2026-12-16 for two exploratory analyses of stored data; no new experiments:
- **New Sec. V, "Why did the calibration add so little?"**, labelled exploratory. Scripts and outputs:
  `GC/data/2026-12-22_posthoc/`. (1) `stored_tables`: on the 16 drives of 2026-12-15 the mean of the other six tables
  predicts better than the unit's own stored table on 4 of 6 units (3 of 5 without fzZjN_13's new legs); Y8Uif_16's table
  went from 2.88 to 7.11 on the same 16 drives in a week. (2) `lap_model`: along the scored laps F's calibrated model
  scores 2.97 against the base's 3.06 (closer on 4 of 6), the own stored tables 4.00 (worse than the base on 6 of 6).
  Wording: "may age", never "drift"; battery, camera set-up, legs and LED cover changed too.
- "How long a calibration lasts was not tested" is replaced by (1); the planned repeat of a grid still never ran. "F was
  fine-tuned on a model better than the base" is replaced by (2).
- **The leave-one-out study** has its own table (`own_policy`: circles too, paired laps: own closer in 8, 8, 8 and 0 of
  8). Newly disclosed: both its policies rolled the pose forward with the unit's own table. Still "not confirmed".
- Added from stored outputs: the simulated prediction for F (0.16 cm, p 0.062); a simulated single-unit policy's losses on
  units 15 and 16 (`2026-12-09_rl_sim_sweep`); unit 14's share of the base's worth (2.14, 0.80).
- **Names in the paper:** units by tag number; Z0, Z, L, F are hand-varied, shared, latent, fine-tuned; B0, B1, M1, C-1
  and C-0 are written out. The tracking tests are now the last rows of Table I.
- Corrected: ARK does not show a calibration (its authors leave it to later work); SPACE's 84 % is a displacement policy
  with an adapter, against 18 % for a policy that outputs commands; the data are "to be released", not "released".
- Figures: Fig. 1 is the arena frame with a lap drawn on it; Fig. 3 shows all six units' laps. Dropped: the open-loop
  detail on one-motor drives (78 %, 15-90 %; in `GC/data/README.md`).
- `check_draft.py` checks 72 numbers. Open for the owner: the title, a close-up photo, the AI disclosure, a read-through.
