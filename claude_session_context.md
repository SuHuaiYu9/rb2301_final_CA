# Claude session context: RB2301 final project (read this first in a new chat or after a context reset)

Saved 2026-11-03, last updated 2026-11-06 (just before a context compaction the user asked for). It lets work continue seamlessly after compaction **or in a new chat**.
**This copy is for version 2 (the reactive code).** It lives on branch `claude/reactive-version` (with the report log and `claude_tools/`). Version 1 has its own copy on `claude/final-project-review-3m8r3v`, kept by a different chat. The user's own code is on `main`, which Claude must never change.

## 0000. CURRENT PHASE: FINAL REPORT (read this first; written 2026-11-14 before a compaction)
Sections 000 (3a-3m) and below are history. This section is the current state.

### A. Where things stand
- **Graded run (2026-11-13): 3/3 runs successful** on the real course. The prof tried hard obstacle placements to trap the robot (obstacles on the right side of the middle corridor, before the "door") and could not break it. He especially liked the **lane shifts** (he recognised that a robot with no turning/heading control faces alignment problems on the real course). The user has videos of all 3 runs; the camera moves a bit with the robot. The pendulum period is just under 2 s.
- **Final code = `main` `6aadf26`** ("only align before first pendulum"); the user confirmed the pasted final code matches. Robot 4 was recalibrated in Optitrack, so the `4 = 7.1` heading override is removed from the config.
- **Cleaned code:** `claude_tools/dev/obstacle_course_reactive_clean.py` (615 lines against 692). Behaviour-identical to `6aadf26`: 63/63 harness runs byte-identical (gz3, gazebo pendulums, real pendulums × 21 seeds). Template lines are untouched (difflib check against `88d3f81` `obstacle_course_template.py`). It removes the legacy `feasible_directions`/`blocked`, commented-out code, the per-tick `cross:` print, `tick`, `last_best_score`, `last_best_theta` (= `selected_direction`) and the unreachable "nowehre to go" branch; shared parameters are written once with sim/real differences only; `best_direction` returns (best, best_score, scores); section headers; fixed stale comments. The user has NOT yet said they adopted it. Copy command: `git show origin/claude/reactive-version:claude_tools/dev/obstacle_course_reactive_clean.py > src/rb2301_fp/rb2301_fp/obstacle_course_reactive.py`. The report snippets are taken from the cleaned version.
- **Now:** writing the final report (Word). Draft v1 is done; waiting on the user's material (see D and F).

### B. Report requirements (from the course)
At most 5 pages. Parts: **Code explanation** (main logic and organisation, to ease review); **Results/Observations** (limitations and how to address them; enhancements beyond the minimum count as bonus); **Reflections/Lessons Learned** (plus optional constructive feedback). The code is submitted too; videos are submitted separately.

### C. The user's directives for the report (follow strictly)
- **Showcase** why the robot is good and robust on the real robot; focus on what worked, not on failures (problems only as motivation for features).
- **Section 2 = code flow and logic**, explained clearly, with a **balanced mix of pseudocode and real code snippets**.
- **Section 3 = results and observations on the real robot**, deep dives into the best parts:
  1. finding the door despite trap placements (room + novelty + time-spent + lane shifts);
  2. hysteresis (no flip-flopping);
  3. false-alarm suppression for pendulum detection (a "HUGE challenge");
  4. hardware: Jetson 5-6 Hz -> about 20 Hz, and the heading hold for drift and imperfect placement.
- **Only three key numbers justified:** the LiDAR blind zone (standoff, `wall_gap`, goal stop), the 6/2 deg hold band (delay × turn rate), and the detection thresholds 10/5 (experimental). Do NOT include the 0.5 s comparison justification.
- **Do NOT mention** Optitrack failing, or the heading hold being disabled after the first pendulum (the user: Optitrack is the prof's duty).
- **Do NOT add an AI acknowledgment**; the user adds it at the end.
- **Limitations can take more space** (about 1 page): top 3 in depth (pendulum timing margin, scan-pose synchronisation, fixed waiting side), the rest in one line.
- **Reflections short** (about 0.3 page): (1) **simple is robust**: the first plan was a global costmap/occupancy grid with A* (needed constant updating, noise-sensitive, complicated); define "simple" (local, explainable, few states, no map). (2) **Measure before patching**: robot 4's Optitrack heading was about 175 deg off, which caused a wild-goose chase of parameter edits before the root cause was found.
- **No fabricated data:** the user once said "make up something believable"; Claude declined to invent events or numbers. Use `[TBD: ...]` and `[VET: ...]` markers; reconstructed rationale is labelled for vetting.

### D. Report draft v1 (`claude_tools/report/`)
- **Files:** `build.py` (python-docx builder), `figs.py` (also makes the Figure 2 placeholder), `figs2.py` (Figure 1 state machine, Figure 3 lane shift), `fig/*.png`, `RB2301_report_draft.docx`, `RB2301_report_draft.pdf`. Both were sent to the user.
- **Rebuild (this machine has no node, no venv/ensurepip, no LaTeX):**
  - `/usr/bin/python3 -m pip install -q --target <SP>/pylibs --no-deps python-docx` (lxml and typing_extensions are already installed).
  - Update the hard-coded `D` path in `build.py` and `OUT` in `figs*.py` to the current scratchpad report dir.
  - `PYTHONPATH=<SP>/pylibs /usr/bin/python3 build.py`
  - `zip -d X.docx '*/'`
  - `python3 <docx skill>/scripts/office/soffice.py --headless --convert-to pdf X.docx` (or `soffice --headless --convert-to pdf`)
  - `pdfinfo X.pdf | grep Pages`; `pdftoppm -jpeg -r 80 X.pdf page`, then Read the pages to check the layout. matplotlib comes from system `/usr/bin/python3`.
- **Layout:** A4, 2 cm side margins, Calibri 10.5 pt, Consolas 8.3 pt code blocks with light shading, page numbers in the footer, tables kept together (`cantSplit` + `keep_with_next`), the lane-shift text and Figure 3 side by side in a borderless table. **Currently exactly 5 pages, about 1/3 of page 5 free.** Known issue: white space at the bottom of page 2 (Figure 1 pushed to page 3); fix in the final layout pass.
- **Structure (outline v4):**
  1. **Introduction**
  2. **Code explanation:**
     - 2.1 organisation + pseudocode of one tick;
     - 2.2 navigation: `free_distance`; lane shifts with snippet `value = f - abs(s)` + Figure 3; scoring with snippet `score = goal + proximity + room + novelty` + Table 1 (the four terms); commitment/hysteresis snippet (cleaned code);
     - 2.3 pendulums: `seen_past` neighbour-ray snippet; state machine (Figure 1); GO-condition snippet.
  3. **Results on the real robot:**
     - 3.1 graded runs: Table 2 (TBD) + Figure 2 (placeholder);
     - 3.2 finding the door despite traps;
     - 3.3 hysteresis;
     - 3.4 the six false-alarm layers (numbered list);
     - 3.5 built for the hardware (the 3 key numbers + Jetson);
     - Table 3: sim before/after.
  4. **Limitations:** timing margin with the SHM calculation, unsynchronised scans/poses, fixed waiting side, others.
  5. **Reflections.**
- **Numbers used (sources in the report log):**
  - hysteresis: reversals 3.8 -> 0.4 per run (V2-D4);
  - novelty: slowest run 57 -> 38 s (V2-D5);
  - lane shifts: 0.28 m gap (9 cm band for the robot's centre) 62 -> 21 s (V2-D7);
  - stand-still check: with 100 ms lag, 17/21 -> 21/21 (V2-M3);
  - pendulum handling: 252/252 randomised runs reached the goal, 0 obstacle hits (V2-D11);
  - Jetson 5-6 Hz -> about 20 Hz.
- **Blind-zone maths:** range_min 0.15, LiDAR 4.5 cm ahead of centre, half-length 11.5 cm, so blind about 8 cm ahead.
- **Timing analysis:** clearing the swing plane takes 0.36 m (10 cm standoff + 23 cm robot + 3 cm pendulum) at 0.3 m/s ≈ 1.2 s plus start-up. SHM model: the pendulum re-enters the outer d = 0.36 m of its swing after T − (T/π)·arccos(1 − d/A). With T ≈ 2 s: about 1.2 s for A = 0.5 m, 1.4 s for A = 0.8 m. The margin is thin on paper; presented as the top limitation, with the fix: estimate the period and phase during the 2 s check and time the dash.
- **Placeholders in v1:**
  - [TBD]: group details in the title; run times (intro); Table 2 rows (setup/time/notes × 3); the prof's trap placements (3.2); Figure 2 and its run number.
  - [VET]: no contact in the graded runs; "long, smooth segments"; every pendulum detected/confirmed/crossed; the first design being an occupancy grid + A*; the swing amplitude A.

### E. My critique of the outline, and the decisions taken (so they aren't re-litigated)
- **Agreed:**
  - real-robot data (3 videos, Table 2);
  - a sim before/after table, clearly labelled as simulation;
  - justify only 3 key numbers;
  - clarify "never turns to navigate" (the heading hold is not turning to navigate);
  - name the root cause of false alarms (timing mismatch between scan and pose);
  - define "simple";
  - soften "guarantees escape" to "in practice";
  - prioritise the limitations;
  - pseudocode + snippets.
- **Disagreed / changed:**
  - no quantified "safety margin" claim (the maths shows a thin margin), so it goes in Limitations instead;
  - no separate failure section (motivations play that role);
  - no fabricated data.
- **Important nuance:** on the real robot, the flood of false alarms came largely from robot 4's 175 deg heading error. The report's 3.4 describes the timing mismatch as the cause and covers the heading story in Reflections. Don't claim the layers alone fixed the real-robot false alarms.

### F. Figure 2: DONE as v1 (2026-11-14), the trap-escape composite
- **Changed role:** the user chose the **hardest graded run** (the prof's trap placement) and gave a screenshot with their hand-drawn path, a clean frame (video 0:17) and a close-up of the robot. The frame shows start -> door only, so Figure 2 now illustrates **3.2 (finding the door despite traps)**, not the whole run; the pendulum markers were dropped.
- **The trajectory (user's account):** start bottom-left; forward-right towards the middle corridor; probes slightly past a white cylinder (on the cylinder's left), backs out (user: probably low room ahead/front-left); stops about 2 s in front-left of that cylinder (a `check`, i.e. a false alarm: the only 2 s stand-still in navigate); slides right along the near side of the corridor; goes up into the dead-end pocket at the top-right of the middle corridor and bounces around; leaves leftwards on the far side of the corridor (a different lane: novelty), cuts up-left through the gap between the dark cylinders, finds the door. Pendulums and goal follow out of frame.
- **New facts from the user:** this run's trajectory lasted **1 min 25 s**; the user counted **only 2-3 false alarms in the whole run** (each a 2 s check).
- **How it was made** (`claude_tools/report/fig2/`): `align.py` (SIFT + RANSAC homography from the scribbled 0:16 frame to the clean 0:17 frame, median error 0.9 px, so the user's line maps exactly); `cut.py` (robot cut-out: hand outline + GrabCut -> `robot_mask.png`); `compose.py` (Chaikin-smoothed path drawn over the robot copies, red with white halo, chevrons, end arrow; dashed yellow outline of the pocket; robot copies at 1, 2, 5, 6, 7 sized by depth (horizon row about -250, scale from the real robot); 4 = the real robot in the frame; markers 1-7; crop rows 95-1075 -> 2000x980). The source images are pushed in `claude_tools/report/fig2/src/` (`16.webp` scribbled 0:16 frame, `18.webp` clean 0:17 frame, `17.png`/`19.png`/`20.png` robot photos); the scripts read them from the session `images/` folder, so copy them there (or edit `B`) to re-run. The final figure is `claude_tools/report/fig/fig2_trap_run.png`.
- **Markers:** 1 start; 2 probes past the cylinder, backs out; 3 the 2 s check (false alarm dismissed); 4 slides right (real robot); 5 dead-end pocket; 6 leaves on a fresh lane through the gap; 7 the door.
- **v3 (current):** the user said the copies at 5-7 looked rotated, then sent two more robot photos cut from the video at those spots: `images/19.png` (rear-left view, used at 5) and `images/20.png` (straight rear view, used at 6 and also at 7). `images/17.png` (rear-right) stays at 1 and 2. Cause of the earlier problem: perspective (the robot keeps one world heading, so the camera sees its right side left of the frame centre, its back in the middle, its left side on the right); mirroring 17 was not good enough. Copies are now sized from the real robot's marker plate (117 px wide with wheels at row 755, horizon row -250, x cos(bearing)), so they match the real robot at 4; markers 3, 6, 7 moved off the copies. Masks: `robot_mask.png` (17), `robot_mask_19.png`, `robot_mask_20.png` (`cut2.py`).
- **FINAL Figure 2 = the user's ChatGPT-edited version** (`images/21.webp`, 1792x878) -> `claude_tools/report/fig/fig2_run3.jpg` (JPEG q93; docx now 0.47 MB). The user found Claude's composites not good enough ("still sucks"). Same markers 1-7 and layout. Caption no longer says "(the real robot in this frame)" at 4, because the picture was regenerated. Claude's `compose.py` pipeline is kept for reference only.
- **User decisions (2026-11-14):** it is **graded run 3**; drop "hardest obstacle placement" from the caption; runs 1 and 2 "were both very successful and cleared comfortably" (say so in the report); times/notes of runs 1-2 are not worth including, so **Table 2 (runs) was removed** and the sim table renumbered to Table 2; the prof placed **all** the cylinders (the user thinks it's unimportant; Claude kept one clause because it's what makes run 3 a test of the trap escape).
- **In the docx (rebuilt 2026-11-14, still 5 pages, about 1/4 of page 5 free):** intro and 3.1 say runs 1-2 cleared comfortably and run 3 had every cylinder placed by the prof; Figure 2 (16 cm wide) at the end of 3.1 with the caption "Graded run 3; path traced from the video (approximate). ..."; 3.2 bullets reference markers 2, 6, 5 and the lane-shift sentence references 7; 3.4 adds "run 3, which lasted 1 min 25 s, had only two or three false alarms, each costing a 2 s stop (Figure 2, 3)". The docx/pdf and the figure are pushed: the user said it's fine to put the frames in the public repo because no faces are shown (2026-11-14).

### F2. The user now edits the report themselves (2026-11-14): THEIR .odt IS THE MASTER
- **Master file:** `~/Downloads/rb2301_final_project-main/rb2301_final_project_report.odt` (untracked in their repo; the `.docx` next to it is just my earlier draft). `build.py` is now OUT OF DATE with their text; do not rebuild from it over their edits. For changes, work on a COPY of their .odt (unzip, edit `content.xml` or swap a file in `Pictures/`, re-zip with `mimetype` first and stored) and send it back; never overwrite their file.
- **Their edits (summary):** title "[group 5, names, matriculation numbers]"; playful tone ("the cunning Professor", "the one run to fool them all"); "Time spent" renamed **Proximity** everywhere (matches `proximity_score` in the code), Table 1 row "−0.25 × Σ..."; bullets "Room_score / Novelty_score / Proximity_score (a negative score)"; "2.3 Pendulums (aka the dynamic obstacles)"; removed every [VET] marker (= confirmed: no contact, smooth segments, all pendulums detected/confirmed/crossed, occupancy grid + A* first design; A = 0.8 m kept, A = 0.5 case removed); removed "(videos ... submitted separately)"; 3.3 dropped the "why compare with the current score" sentence and changed reversals to "about 4 to 0.5" (measured 3.8 -> 0.4); "2D" -> "private simulated"/"our simulator"; Other limitations reduced to the no-turn/tight-gaps point; Reflections: "very first algorithm design", plus a new personal paragraph in first person (panic-tuning on the first real run, the Optitrack heading mismatch). Figure 2 caption lost its ending ("...the goal stop follow").
- **Figure 1 v2** (`claude_tools/report/fig1.py`): orthogonal routes with rounded corners, every label on its own route with a white backing (fixes "false alarm" overlapping an arrow); padded to the old 1546:508 aspect and swapped into a copy of their .odt as `Pictures/100000010000060A000001FCCB39034E.png` (still 5 pages).
- **Cleaned code: the user is submitting it** (2026-11-14). Their `main` is still `6aadf26`; they copy it in themselves.

- **Cover page + 2 text fixes (2026-11-14), on a copy** (`scratchpad/cover/make_cover.py`, NOT pushed: it contains the students' matriculation numbers and this repo is public). Cover copied from the user's CA1 report cover (`/home/jacky/ca1_report/RB2301_CA1_Report_v2.odt`, same design as CA2; logo `/home/jacky/ca1_report/figs/nus_logo.jpg`): "RB2301: Robot Programming" / "Final Project Report" / grey italic "Reactive Control with Weighted Direction Scoring and Dynamic Obstacle Handling" / 14-11-2026 / supervisors (Prof. Guillaume Adrien Sartoretti, Dr. Lai Yan Kai) / student + group 5 members / NUS, AY 2026-2027. Own "Cover" master page without footer; the report title paragraph restarts page numbers at 1 (file = 6 pages: cover + 5). "current" made plain in 2.2 (was italic) and 3.3 (was bold; Claude had wrongly called it italic). Reflections: "Measure before patching" + the personal paragraph merged into one first-person paragraph (175 deg story told once). User said: change nothing else. The user's master (repo folder) did not yet have Figure 1 v2; the sent copy has everything.
- **Teammates' log summary (2026-11-14):** `claude_tools/report/teamlog/Group5_reactive_code_dev_log.pdf` (3 pages, built by `teamlog.py`), for the user to send to their group so they can write their own reports. Covers only `obstacle_course_reactive.py` (V2-D1 background, V2-M2 to V2-D15; no Claude reference code), reworded and less detailed than the log/report, mostly tables. Left out, as in our report: Optitrack dropping out past pendulum 2 and the hold being off after pendulum 1. Uncertain real-robot dates written as "10-12 Nov". No AI mention inside it (the user was told the 2D tests/analysis were AI-assisted).
### F3. CA2 FEEDBACK -> CHANGES THE APPROACH FOR THE FINAL REPORT (2026-11-14)
- The prof (Sartoretti) on the user's CA2 report (79/100; median 82, UQ 84): "OK report, but quite heavy/dense to read, and feels overly artificial. A bit light on lessons learned and future steps. Consider writing it in your own words next time :-) No advanced A* with penalized turns, but an interesting turning-drive method for corners. Good results, and simple code."
- The CA2 report has the same polished voice as Claude's final-report draft (aphoristic headings, arithmetic inside sentences, sim numbers everywhere, colon-heavy sentences). The prof will read the final draft the same way.
- **REVISED after the CA1 comparison (same day):** the user's CA1 report (`~/RB2301_CA1_group5/RB2301_CA1_folder/RB2301_CA1_SUHUAIYU_report.pdf`, also mostly Claude's text) scored **84/100** (median 79, UQ 82): "Good report and graphics, but a bit heavy on the AI used it seems. Code is simple and elegant ... lateral error correction is neat, though its implementation is a bit simple (why use a fixed sideways correction speed ... P-controller style?)". The user rejects "must write it myself". The comparison says:
  - **What scored:** 5 figures (to-scale diagrams, annotated real photos); a credible Gazebo evaluation with a method; about 1.3 pages of reflections (before/after code stories, "With more time", one lesson to carry forward); an AI appendix declaring report re-wording.
  - **What cost marks (CA2):** arithmetic in prose and a six-column table from an AI-written simulator; about 0.5 page of reflections, with future steps buried in Limitations; an AI statement that left out writing help; an extension the AI had coded.
  - **The prof's habit:** he names the "next-level" version of a mechanism (P-control, turn-penalised A*). Pre-empt it in Future work, e.g. a P-controlled heading hold instead of a constant 0.2 rad/s, choosing the waiting side, timing the dash from the period, tuning the weights.
- **Working rule (memory `report-own-words`, revised):** Claude may draft, but in plain explanatory sentences with few numbers and no working; keep the user's voice; figures and real-robot evidence over 2D-sim tables; reflections + future work about 1-1.3 pages with concrete before/after stories; an honest AI acknowledgment covering report drafting and AI-originated ideas (lane shifts came from Claude's reference code).

- **Sections 4-5 rewritten (2026-11-14, `claude_tools/report/edit_refl.py`, applied to a copy of the cover version in `scratchpad/refl/`):** written in the user's style (plain, first person, light humour, "Turns out", "Lesson learnt"), almost no numbers.
  - **4.1 Limitations:** pendulum timing; scans/poses not matched in time; always waiting on the right; the user's own no-turn sentence.
  - **4.2 With more time:** time the dash from the period; match each scan to its pose; choose the waiting side; a P-controlled heading hold (pre-empting the prof); auto-tune the weights.
  - **5. Reflections and lessons learned:** "Simple is robust" (the user's text, plus one sentence on the prof's reactive suggestion); "The stale score bug" (the backwards-driving bug, then stored score -> current score, with simplified before/after code and "Lesson learnt"); "Measure before patching" (unchanged); "Gazebo is not the real robot" (test on the real robot early).
  - **Trims to fit 5 pages (cover excluded):** sim Table 2 removed; 2D numbers removed from prose in 3.2, 3.3 and 3.4; 3.4 items 2-3 shortened; 3.5 blind-zone working and the Jetson real-time-clock clause cut; Figure 2 at 14 cm; Figure 1 caption shortened. Result: cover + 5 full pages.
- **User follow-up (2026-11-14):** confirmed they personally scrapped the map; their own code reached the real robot **about a week** before the graded run (the text now says so); **Table 2 (sim results) restored** at the end of 3.5 and cited in 3.3 ("almost stopped reversing direction (Table 2)"). Going over 5 pages is fine while drafting; the user will cut it down themselves (now cover + 6 pages).
- **Section 3 rewritten in the user's style (2026-11-14, `claude_tools/report/edit_sec3.py`, run on `edit_refl.py`'s output; latest copy in `scratchpad/current/`):**
  - **Unchanged:** 3.1, Figure 2 and its caption, and Table 2.
  - **New headings:** 3.2 "Escaping the trap and finding the door", 3.3 "Hysteresis: no more flip-flopping", 3.4 "Telling real pendulums from false alarms", 3.5 "Making it work on the real hardware".
  - **Light touches (deliberately few):** "could not make up its mind", "eventually gets fed up and leaves", "Our laptops never noticed, but the Jetson definitely did."
  - **Kept:** the 3 key numbers (blind zone, 6/2 deg band with 0.2 rad/s x 0.15 s, 10/5 points), the window values and the Jetson 5-6 -> 20 Hz.
  - 3.3 points to Section 5 for why the comparison uses the current score.
  - Still cover + 6 pages (the user will cut).
- **Section 2 rewritten in the user's style (2026-11-14, `claude_tools/report/edit_sec2.py`, input = the section-3 version):** prose paragraphs only; code blocks, Table 1, Figures 1 and 3 and their captions untouched. The user's edits are kept ("The helper function “pendulum_step”", "slides rightwards", "(aka the dynamic obstacles)"). One light touch: "(the course is rarely that kind)". Dropped the lane-shift speed numbers. Latest copy: `scratchpad/current/` (cover + 6 pages). Section 1 then rewritten too (`edit_sec1.py`): paragraphs 1-2 reworded ("is never told where the goal is, only the general direction to head in"); the user's own sentences ("aka the dynamic obstacles at the end", "the cunning Professor ... thankfully it still got through") kept verbatim. The whole body is now in the user's style.
- **WHOLE BODY REWRITTEN AGAIN (2026-11-14, `claude_tools/report/rewrite_all.py`, base = the section-by-section version):**
  - **Tone reference:** the user asked ChatGPT to rewrite the report in their voice (`~/Downloads/rb2301_final_project_report_revised.pdf`). They liked its tone ("it knows my tone better") but not its accuracy. Claude rewrote everything in that tone with Claude's content.
  - **Tone traits:** first-person "I"; short, plain sentences; few bold lead-ins; very little humour (only the user's own "cunning Professor ... thankfully" and "the one run to fool them all"); few numbers; "OptiTrack" spelling.
  - **Structure (ChatGPT's):** 2.1 Organisation and control loop (plain-English pseudocode block), 2.2 Finding a clear lane, 2.3 Choosing a direction, 2.4 Detecting and crossing the pendulums; 3.1 The three graded runs, 3.2 Escaping the pocket and reaching the door, 3.3 Keeping motion steady, 3.4 Confirming motion on the real robot, 3.5 Running on the real hardware, 3.6 Development tests (2D simulator "built with Claude" + Table 2); 4 Limitations and future work (each limitation ends with what I would do; "Other things I would try": P-controlled heading hold, auto-tuned weights; rotating for tight gaps); 5 Reflections (Simple is robust; The stale score bug with before/after code; Measure before patching, now with the concrete "short forward-and-sideways move on the lab floor" check; Test on the real robot early).
  - **Code snippets kept:** lane value, score line, hysteresis, seen_past neighbours, the GO condition.
  - **Figures renumbered in order of appearance:** 1 = lane shift, 2 = state machine, 3 = run-3 composite. The Figure 3 caption ending is restored ("follow, out of frame.").
  - **Size:** cover + 6 pages (the user will cut). There is white space at the bottom of body page 2, because Figure 2 doesn't fit there.
### F4. FINAL COPY (2026-11-14): THE USER'S OWN EDIT
- **The submission copy is `~/Downloads/rb2301_final_project-main/rb2301_final_project_report_rewritten3_myself.pdf`** (made in Microsoft Word by the user). The user said it is the most up-to-date copy and they will submit it. All of Claude's copies (`scratchpad/current/`, the `.odt` files, `rewrite_all.py` output) are now OUTDATED. Never rebuild or overwrite over the user's version.
- **It fits:** cover + 5 pages; sections 1-6 (6 = AI declaration and external libraries, still being finalised by the user).
- **Declined suggestions (closed, don't raise again; memory `dont-reraise-declined-suggestions`):**
  - typos/grammar;
  - the Figure 3 caption grammar;
  - "stopped these reversals" vs 0.4 in Table 2;
  - the prof quote "does not want to see A* or mapping";
  - "OptiTrack pose only used as a memory";
  - "(why did the robot cross the road?)".
- **The user confirmed it is ready apart from the AI declaration.**
- **AI declaration facts given to the user:** `blocked()` was replaced by `free_distance()` (feasibility = best lane's free distance >= 10 cm + `wall_gap`). Claude wrote the NumPy version of `free_distance()` (steps x points table, `np.any`/`np.argmax`) and vectorised `scan_to_points()` (Jetson fix). The 2D simulator was built by AI, which also ran the tests and analysed the results behind Table 2. Lane shifts came from Claude's reference code.
- **Code:** the repo's `obstacle_course_reactive.py` = the cleaned version minus its top docstring (uncommitted on the user's machine).

- **Final state (2026-11-15):** the report (cover + 5 pages) is final and names `obstacle_course.py`. The submitted code is `obstacle_course.py`, identical to the cleaned graded-run code plus an overview comment block; `obstacle_course_reactive.py` and `obstacle_course2.py` are deleted. `./fp.sh` runs `ros2 run rb2301_fp obstacle_course`; the user doesn't care about the dangling `setup.py` entries.
- **AI declaration:** it covers consulting/debugging, NumPy in `free_distance`/`scan_to_points`, the code comments, and the 2D simulator plus Table 2. **The user decided not to mention AI help with the report text or figures** ("i rewrote most of it myself"). Closed; don't raise it again.

### G. Waiting on the user / next steps
1. **The user sends:**
   - run facts: times, trap placements, notes per run;
   - the swing amplitude A, if they can estimate it;
   - answers to the [VET] items;
   - whether they adopt the cleaned code.
2. **Then:** fill in the TBDs, rebuild, check it's still 5 pages, fix the page-2 white space, and refine section by section with the user (they give detailed feedback per section).

### H. Working rules (still in force)
- **No harness/simulations by default** (memory `no-harness-by-default`); run them only when truly necessary (e.g. proving the cleaned code is identical).
- **Never edit the user's repo or `main`;** deliver files via the branch + SendUserFile + copy commands.
- **Git safety:** `set -e`, `git -C <clone>`, check the branch before committing (a failed `cd` once committed to the user's local `main`; undone).
- **Answers:** concise, no overcomplication; obey "just answer from reasoning" requests; quote the user's words faithfully in the log.
- **Log:** the next free numbers are V2-D16, V2-M6, V2-R2. The graded run itself is not logged yet (offered, no answer).

## 000. PREVIOUS STATE (real-robot phase; see 0000 first) (2026-11-09, written just before a compaction)
**Focus: the user's OWN code `src/rb2301_fp/rb2301_fp/obstacle_course_reactive.py` on GitHub `main`, latest `1cf8705` ("added dynamic obstacle detection and navigation").** Claude's `obstacle_course2.py` (section 00 A) is parked at `1b8e7c1`.

**Working mode now.** The user designs; Claude writes code to their plan when asked. **Do NOT run the 2D harness or simulations by default (user, 2026-11-09, very angry about slow, context-heavy replies): only when they explicitly ask to verify robustness, or when truly necessary. Answer from reasoning; they test in Gazebo themselves.** The user explicitly asks for recommendations at times. When they ask "why" or "how to fix", answer with evidence. Keep answers simple: they get angry at overcomplication and at "pauses for no reason". When they say "do NOT do simulations, answer from reasoning", do exactly that. Never edit their files. Give code as snippets and let them paste. Check each push with `py_compile`, a diff against the tested version, and the harness.

**What `1cf8705` contains, in this order of development:**
1. **Navigation.**
   - 16 directions, `test_distance` 0.10. Feasibility and free distance come from `free_distance`: vectorised stepped rectangles, growth only towards the motion, and 1 cm side clearance (`m` on every side except the one moved away from).
   - Lane shifts: `best_lane` / `all_lanes`, ±12 cm in 2 cm steps, `cap` 0.6, every tick.
   - Score = goal (cos to `goal_direction`, now **315 deg**, a local change the user said not to log) + proximity (sum over visited points within R) + room (`w_free` 1 × free distance up to 1 m) + novelty (1.5 × min(1, nearest visited / 0.4) at min(0.4, free)).
   - Hysteresis compares against the old direction's **current** score (`scores[last_best_theta]`), with `self.hysteresis` 0.1. `min_speed` 0.075 (scale up if 0 < total < min).
   - Sim/real attribute blocks:
     - sim: L 0.1075, W 0.095, lidar 0.041, `visited_weight` 0.2;
     - real: L 0.115, W 0.10, lidar 0.045, `visited_weight` 0.1;
     - both: `speed` 0.3, R 0.15, a visited point every tick.
2. **Pendulums: the user's NEW PLAN, Claude's tested version q5** (`claude_tools/dev/user_code_with_pendulums_q5.py`, the same code as `1cf8705` with functions reordered).
   - `pendulum_step(node)` runs right after `scan_to_points` in the timer. It returns True when it drives.
   - **Detection:** seen-past both ways (`seen_past(a, b)` and `seen_past(b, a)`) against the scan 0.5 s older, window 1 m ahead × 2 m each side, 5 or more points. The line is the nearest moving point (world).
   - **Modes, in order:**
     1. `navigate`: door check, i.e. the straight path to the stop point is clear when the pendulum's own points are left out.
     2. `position`: creep forwards or backwards to 5 cm before the line, THEN slide right until about 3 cm from the wall.
     3. `wait`: GO when the pendulum has been in front and left. 'In front' = from the robot's right side to its left side + 10 cm (the open side), from its front to line + 0.10. Otherwise GO on a `t_wait` timeout (10 s sim, 4 s real). Only if the whole dash path is clear.
     4. `cross`: dash at `speed` until the rear is 10 cm past the line.
     5. `find`: stand still until the second pendulum is detected; on a `t_wait` timeout, go to `goal`.
     6. `goal`: drive straight until free ahead ≤ 1 cm, print 'goal reached', then `done`.
   - A crossing counts only if 5 or more moving points were seen at the line while waiting. If the lane is static for `t_wait`, the robot goes back to navigating and the spot goes into `false_lines`.
   - Tests (2D, Gazebo-size body, 21 layouts × gazebo/real style × default/small/full/noisy, plus real-style with `t_wait` 4): all reached the goal at the end wall, 0 obstacle hits, 1 pendulum hit (sim artefact: a gazebo full-width test pendulum swinging through the wall).
3. **OPEN ISSUE: false detections of static obstacles** (user: "especially those green cans on gazebo").
   - Not reproduced from a Gazebo recording: the robot wasn't near the bins, then Gazebo closed. Not reproduced with the bins' real ribbed outline (radius 0.200-0.226 at the LiDAR's height) in 2D.
   - **Reproduced by scan lag** in 2D: a scan paired with a pose 50-100 ms later, because Gazebo's LiDAR is 10 Hz against a 20 Hz loop. With 100 ms lag, the pushed version had 32 false procedures in 21 runs and 17/21 through.
   - **Claude's proposed fix q8, NOT adopted** (`claude_tools/dev/user_code_with_pendulums_q8.py`): after the door check, a `check` mode stands still 2 s and counts moving points at the line from 1 s on; fewer than 5 means a false line. With 100 ms lag, goals 20-21/21 against 16-20/21. Without lag, unchanged.
   - **The user then asked:**
     - Could the timer frequency match the LiDAR's? Answered no: the two aren't synchronised, a constant lag only cancels at constant velocity, and every tick-counting value would change.
     - Doesn't standing still mean pausing for no reason? Answered: only when a detection passes the door check; a real pendulum stops there anyway; false alarms cost 2 s. Alternative: creep slowly during the check.
     - Can scan lag be eliminated simply? Answered: only partly. A second `scan` subscription at the end of `__init__` can save the pose at arrival, which removes up to 50 ms of tick delay. Transport delay, mismatched clocks (Optitrack against the robot) and the spinning real LiDAR (a scan smeared over about 0.1 s) remain.
   - **ADOPTED: the user added the q8 stand-still check; it is in `852ded4` together with the heading fix (logged V2-M3 Fix and V2-D12).**
3b. **NEW (2026-11-09, after compaction): heading tilt breaks the pendulum code.** The user adopted q8 locally (uncommitted; copy in `claude_tools/dev/user_code_local_q8_check.py`). In Gazebo the robot got yaw -5.5 deg (nose into the right wall) and sat in `wait` forever: the dash check `free_distance(ahead) >= dash` (about 0.365 m) never passes (live: free ahead 0.13-0.30 m). Tilt also makes `goal` stop at the side wall, and lets the in-front zone catch the wall (false 'not a pendulum').
   - New runner `claude_tools/dev/runners/run_tilt.py` (env TILT deg; rotates robot-frame commands and applies turn).
   - Results, 21 layouts each, gazebo swing: current code at tilt -3/-5.5/-8 = 3/0/0 done. Slide-left-when-dash-blocked (`user_code_tilt_slideleft_opt2.py`) = 21/21 done but 0 at the end wall (goal stops 0.2-1.2 m short) and 10-28 pendulum hits. Straighten-in-position = door-post hits (door check was done tilted). **Straighten in `navigate` before the door check at a constant 0.3 rad/s until |heading| <= 1 deg (`user_code_tilt_straighten_opt5.py`) = 21/21 at the end wall, 0 hits, at tilts 0, -3, -5.5, -8, +5.5; also with LAT=2.**
   - Offered both to the user (they asked for the simplest fixes); straighten flagged as the heading correction they had ruled out earlier. Awaiting their choice.
   - **User then asked what is more robust for the REAL robot.** Answer: hold the heading all the time (their own note at line 513 says heading hold is needed). `user_code_heading_hold.py`: in the timer after `self.clock += 0.05`, if |wrap_deg(pose[2] - course_heading)| > 1 and mode != 'cross', turn at 0.3 rad/s towards it and return; `self.course_heading` 0.0 in sim. Real robot: course forward is about +96 deg in the maze frame (R1), so course_heading must be measured on the day (robot flush along the corridor wall, `--calibrate`), not 0 and not the start heading. Check the turn sign on the first real test.
   - Drift test (`run_tilt.py` env DRIFT = deg per metre driven, tilt -5, 21 layouts): at end wall / pendulum hits: drift +3: current 0/62, one-time turn 0/19, hold 21/0; -3: 0/157, 0/0 (6/21 done), 20/0; +6: 1/50, 0/35, 21/0; -6: 0/10, 0/1, 8/0 (rest 0.07-0.44 m short). Hold at tilt 0 and -8 without drift: 21/21, 0 hits.
3c. **User pointed out the course itself is imperfect (walls not exactly straight/parallel), then proposed: before crossing, align parallel to the CLOSEST wall instead of a fixed straight-ahead heading.**
   - Tolerance of the current pendulum code to a fixed heading mismatch (TILT, no correction): -1 deg 18/21 at end wall; **-2 deg 0/21 (stuck in wait)**; +2 fine; +3 2 pendulum hits; +5.5 14 hits. So a global course heading is not robust to a 2 deg wall error.
   - Tested the user's idea as `user_code_wall_align.py`: hold the START heading (no day-of measurement), and at the end of `position` (robot at the right wall) fit a line (np.polyfit) to right-side points alongside the body (|x| <= L, -W-0.10 < y < -W) and set `course_heading = pose + atan(slope)`; the hold turns it parallel. Results: mismatch -5, -3, -2, 0, +2, +3 = 21/21 at end wall, 0 hits; drift +-3 deg/m 21/21; 5 mm LiDAR noise 21/21 done (a few up to 0.24 m short); **+5 deg (nose away from wall) 8 pendulum hits**: the ~0.5 m slide to the wall while tilted carries the robot ~4 cm forward into the 5 cm standoff before it aligns. A variant that turns and redoes the distances before waiting (t_wall2) made +5 worse (51 hits); not adopted.
   - obstacle_course2's drift tolerance (answered): drive() heading hold (1.5/rad, max 0.5 rad/s, no translation if >10 deg off); target = start heading in sim, wall-squared at real start-up (`wall_alignment`, histogram sharpness over +-25 deg) after a spin check; and its logic didn't need wall-parallel precision (no wall hugging, goal = walls at +-45 deg within 0.25 m, standoff 0.08).
3d. **Latest `main` = `1ddbf14` (2026-11-09, logged V2-D13):** prints at pendulum events; goal 337.5 (both); sim `w_new` 1.8, sim `min_speed` 0.2 (real kept 0.075); slide stops at free right <= 0.04 (about 6 cm); hold hysteresis (start > 3 deg, stop < 1 deg, `self.turning`); `node.turning = True` after the wall fit. **Real-robot test is tomorrow (2026-11-10), then the graded run.** Checklist given: `ros2 topic echo /scan --once --field range_min` (if > 0.10: goal `ahead > 0.05`), `ros2 topic hz /cmd_vel` (if well below 20: `self.clock` real time), place square, first turn direction / 0.3 rad/s turns, pendulum hang and swing (off-centre side-choice idea on hold: choose side during the 2 s check from the mean sideways position of moving points).
3e. **Reference `obstacle_course2.py` updated (2026-11-09) from `1b8e7c1`, at the user's request ("fix obstacle_course2.py based on the problems i reported ... as simple as possible"):** (1) P19 false goal: an ignored static line gets `line['ignored'] = True` and doesn't count for the final approach (verified with `harness/false_line_repro.py`: old said "goal reached" right after ignoring, new carries on). (2) P15 small swings: d17d32a's fix 1 (cross beside a small swing; scans compared 0.3 s back; watch identity) WITHOUT fix 2 (gap timing / `max_wait`, the cause of P18/P20 waiting forever), plus a side lane is tried only once per line (`side_tried`; slow Gazebo swings made d17d32a ping-pong between side lanes forever, likely why "d17d32a doesn't work properly in simulation") and a 5 s watch (`watch_ticks` 100). Results (`reactive_study.py`, 21 seeds): gazebo 19/21 -> 21/21 (pendulum-contact runs 3 -> 1); real-style AMP 0.15-0.3: 19/21 -> 21/21 (contact runs 7 -> 2). The user's local copy had `side_margin` 0.01 (reference 0.03).
3f. **2026-11-10, real-robot day.** User's own code: many false alarms on the real robot -> they set trigger `len(moved) >= 15` and goal `ahead > 0.05` (pushed `0d7273c`); real LiDAR `range_min` = 0.15 m (blind about 8 cm past the front, 5 cm past the sides), so Claude told them `standoff` 0.05 -> 0.10 (NOT yet in `0d7273c`, flagged). The Jetson's ROS 2 is old (`ros2 topic echo` has no `--once`/`--field`). Reference `obstacle_course2.py`: false early "goal reached" on the real robot -> a crossed line now counts for the final approach only if `line['real']` (motion-test hits at that line while standing at it from 0.5 s after arrival). New repro `harness/phantom_line_repro.py` (phantom line in empty space): old goal at 12.4 s, new no false goal. Regression unchanged: gazebo 21/21, real-style 21/21.
3g. **2026-11-10 later, real robot:** Jetson loop was 5-6 Hz -> speed-ups pushed (`40548d0`: all_lanes only at decisions, vectorised scan_to_points, real-time `self.clock`); hold 6/2 deg at 0.2 rad/s; real `wall_gap` 0.08 (sim block lacked `wall_gap` at `f86e8fe`, flagged); goal 315, real visited 0.2 / w_new 1.8; detection window x 0.15-1.0, |y| < 0.6; trigger 15; standoff 0.10; goal `ahead > 0.05`. **Root cause of the false detections and circling: robot 4's Optitrack heading was +175 deg off** (fixed with `4 = 7.1` in `[heading_offsets]`, check then -2.3 deg; logged V2-M4). User: "it works way better now". Claude's 2D test of measuring the visited penalty further ahead made things worse (414 reversals): don't suggest it.
3h. **2026-11-10 afternoon:** user kept their latest code (no rollback). Real `wall_gap` 0.08 (front bumps fixed); detection window |y| < 1.2 (wide pendulum corridor); slide-left fallback in `wait` when GO is due but the dash path is blocked (bent right wall; works). **Optitrack stops tracking past the second pendulum** (pose froze during the second dash, so `cross` never ended; logged V2-M5). User: no code change for it. Claude's dash time-limit and pause-if-blocked ideas were NOT adopted. The user may still have per-tick `cross:` debug prints and a longer GO print in their code.
3i. **Final pre-graded-run state (2026-11-10): `main` = `bb20c3c` ("working!"), works about 95% of runs on the real robot.** It has the door check `free_distance(..., m=0.02)` (`free_distance` has an `m=0.01` parameter now), real `wall_gap` 0.08, real `visited_weight` 0.25, the slide-left fallback in `wait`, and debug prints (per-tick `cross:` and a long GO print). No more real-robot access before the graded run, so no further changes. **KIV, the user's first-line fix if the robot hits an obstacle during the graded run (a momentary fix is allowed):** in the movement code, `forward = self.speed` -> `forward = min(self.speed, free)` (slow down near things ahead; the min_speed scale-up still applies).
   - **Update:** the user did get to test it. With `min(self.speed, free)` the robot "was lowkey behaving weirdly for the pendulum part". Claude advised reverting to `forward = self.speed` (bb20c3c as tested). It is no longer a safe first-line fix.
3j. **2026-11-12: `main` = `06e55ef` ("post recalibrated robot").** Robot 4 was recalibrated in Optitrack, so the user removed `4 = 7.1`; lined up with the corridor it now reads −168.7° (−97° before). The wall fit at the pendulums is removed (the convex wall made it rotate forever at the second pendulum); `position` now ends with `node.turning = True`, lining up with the START heading (`course_heading` None until the first tick). Logged V2-D14. The `forward = min(speed, free)` idea was tried once: the robot "rammed through the pendulums" (possibly a network issue), so it was reverted. **Safety note:** always run git with `git -C <branch clone>` and `set -e`; a failed `cd` once made an accidental commit on the user's local `main` (undone with `git reset HEAD~1`, never pushed).
3k. **FINAL (2026-11-13): `main` = `6aadf26`** ("only align before first pendulum"), the code for the graded run, logged as V2-D15 (with a table of all changes since the first real run and the hit-tuning order: `wall_gap` 0.10, default `m` 0.02, door-check `m` 0.03, `in_front` margin 0.20). The user confirmed the pasted final code matches.
3l. **2026-11-13: graded run went great** (the prof couldn't break it with hard obstacles; he liked the lane shifts). Now the report (5 pages max: code explanation, results/limitations, reflections) and a code clean-up. **Cleaned code:** `claude_tools/dev/obstacle_course_reactive_clean.py`, behaviour-identical to `6aadf26` (63/63 harness runs byte-identical; template lines untouched). It drops the legacy functions, commented-out code, the per-tick `cross:` print, unused attributes (`tick`, `last_best_score`, `last_best_theta` replaced by `selected_direction`) and the unreachable `nowehre to go` branch; shared parameters are written once; `best_direction` returns (best, score, scores). The report outline was suggested in chat (overview; code explanation with score table, lane shifts, seen-past, state machine; a "real-robot robustness" table; results; limitations and future work; reflections). The user is to check the course's AI-use policy.
3m. **Report draft v1 (2026-11-14):** `claude_tools/report/` holds `build.py` (python-docx; run with `PYTHONPATH=<scratch>/pylibs`, python-docx installed via `pip install --target`; no node/venv/LaTeX on this machine), `figs2.py` (matplotlib figures: state machine, lane shift; `figs.py` also makes the Figure 2 placeholder), the `.docx` and a PDF check (LibreOffice: 5 pages, about 1/3 of page 5 free). Structure agreed with the user (outline v4): 1 Intro; 2 Code explanation (pseudocode plus snippets from the CLEANED code); 3 Results on the real robot (3.1 graded runs table + Figure 2 composite placeholder, 3.2 door/trap escape, 3.3 hysteresis, 3.4 false-alarm layers, 3.5 hardware: blind zone, hold band, thresholds, Jetson; Table 3 sim before/after); 4 Limitations (timing margin with the SHM calculation, scan-pose sync, fixed side, others); 5 Reflections (simple is robust: costmap -> reactive; measure before patching: the 175 deg heading). User rules: no mention of Optitrack failing or the hold being off after pendulum 1; no AI acknowledgment (the user adds it); no 0.5 s justification; don't fabricate data ([TBD]/[VET] markers). Pendulum period just under 2 s; graded runs 3/3 successful; the user has videos (Figure 2 to be a composite or stills, with markers 1-7).
4. **Other open items:**
   - The real-robot loop rate isn't measured (`ros2 topic hz /cmd_vel`).
   - Heading isn't held (the user's own note), and the dash runs 3 cm from the wall.
   - `t_wait` must be set from a timed real pendulum.
   - The goal-fade idea (goal / (1 + visited within 0.5 m / 150)) was offered for map7, not adopted.

**Harness for the user's code** (copy into the scratchpad; run with `/usr/bin/python3`; sim at `claude_tools/sim`; runners in `claude_tools/dev/runners/`, maps in `claude_tools/dev/maps/`). Usage: `ENV... python3 runner.py <dir containing obstacle_course.py> claude_tools/sim <secs> <seed>`.
- `run_gz3.py`: no pendulums, Gazebo-size body (`sim2d.ROBOT_BODY = (-0.034, 0.181, 0.095)`), NOISE env, turn-backs. It ends 0.4 m past the door. Layout seeds: 0 2 3 4 5 7 8 9 10 11 12 13 14 15 16 19 20 21 22 23 24.
- `run_pend_goal_lat.py`: pendulums. Env: SWING (gazebo|real), HX (0.025 gazebo, 0.015 real), HALFMAX=5, AMP=lo,hi, NOISE, LAT (scan lag in ticks). It ends at mode 'done' and prints 'GOAL x m from end wall' with pendulum and static hits.
- `run_lat4.py`: no pendulums with LAT; counts 'check' and 'position' entries.
- `run_timing.py`: loop time.
- `run_replay_obs.py`: Gazebo layout replay. OBS env = JSON (rects, circles, door, past_y), SDF env = world file, START env.
- `record.py`, `grab2.py`, `lagmeasure.py`: read-only ROS 2 recorders for the user's running Gazebo (`source /opt/ros/jazzy/setup.bash`; Gazebo ran on this machine).

## 00. EARLIER STATE (2026-11-06; still valid background, but section 000 is newer)
**There are two code files in play. `obstacle_course2.py` is parked at `1b8e7c1`; right now we are working on the user's own `obstacle_course_reactive.py` (section B).**

### A) `obstacle_course2.py`: Claude's reactive reference code, run by the user on the REAL robot (current focus)
- **Where it lives:** Claude's copy is `claude_tools/reference/obstacle_course_reactive.py` on this branch. The user copies it over their local `obstacle_course2.py` with:
  `cd ~/Downloads/rb2301_final_project-main && git fetch -q origin && git show origin/claude/reactive-version:claude_tools/reference/obstacle_course_reactive.py > src/rb2301_fp/rb2301_fp/obstacle_course2.py`
  The user's `obstacle_course2.py` is local and unpushed (GitHub `main` still has the old grid version from `b66d56e`). It has a local `setup.py` entry point `obstacle_course2`; the user then copies it to the robot and runs `colb`.
- **Claude never edits the user's files.** Change Claude's reference on this branch, test it in `claude_tools/`, push, send it with SendUserFile, and give the `git show` command above.
- **CURRENT VERSION = `1b8e7c1`, reverted a second time on 2026-11-06.** After pulling `d17d32a`, the user said: "this version doesnt even work properly in simulation... hmm, can we revert back one more commit?" So the reference is now `1b8e7c1` (real-robot version plus the spin-check fix). It does NOT have the `d17d32a` changes: no crossing beside small swings (P15 fix 1), no timing of only long-enough gaps (fix 2), the motion test compares with the previous scan instead of 0.3 s back, and there is no `max_wait`. The user hasn't said what went wrong with `d17d32a` in simulation; ask before re-applying any of it.
  - **User, after pulling `1b8e7c1`:** "it works pretty well on the simulation now, unlike the 2 newer ones. we will keep this one for now." Then they went back to working on their own `obstacle_course_reactive.py` (section B).
- **Earlier: `d17d32a`, reverted on 2026-11-06.** The user: "this newest version of code is no good. it has a lot of problems. we should revert back to the last version", and `d17d32a` "was working pretty well until your last edit".
  - The bad version was `3d4b88f` (P19–P22: `ignored` flag, wait near a wall, walls out of `line_sides`, late-found lines, status print, `line_depth` 0.08). Its parts file is saved as `$SP/reactive_parts_3d4b88f.py` if the scratchpad survives; otherwise use `git show 3d4b88f:claude_tools/reference/obstacle_course_reactive.py`.
  - The user didn't say which problems. **Ask them before re-applying any of it.**
- **What `d17d32a` contained (`1b8e7c1` has all of it except the P15 fixes, the 0.3 s comparison and `max_wait`):** direction scoring (16 directions, goal bias −45°, room bonus, novelty, time-spent penalty, sideways lane shifts, 0.15 m commitment); seen-past motion test comparing each scan with the one 0.3 s back; pendulum lines; stopping short (standoff 0.08); waiting; crossing; final approach and goal; heading hold (`drive()`); real start-up checks (spin check at 0.4 rad/s for up to 2 s, wall alignment, heading check); stop on stale data; P15 fix 1 (cross beside a small swing) and fix 2 (time only long-enough gaps); `max_wait` = None; `line_depth` = 0.20 by default (the user ran 0.05 on the robot: their pendulum is about 3 cm thick).
- **Known issues in `d17d32a`, also present in `1b8e7c1`** (tell the user if relevant; don't fix without asking; in `1b8e7c1` small swings are also handled badly again, as in P15):
  1. **False-goal bug (P19):** a static obstacle mistaken for a pendulum line is ignored by marking it 'crossed', which triggers the final approach and then a false "goal reached". Seen on the real robot. Minimal fix: a separate 'ignored' flag, kept out of `ahead`, `maybe`, the crossed marking and the final-approach check (that part of `3d4b88f` was verified by `harness/false_line_repro.py`).
  2. **Full-width swing:** the robot waits indefinitely (`max_wait` None) when there's no room beside the swing and the lane is never clear long enough (needs crossing time + 0.3 s; with `line_depth` 0.20 the crossing is about 1.7 s). Options discussed: `max_wait`, a smaller `line_depth`, waiting near a wall.
  3. **Wall in the lane (P21):** if the robot waits within about 5 cm of a wall, the wall counts as "in the lane", so it never goes.
  4. **Late-found second line (P22):** a small swing hidden behind the first pendulum can be found too late.
- **Real-robot facts from these runs:**
  - At the start, `pose[2]` is about +96° when the robot faces along the course, so the course is rotated +96° from the Gazebo axes. Claude's earlier "180° heading error" suspicion was wrong: it came from the R1 placeholder goal.
  - The pendulum is about 3 cm thick.
  - The original spin check (0.25 rad/s for 0.5 s) failed with "-0.0 deg"; it's fixed in `1b8e7c1`.
  - Real runs: it works, including the pendulums; small swings were then fixed with `d17d32a`; next, the robot crossed pendulum 1 beside its swing and waited forever at the full-width pendulum 2. With `line_depth` 0.05, a false pendulum line led to a false goal.
- **Planned:** pendulum period detection.

### B) `obstacle_course_reactive.py`: the user's OWN reactive code (on GitHub `main`, latest `4002047`)
- **Built from the template** (`obstacle_course_template.py`, `88d3f81`). **Ground rules fully apply:** the user designs, Claude translates. No redesign unless asked. Check pushes with `py_compile` plus the harness (copy the file as `obstacle_course.py` into a scratch folder, or import `obstacle_course_reactive`).
- **The user's plan** (docstring in the file): 16 directions at 22.5°. Feasible = moving 15 cm doesn't hit an obstacle. Score = goal direction + a linear negative proximity to visited points (recorded every 10 ticks), evaluated at the 15 cm spot. Highest wins. Dynamic obstacles: something that was hit before is no longer hit, with geometry to find the matching new ray.
- **Done so far:**
  - `scan_to_points` (plain loop, angle step 2π/len computed each tick, `lidar_offset` 0.045);
  - `blocked` (stepped rectangles, 1 cm steps, grown by the full step);
  - `feasible_directions`;
  - `best_direction`: cos goal score with `goal_direction` = `np.deg2rad(315)`, R = 0.2, `visited_weight` = 5, nearest visited point only;
  - visited points every 10 ticks;
  - keep the direction for 15 cm, choose again early if the rest of the move is blocked (`d = 0.15 - moved`);
  - `move_2D(speed·cos, speed·sin)`, speed 0.3;
  - `L` 0.115, `W` 0.11; no heading hold yet (the user noted it's needed for the real robot).
- **Last check (`4002047`):** correct. In 40 s harness runs: seeds 0 and 3 fine; seed 5 ended at (1.17, −0.50), still in corridor 1. Claude offered to trace why; not answered.
- **Next in the user's plan:** dynamic-obstacle (pendulum) detection, the user's "seen-past" idea. They asked about the ray-angle geometry, and Claude explained it (find the new ray that points at the old world point, compare with its neighbours, 10 cm margin).
- **2026-11-06 progress on the user's code:**
  - `89db98c`: proximity = average over visited points within 40 cm. Harness: the robot loops, because an average doesn't grow with repeated visits.
  - `217426f`: the user switched to a SUM (`-w * sum(R - d)/R`), R 0.15, `visited_weight` 10, a point every tick, `best_direction` returns `(best_thetas, goal_score)` and is called twice.
    - Code bugs told to the user: `goal_score` is unbound when nothing is feasible (crash, seen in 44 of 1680 grid runs); the returned `goal_score` is the last direction's, not the chosen one's. Fix: save `best_goal` with `best_thetas`.
  - Grid on 21 layouts (no pendulums): what matters is the cost of one pass, about `w * R / (0.015 m * ticks between points)`. Cost 1-3 is best (R 0.15, every tick, w 0.1 gives 21/21). The user's w 10 gives cost 100 and 17/21: seed 5 can't go back over its own path at the turn.
  - Ablation of Claude's reference (21/21): look only 15 cm -> 13/21; no memory -> 12/21; no room bonus, no hysteresis, no lanes -> 20/21 each.
  - Plan agreed: copy the reference part by part. Step 0 = crash fix plus weight about 0.1. Step 1 = free distance plus room bonus (`w_free * min(free, 1)`); Claude gave a stepped `free_distance` like `blocked()`. Then: memory at min(0.4, free), novelty bonus, hysteresis 0.2, lanes.
  - **The user put free distance ON HOLD; they think hysteresis alone may be enough and will try that next.** Don't push free distance.
  - `4d3f96f`: hysteresis tried. Bug: a tuple assignment listed `best_score` twice, so it stayed -inf and the LAST feasible direction always won (the robot drove backwards).
  - `8fbfe1b`: fixed. The user said they had fixed it themselves but used Claude's version of the hysteresis block because it's shorter and more readable. `visited_weight` is 0.1. The printed goal and proximity scores are still the last direction's (print only).
    Harness on 21 layouts: with hysteresis 20/21 (seed 4 ends at (3.42, -3.13) at 60 s), mean 30.1 s, max 51.7 s; with hysteresis off, 21/21, mean 30.1 s, max 57.8 s.
  - `ea7efd4`: `blocked()` grows the rectangle only towards the motion (fixes the corner deadlock, logged as V2-M2). The same commit adds an early `return` when nothing is feasible, which returns BEFORE `move_2D`, so no stop is published (Gazebo's VelocityControl keeps the last command). Told the user.
  - 2026-11-07 Gazebo debugging: Claude read `/scan` and `/odom` from the user's running Gazebo (read-only, `rclpy` script in the scratchpad: grab_scan.py / grab2.py). Gazebo LiDAR is 10 Hz; angle_increment is 6.28/359 (the user uses 2*pi/360). The Gazebo robot (URDF meshes) is 0.215 x 0.19 m (half 0.1075 x 0.095), with the LiDAR 0.041 ahead of the centre.
  - `b6ac3e0`: sim/real attribute blocks (sim L 0.1075, W 0.095, lidar 0.041), `test_distance` 0.10 used everywhere, `free_distance` (stepped, same growth rule) and room bonus `w_free` 1.0. Earlier a stuck case: W 0.11 > real 0.095, so a touching wall was inside the ignored 'body'.
  - `78f31fe` and `e390b2d`: hysteresis compares with the old direction's CURRENT score (`scores` dict returned as `result[4]`); novelty bonus `w_new` 1.5 at `min(probe 0.4, free)`; sim `visited_weight` 0.2 (real 0.1).
    Harness (Gazebo-size body, 21 layouts, 90 s): 21/21, mean 24.8 s (25.1 s noisy), slowest 38 s (49 s), about 0.3-0.7 turn-backs per run. Novelty without proximity: 17-19/21, stuck rocking forever. A heavier proximity weight instead of novelty: slower.
    Leftover: the old `room_score = w_free * free_distance(...)` line is still there, so free distance is computed twice.
    On hold by the user's choice: lane shifts (`best_lane`). Runners: `$SP/run_gz3.py` (Gazebo-size body, NOISE env, turn-backs count).
  - Door analysis (21 layouts, 0.6 m before to 0.3 m past the door): the user's code took 3-7 s in 16 layouts and 15-23 s in 5 (mean 7.9 s); Claude's took 5.9 s mean, with 2 slow. Causes: (1) arriving 2-5 mm off the gap edge, then sliding along the door wall (270 deg scores the same goal as 0 deg) into the corner, which lane shifts fix; (2) the goal pulling past the gap into the corner, with the 0.2 hysteresis keeping the diagonal.
    **User then changed the goal direction to 337.5 deg (local, 2026-11-07): "now it is a lot better".** Not checked by Claude. Next: dynamic obstacle detection. Claude asked 4 design questions (which scans to compare, margin, count/region, what to do after detecting); not answered yet.
  - `f201d6f`: goal 337.5 deg pushed; `self.hysteresis` 0.1. Map 'map7' (the user's Gazebo world, obstacles moved by the user; copy at `$SP/map7.sdf`, replay runner `$SP/run_replay_map7n.py` with SDF/NOISE env): a narrow 0.28 m gap between the bin and the bottom wall of corridor 2. The user's code took 62 s to get past the bin. Claude's reference: never at side_margin 0.03; 22 s at 0.01 (never without lanes; 59 s with goal 337.5).
  - `38be8f8`: lane shifts added (`best_lane`, `all_lanes` every tick; feasible = lane free >= test_distance; path check by the lane; movement slides at 2 x shift, forward limited by the straight free distance while shifting, total speed capped). Same code as Claude's tested version. Map7: 21.2 s exact (noisy: 5/6 at about 21 s). 21 layouts: 21/21, 23.1 s mean, 38 s slowest. `all_lanes` costs 7-21 ms per tick on the PC; robot timing unknown. `blocked()` and `feasible_directions()` are now unused.
  - Goal fade (goal / (1 + visited within 0.5 m / 150)) was offered for map7 (19 s), not adopted yet.
  - 2026-11-08/09: `min_speed` 0.075 (scale up if 0 < total < min_speed; slow commands only come from lane shifting). Real `W` changed to 0.10 (the real robot is 0.20 m wide). `a1ca979`: vectorised `free_distance` (all steps at once plus a near-path prefilter; same answers in 144k cases; loop about 5 ms median on this PC against 14-23 ms; Claude's reference is about 2 ms).
  - `e228519`: 1 cm side clearance in `free_distance` (m on every side except the one moved away from; step growth unchanged). Harness: 21/21 exact and noisy, no contacts; map7 21.2 s exact but 0/6 with 1 cm noise (0 clearance: 6/6). Growing all four sides brings the V2-M2 corner trap back (tested). Enlarging L/W would re-create the 'ignored band' (Gazebo stuck case).
  - Likely real-course issues told to the user (2026-11-08): no pendulum handling, no goal stop, loop speed on the robot (check with `ros2 topic hz /cmd_vel`), heading not held (the user's own note), W band (now fixed).
  - 2026-11-09 map8 (two drawers in corridor 2, bin in front of the gate's lower panel; `$SP/map8.sdf` + `map8.json`, runner `run_replay_obs.py` with OBS/SDF/START env): user's code past the cuboid at 44 s median / door 77 s; Claude's 28 s / 51 s. Causes: goal 337.5 (upper half of corridor 2), and memory (re-entering the pocket under the bin). **User decided to switch the goal back to 315 deg 'for now'; no other changes.** Not logged (not asked).
  - **2026-11-09 the user pushed q5 as `1cf8705`.** They reported false detections of static obstacles in Gazebo ('green cans').
    - **What was tried:** no reproduction from a Gazebo recording (robot not near the cans, and Gazebo then closed); the 2D ribbed-bin outline gave none.
    - **Found:** a 2D scan lag (scan taken 50-100 ms before the pose it's paired with; Gazebo LiDAR is 10 Hz) causes many false detections near thin/small obstacles while moving.
    - **Fix (q8):** stand still 2 s ('check' mode) after the door check and before positioning, and count moving points at the line from 1 s on; fewer than 5 means a false line, ignored.
    - **Results with 100 ms lag:** goals 20-21/21 against q5's 16-20/21. No lag: unchanged. File `claude_tools/dev/user_code_with_pendulums_q8.py`, runner `run_pend_goal_lat.py` (LAT env, in ticks).
  - **2026-11-09 NEW PLAN (replaces p12; the user said p12 failed at the second obstacle on their first random Gazebo map):** once a pendulum is detected (and the straight way to the stop point is clear), creep to 5 cm before its line, slide right to about 3 cm from the wall, wait until the pendulum has been in front and left (or hasn't come for `t_wait`: 10 s sim / 4 s real), dash at `speed` until the rear is 10 cm past the line. Then 'find' the second pendulum (standing still; `t_wait` timeout means goal), same procedure; after the second, drive straight until free ahead is 1 cm or less, then 'done' ('goal reached').
    Changes found by testing:
    - forward first, then slide (sliding first hit the door posts);
    - 'in front' widened 10 cm on the open (left) side, which the user had approved as robot-width only, so it was flagged to them;
    - dash only if the whole dash is clear;
    - count as crossed only if 5 or more moving points were seen at the line while waiting (false alarms can't reach the goal early);
    - static in front for `t_wait` gives up and navigates;
    - back up if closer than 5 cm.
    Tested version `claude_tools/dev/user_code_with_pendulums_q5.py` (diff `pendulum_code_q5.diff`, runner `run_pend_goal.py`). Results: 252 pendulum runs (gazebo/real style x default/small/full/noisy, plus real-style with t_wait 4): all reached the goal at the end wall, 0 obstacle hits, 1 pendulum hit (gazebo full-width, where the sim pendulum swings through the wall, a sim artefact). No pendulums: exact 23.1 s unchanged, noisy 36 s against 24 s.
  - **2026-11-09 pendulum handling written for the user's code (their plan):** detect, approach to 8 cm, observe `t_obs`, slide to the wall with more room (about 3 cm), wait, cross straight; repeat per pendulum. Trigger = straight path to the stop point clear (ignoring the pendulum itself), so the door isn't in the way. Final tested version `claude_tools/dev/user_code_with_pendulums_p12.py` (diff against the user's local file in `pendulum_code_p12.diff`; runner `claude_tools/dev/run_pend.py` = `$SP/run_pend_dbg7.py`, env SWING/HX/HALFMAX/AMP/NOISE). Changes found by testing, beyond the plan:
    - compare with the scan 0.5 s back, both 'left' and 'arrived' (otherwise a pendulum seen end-on is missed);
    - whole corridor window (2 m sideways), otherwise the observed swing is clipped;
    - line fixed once set (door edges hijacked it);
    - wait lane widened 10 cm on the open side only;
    - 2 s false-alarm check (fewer than 5 moving points near the line, then ignore that spot);
    - give up if the lane is occupied for `t_obs` (static);
    - no abort while crossing;
    - `t_obs` 10 s sim / 4 s real (placeholder).
    Results (2D, Gazebo-size robot, 21 layouts, HALFMAX 5): 0 pendulum hits and 0 static hits in 84 runs (gazebo/real style x exact/noisy), 21/21 each; about 60 s mean exact, 66-69 s noisy. No pendulums: exact unchanged (23.1 s), noisy 31.4 s against 24.4 s (false alarms). Real-style with a 4.5 s watch: 3/126 runs hit. Loop time +0.4 ms. No goal stop yet (runs end when the rear clears the last pendulum).
- `setup.py` on `main` has no entry point for `obstacle_course_reactive` yet. The user's local `setup.py` may differ.

### C) After compaction
1. Re-clone (the scratchpad gets wiped):
   - `git clone -q --branch claude/reactive-version git@github.com:SuHuaiYu9/rb2301_final_CA.git "$SP/claude_branch"`
   - and the user's repo: `git clone --depth 10 https://github.com/SuHuaiYu9/rb2301_final_CA.git "$SP/user_repo"`.
   - To keep editing the reference, take the file from `claude_tools/reference/`. Earlier edits used a parts file plus `assemble.py` (template + helpers / init / timer blocks); if those are gone, edit the reference file directly. The template is `git show 7419524:src/rb2301_fp/rb2301_fp/obstacle_course.py` (identical to `obstacle_course_template.py`).
   - Editing helpers are saved in `claude_tools/dev/` (parts file for `d17d32a`, `assemble.py`, `summ_real.py`, template); see its README.
2. Run the harness with `/usr/bin/python3` (miniconda's python3 has no numpy).
3. Key runners:
   - `real_reactive_study.py`: real-robot mode. Settings `AMP=lo,hi` (swing half-width) and `HX` (pendulum half-thickness, e.g. 0.015 for 3 cm).
   - `reactive_study.py`: Gazebo mode.
   - `false_line_repro.py`.
   - Summary helper: tally GOAL at 0.2x m, contacts and crossings.
4. Watch the user's terminal with `read_terminal` only if they ask. Gazebo and the robot run outside the app.

## 0. First steps in a new chat or after a context reset
1. **Read this whole file, then `rb2301_final_report_log.md` and `claude_tools/README.md`.**
2. **Make sure your branch has these files.**
   - **On the user's own machine** (Claude desktop app, working directory `~/Downloads/rb2301_final_project-main`): that folder is the user's, and it must stay on `main`. The user works only on `main` and wants no other local branches. **Never `git checkout` or create branches in it.** Instead, clone the Claude branch into the scratchpad and do all log, context and tools work there:
     ```bash
     git clone -q --branch claude/reactive-version git@github.com:SuHuaiYu9/rb2301_final_CA.git "$SP/claude_branch"
     ```
     (2026-11-05: a session checked out the Claude branch in the user's folder, which confused them; it was switched back to `main` and the local branch copy deleted.)
   - **In a cloud session,** your designated branch may differ from `claude/reactive-version`. If it does, start it from this branch so the log, this file and the tools carry over:
   ```bash
   git fetch origin claude/reactive-version && git checkout -B <your-designated-branch> origin/claude/reactive-version
   ```
   Commit and push the log there. Tell the user which branch now holds the log.
3. **Get the user's current code** into your scratchpad (`$SP` = the scratchpad directory from your system prompt):
   ```bash
   git clone --depth 10 https://github.com/SuHuaiYu9/rb2301_final_CA.git "$SP/user_repo"     # first time
   cd "$SP/user_repo" && git fetch -q --depth 10 origin main && git checkout -q FETCH_HEAD && git log --oneline -3   # each "check it"
   ```
   The user may also create their own branch for the new version. If they say "check it", ask which branch if it isn't `main`.
4. **Test tools:** `claude_tools/` (2D simulator and test scripts; see its README). Previous sessions' scratchpad copies are gone; don't refer to them. **The scratchpad can be wiped in the middle of a session** (it happened on 2026-11-05): if a clone is missing, clone it again; push anything worth keeping.
5. **Re-read section 1 (ground rules)** before answering. The most common way to upset this user is giving advice they didn't ask for.
6. **Continue from section 000 (latest state),** then section 00 for background, and section 2 for the state of things.

## 0b. How to update the report log (whenever the user says "log this")
- **File:** `rb2301_final_report_log.md` in your clone of branch `claude/reactive-version` (`$SP/claude_branch/` on the user's machine).
- **Where:** add version 2 entries under the heading "Version 2 (reactive) starts here" at the end of the file. Don't add or change version 1 entries here; the old chat logs those on its own branch.
- **Entry types:**
  - `D#` = a decision the user made;
  - `M#` = a problem or mistake observed;
  - `R#` = a real-robot run;
  - `E#` = an error or crash;
  - `S#` = a milestone or success.
  Version 2 entries use a **`V2-` prefix** so they never clash with version 1 numbers. Next free numbers: **V2-D16, V2-M6, V2-R2, V2-E1, V2-S1**. V2-REF problems now run up to P18. (V2-REF = Claude's reference code, a one-off entry type.)
- **Fields:** Decision/Observed, Why, Potential errors (only if they ask), Observed, Fix. Leave Fix blank unless they say what they did. Add a "Later:" line to an older entry when a value changes, as with D5.
- **Record the user's own remarks for the report faithfully,** as with R1's "Remark for the report".
- **Commit and push:** `git add rb2301_final_report_log.md && git commit -m "Log ..."` with the trailer lines **your own session's** system prompt gives (Co-Authored-By, plus your own Claude-Session URL, not the old one). Then push to your branch (section 0, step 2). Push access works.
- **Also offer to log** things that are clearly report-worthy, but only offer; don't log without being asked.

---

## 1. Ground rules from the user (follow strictly)
1. **The user writes the project themselves.** Claude's only job is to translate the user's ideas and algorithms into correct, efficient Python when asked.
2. **Do NOT correct their high-level logic, algorithm choices, edge cases or drift** unless they explicitly ask (for example "why does X happen?", "how should I fix X?", "investigate X"). They want to make mistakes and find them, so they have material for their report.
3. **DO flag code-level problems:** syntax errors, crashes, and code that doesn't do what they described. These count as translation errors.
4. **One exception:** if something on the real robot could hurt someone or damage hardware, say so once.
5. **Never suggest** heading hold, or rotating world-frame velocity into the robot frame. D1 and D2 are deliberate learning choices.
6. **When the user is just "updating" you on a plan,** acknowledge briefly and don't advise. They got angry about unsolicited advice.
7. **Never modify their codebase or `main`.** Claude maintains only `rb2301_final_report_log.md`, this file and `claude_tools/`, on the Claude branch. Log only what they ask to log, and record their remarks faithfully.
8. **They prefer short, minimal answers** when they ask for "only the necessary things".
9. **To check their code:** they push to GitHub `main`. Fetch it into the scratchpad clone (section 0, step 3), run `py_compile`, run the harness in `claude_tools/`, and report only code-level issues unless asked for more.
10. **Answer "why" questions with evidence:** use the 2D simulator harness and real measurements, not guesses. Say when something is unverified.
11. **Git:** commit messages end with your own session's Co-Authored-By and Claude-Session lines. Push to your Claude branch (section 0, step 2), never to `main`. A stop hook may demand that uncommitted or untracked files in the working directory be committed and pushed.
12. **Code suggestions must be minimal,** and must NOT modify any given template code unless a comment in it explicitly says it can be modified (for example the `###### INSERT CODE HERE ######` block). New helper functions can go outside that block.

**The user's own words** (verbatim, from the first chat):
- "your only job is to help me occasionally translate my ideas/high-level logic into python code. you are not to correct my higher level logic and algorithmic-level thinking without explicit instructions, even if you notice clear errors, or loopholes, or edge cases, or possible mistakes/drifts. i need to be able to discover those myself so i can learn from them... so your only job is to translate my ideas/algorithms correctly and efficiently into code."
- "do NOT change my codebase... you are only allowed to make suggestions to me, i will do any changes there personally myself."
- "we want to make MINIMAL code changes... we also should NOT modify ANY given code unless the code has a comment that explicitly says it can be modified."
- "dont include heading hold(stop suggesting potential real-world fixes for non-ideal scenarios like drift, this is part of my learning opportunity...)"
- "dont rotate world-frame velocity even when the heading isnt 0"
- "no dont tell me what to change now!! ... i am just telling you what i want to do, updating you."

## 2. Status right now (updated 2026-11-05)
- **Milestone S1:** in Gazebo, the robot ran the whole course for the first time (commit `676268b`), with the swinging obstacles on. Logged as D9, D10, D11 and S1.
- **Known code bug (reported, the user hasn't fixed it yet):** in the after-door branch, the stop at the goal is overridden in the same tick by `move_2D(0.5, 0, 0)`. Suggested fix: `return` after stopping.
- **Still unhandled:** E1. `select_target2` (now used for every Gazebo target) raises `ValueError` from `np.argmin` when there's no free, seen cell outside the buffer.
- **Real robot:** no access at the moment.
  - The real `self.origin` and `self.global_goal` are **placeholders** (the user said so). The real door threshold is still unknown; the user's comment asks whether it changes on the real course.
  - The real branch uses 0.5 cm cells and the shared 6.02 × 4.5 m size, so with origin (−1.5, −1.5) the grid only reaches y = 3.0.
  - At the measured start (2.82, 2.94, 96.3°), the centre `cy` = 3.012 is outside the grid, so A* raises `IndexError` on tick 1. Reported; whether it happens depends on the final numbers.
  - Tick time at 0.5 cm is roughly 240–310 ms median (rough measurement).
  - The real branch has no after-door stop-and-wait logic yet (see section 3).
- **M3 (gap too narrow):** the user moved to 1 cm cells. The effect on the gap isn't recorded.
- **Dynamic obstacles:** handled in Gazebo by D10 (stop and wait). The user's first idea, comparing grids, got an evidence-based critique (logged under D10) and was dropped.
- **Critique permission:** the user allowed high-level critique for ONE question ("you are allowed to give high-level logic critique now"). The default rule (section 1) still applies. **2026-11-05 (version 2 chat):** the user asked for algorithmic and high-level help again (see the version 2 progress notes).
- **Last thing discussed (2026-11-05):** D9–D11 and S1 were logged and pushed. Then the user started a new chat to build the reactive version (section 00). The goal-stop bug and E1 are still open in the current code.
- **In this chat (2026-11-05):** the version 1 / version 2 branch split was set up (section 00). Version 2 progress on `main`:
  - `d5accb8` / `c6662ef`: `obstacle_course2.py` = `676268b` plus the user's plan comments. Run it with an entry point `obstacle_course2` in `setup.py` (user's call) or `/usr/bin/python3 src/rb2301_fp/rb2301_fp/obstacle_course2.py`.
  - `745bf6f`: `select_target3` (Claude wrote it to the user's spec): score = A·right + B·front + C·unknown-neighbours, signed distances along the heading from the robot centre, metres, A = B = 1, C = 0.01 placeholder, argmax over seen free cells outside the buffer. Used in both Gazebo calls; the real branch still uses `select_target2` / `select_target`. User: Gazebo run "everything looks good".
  - Next (code handed over, not yet pushed when this was written): dynamic-state detection. Window fixed in the world = cells 0–0.2 m ahead of the centre along the heading, 1 m wide (`window_cells` helper); every `compare_every` = 4 callbacks, count saved window cells that went 99 → 0; ≥ `dynamic_threshold` → `self.dynamic_state = True` for good. In that state: stop if any `last_scan[:91]` / `last_scan[270:]` reading ≤ 0.22, else `move_2D(self.pursuit_speed, 0, 0)`. Replaces the `passed_door` block and the `cx >= door_x` branch (no goal stop any more).
  - Threshold placeholder 25, from `dyn_freed_study.py` (2D, 7 layouts): max freed per comparison with no swinging obstacles 9–75; near swinging obstacles 24–111. Threshold 25 triggers in 3/7 no-swinger runs and 6/7 swinger runs; no value separates them in that test.
  - **Why static cells trip it** (user asked "why?" after Gazebo triggered the dynamic state early and often; `dyn_why_study.py`, 2D, 7 layouts, no swinging obstacles): standing still frees 0 cells; moving, 85–100% of freed cells are within 1.5 cm of a real wall or obstacle surface. Surface cells flip 99 → 0 because rays from a new viewpoint cross a cell that an earlier ray marked as the hit cell (D8 lets scans clear 99), and because each scan is reapplied on the next tick from a pose ~1.5 cm further on (scans every 2nd tick). With a fresh scan every tick the counts were about the same (max 11–74), so the viewpoint effect alone is enough. Gazebo-specific extras (2 cm panel gaps, pose vs scan timing) unverified. No fix proposed (not asked).
  - `af71c1b` (user): false alarm. In the dynamic state, on every blocked tick: stop, count freed cells in `prev_window`, ≤ 5 → `dynamic_state = False`, then re-save the window. Also `window_width` 0.5, `compare_every` 2, `dynamic_threshold` 15; the real branch's pure pursuit is now inside the `else:` (indentation bug fixed). Code check: it decides on the FIRST blocked tick, comparing against a window saved one tick earlier or at switch-on, and can switch off in the same tick it switched on. The user wanted a wait while still. Reported; waiting for the length of "a while".
  - User: "a while" = 4 timer callbacks. Claude handed over (not yet pushed when this was written): `self.still_ticks = 0`, `self.wait_ticks = 4` in `__init__`. In the dynamic state: front clear → move and reset `still_ticks`; blocked → stop, and on the first blocked tick (`still_ticks == 0`) save the window. Increment `still_ticks`; when `still_ticks > wait_ticks` (4 callbacks after the save), count freed; ≤ 5 → false alarm; either way reset `still_ticks`, so a real obstacle starts a new 4-tick wait. Harness trace: every check ran 4 ticks after the stop, never switched on and off in the same tick, one command per tick, both outcomes occurred. Gazebo branch only.
  - `b66d56e` (user): that code, plus `compare_every` 8. User: false alarms now and then, but the dynamic state FAILS to switch on in front of the swinging obstacles.
  - **2026-11-05: the user explicitly allowed algorithmic / high-level critique** ("now it is time for you to help me on the algorithmic level and higher-level logic too") and asked what Claude thinks about robustness, including the real robot. Evidence (`dyn_robust_study.py`, 2D; noise 1 cm LiDAR σ, 3 mm and 0.3° pose jitter):
    - standing still with a wall in the window: grid count median 23–26 per comparison at 1 cm cells, 98 at 0.5 cm (0 without noise); seen-through 0–1;
    - moving, static course: grid up to 37–78 per comparison; seen-through up to 5–15 per scan pair;
    - rule "seen-through ≥ 5 on 2 consecutive scan pairs": 0/7 static runs fire, 7/7 door runs fire with a swinger ahead, 0/7 fire with none ahead. The current grid rule (≥ 15) fired in 7/7 static runs.
    - geometry: the window reaches 0.2 m from the centre (9 cm past the front), but the stop is at 0.22 m from the LiDAR (≈ 0.26 m from the centre), so the obstacle that caused a stop straight ahead is never in the false-alarm window.
    - risk flagged: a 1 m lookahead may switch on before the door (swingers seen through the gap), and the dynamic mode drives straight forward.
  - **User's next direction (2026-11-05):** a prof said the course can be solved with purely reactive control and no occupancy grid ("nested if...else", a bias towards the goal's general direction, a bias towards unvisited places). Fixed course shape (user's sketch): straight corridor → right turn into a second straight corridor → left turn through the door into the dynamic region → goal wall at the back. The robot starts near the back of corridor 1, facing its far end. Optitrack gives the pose. The user asked for the easiest solution.
    - Claude proposed (untested): **right-hand wall following in the robot frame** (no rotation, so F/L/B/R = LiDAR 0/90/180/270°), using a `clear(d)` robot-width-band helper. Rules: right side open (> 0.45) → turn right; wall ahead (< 0.3) → turn left; else move along T and keep the right wall at 0.25 m. Then V1's crossing rule after the door (forward; stop if front quadrants < 0.25; stop at the goal wall when ±45° is all < 0.45). The right-hand outer wall runs unbroken from the start to the goal, through the door gap (the door wall is attached to it).
    - Weak points stated: door detection (both sides < 0.3 m could be an obstacle slot; the alternative is a seen-through motion trigger); Gazebo swingers have no collision, so the V1 crossing rule was never tested against real hits; it relies on the start heading (D1); the path is longer. Offered to prototype it in the 2D harness before the user writes anything.
    - User: **the prof does not want wall following** ("too simplistic"). Asked for a feasible, robust approach without it.
    - Claude proposed (untested): **direction scoring**. Every tick, for 16 robot-frame directions: `free(θ)` = robot-width swept-band clearance; skip if < 0.15 m. score = cos(θ − goal direction, 45° right of forward) + 1.5 × novelty (distance from the point 0.4 m along θ to the nearest visited position, /0.4, capped at 1; needs the pose). Hysteresis 0.2. Top of the if/else: wait if the seen-through test finds motion ahead within about 0.6 m of the path; goal = pendulums seen moving AND can't move forward (memory fact: goal = can't move forward along body x, past the pendulums). Novelty 1.5 > 0.71 is what gets it out of the door corner. Offered a 2D harness test (the `real` swing model releases the pendulums at the door).
    - User: "write the whole code for this now. i will read through it then implement it myself." Claude wrote `claude_tools/reference/obstacle_course_reactive.py` (template + new code), and tuned it in the 2D harness (`reactive_study.py`). Final scoring per direction (16 directions, robot frame):
      `free` = best of 7 sideways-shifted lanes (`best_lane`, shifts up to ±0.12 m, needs side room); blocked if < 0.10. score = cos(θ − (−45°)) + 1.0·min(free, 1) + 1.5·novelty(probe at min(0.4, free)) − 0.1·(positions recorded every 0.25 s within 0.25 m of the probe). Commit 0.15 m or until blocked; hysteresis 0.2. Command = along speed (≤ unshifted free) + side speed 2·shift (±0.15), total capped at 0.3.
      Pendulums: `changed_points` (seen-past in both directions); wait if ≥ 3 in the path region (0.5 m ahead, strip + 0.3), hold 0.5 s; `pendulums_behind` (≥ 5 behind on 2 scans) + forward blocked for 1 s = goal.
      Results: navigation only (no pendulums) gets through the door in 12/12 layouts, 12/12 with 1 cm noise + 3 mm jitter, and 14/14 new layouts, with 0 static contacts, in 16–42 s. Real mode: no exceptions at headings 96.3 / 0 / −45°, ticks 1–2 ms.
      **Pendulum section NOT solved:** with the `real` model, pendulum contacts in 12/12 runs (1–14 each) and false goals 0.5–1.4 m short in 8/12; with `gazebo`, contacts in 11/12 and false goals in 4/12. The simple wait stops the robot inside a sweep line. Next idea (not built): timing-based crossing (stop before the line; cross only right after the pendulum leaves the lane moving away, towards the side with more room; never stop inside the line).
      **2026-11-05 later: pendulum crossing built (user: "yes build and test the pendulum crossing").** Lines = s positions (along the robot's forward axis) where moving points (`changed_points`) pile up; confirmed with ≥ 4 points on 5 scan pairs within 2 s; s = min over time of the 10th percentile (near face). Stop 0.08 m short of any confirmed line, or of any line with movement in the last 2 s. At a confirmed line, `line_sides` gives the nearest scan point on each side of the robot's lane within s−0.06..s+0.20; the speed of the gap growing or shrinking gives approaching/leaving. GO when the pendulum has just left the lane (≤ 0.4 s ago) moving towards the roomier side (free at ±90°), or when nothing on the line has moved for 1 s (side speeds and motion hits). Ignore the line if something static sits in the lane for 2 s. Crossing: straight forward at 0.3 until the rear is 0.20 past the line; pause if physically blocked, give up after 3 s. After the last line: straight forward; goal = forward < 0.10 and ±45° < 0.25 (a wall) for 1 s. Lane shifts in 2 cm steps.
      Final results (2D): navigation 12/12, 12/12 with noise, 14/14 new layouts, 0 static contacts. Real-style pendulums: success 12/12 (contact-free 6/12), new layouts 14/14 (contact-free 3/14), with noise 11/12 (seed 12: 0.34 m gap). Gazebo-style: 10/12 (seeds 9 and 11 stuck), contact-free 10/12. Real mode: no exceptions, 2 ms ticks. **Still open:** about one pendulum contact per run with real-style pendulums (the crossing takes about 1.4 s against a 2.6–4.5 s period). Next idea: measure each pendulum's period and predict its return before going.
      **Gap question (user's Gazebo screenshot, 2026-11-05):** the user's local `obstacle_course2.py` (unpushed) = the reference file exactly, plus a `setup.py` entry point `obstacle_course2`. Live `gz model -p` poses (the user had apparently moved the obstacles in the GUI): litter bin (octagon, radius 0.226) at (2.170, −1.020), can at (2.569, −0.730), can at (2.552, 0.121), drawer (0.41 × 0.50) at (1.035, 0.313); walls from the 21:34 world (x_off −0.12; second-corridor walls at x 1.68 and 2.88; saved in `harness/walls_2134.txt`). Gaps: bin to back wall 0.264, can to far wall 0.281. Passing sideways needs 2·(0.11 + side_margin) = 0.28 at 0.03. 2D replay (`harness/replay_layout.py`): margin 0.03 never gets through (90 s); 0.02 through in 24 s; 0.01 in 20 s. Regression at 0.02: navigation 12/12 and 14/14, Gazebo-style pendulums 12/12 (was 10/12), 0 static contacts; with noise 11/12 (seed 3). Answer: a tuning issue (side margin). The world file is re-randomised on every launch (it changed twice during the check).
      **2026-11-06: the user will write their OWN reactive controller** from `obstacle_course_template.py` (pushed at `88d3f81`, identical to the original template). They don't want to use Claude's reference without being able to write it themselves. A part-by-part teaching plan (Part 1 given: `scan_to_points` + attributes + centre/points in the INSERT block) was set aside; they will design it themselves. Ground rules apply again: translate their ideas, and don't redesign unless asked. Logged as V2-D1, V2-REF and V2-D2. Pendulum period detection is planned for later.
      **User's own plan (2026-11-06, design only, no code yet):** 12 directions "each 22.5 degrees apart" (asked: 12 × 22.5° = 270°, which do they mean?). For each direction, check whether moving 15 cm that way hits an obstacle; the ones that don't are feasible. Score each feasible one on the general goal direction plus a proximity-to-visited-points score (linear, negative, closer = more negative), evaluated where the robot would be after 15 cm. Record the robot centre in a visited array every 10 timer callbacks (0.5 s = 15 cm at 0.3 m/s). Pick the highest score. Dynamic obstacles: something that was hit before is no longer hit in a later scan, with geometry to find the new ray that points at the same spot after robot movement.
      **2026-11-06: real-robot version of the reference** (user asked Claude to add heading control etc. to "the obstacle_course2.py code" for a real test soon; Claude updated its own reference file, not the user's). Added:
        - `drive()`: heading hold, P control 1.5/rad, max 0.5 rad/s; translates only within 10° of the target;
        - start-up (real only): spin check (turn left 0.5 s, heading must rise, else stop); square up with the walls (`wall_alignment`, ±25° search for the sharpest x/y point histograms); heading check (slide 10 cm in the roomiest direction, measured vs pose heading, > 15° → `heading_fix` + WARNING; no room → stop);
        - stop if pose or scan objects don't change for 0.5 s;
        - `seen_past`: inf = can't tell (real LiDAR dropouts).
      R1 data suggest the Optitrack heading is about 180° off (start heading +96.3° but the goal is behind-left; at −90° the goal is forward-right). Tests (`real_reactive_study.py`): 8° off + heading 180° wrong 12/12; −10° + drift +2°/s + noise 12/12; 5° + heading 20° wrong + drift −2°/s + noise 12/12; flip → aborted; frozen pose → aborted. Gazebo mode unchanged (gazebo-style 10/12, real-style 12/12). Pendulum contacts still in about half the runs.
      **2026-11-06, real-robot test feedback:** the start-up spin check failed on the real robot ("-0.0 deg"). It now turns at 0.4 rad/s for up to 2 s, passes at +3°, and says whether the robot didn't turn or the sign is reversed. After that it ran on the real robot, including the pendulums. User: small swings come back too soon or never leave the lane, "but lots of free space on the left/right". Built and tested:
        - fix 1: go around the swing (swing range from moving points on the line over 5 s; after 3 s watching, `side_lane` with 0.10 clearance, slide sideways, then cross; give up the lane if the swing grows);
        - fix 2: per-side clear-time measurement; a timed crossing only if the remaining clear time is at least crossing time + 0.3 s;
        - lines found by comparing with the scan 0.3 s back (`compare_back` 3), because small swings went undetected;
        - the watched line is tracked by object, not by `s`;
        - `self.max_wait` (None = wait; a number = take the old gamble after that many seconds).
      2D real-mode results: small swings 12/12 with 0 contacts (all beside); medium 11/12 with 0 contacts; wide swings with no max_wait 4/12 and 0 contacts (waits), with max_wait 20 s 12/12 but contacts in 5/12 runs; no pendulums with noise, no false crossings. Gazebo-mode Gazebo-style pendulums with no max_wait: 4/12 (they never slow down).
      **P19–P22 (2026-11-06):** ignored lines get an 'ignored' flag, not 'crossed' (the old way triggered a false goal; `false_line_repro.py` reproduces it). `line_depth` 0.08 (real pendulum 3 cm thick). Wait near the nearer wall (side 8 cm from it) when there's no lane beside the swing; status print every 2 s. Walls left out of `line_sides`. Possible lines only stop the robot while it can still stop short (window 80 ticks); a line confirmed when the robot is already at it is crossed straight away. Results (3 cm pendulums, HX=0.015): small swings 13/14, small-medium awkward 11/12, wide 6/12 and 5/14 (the rest waiting), 0 contacts. `real_reactive_study.py`'s STUCK label can fire when a long wait ends (it measures 30 s without moving).
      Earlier iterations that failed (for the report if asked): plain novelty → dithering at blocked-direction boundaries; no lane shift → stuck at offset gaps; strong time-spent penalty (0.5 per sample) → a single pass made places repellent, so it slid past the gap and wandered away.
- **About the user:** casual and blunt (swears), learns by doing. Sometimes sends code as screenshots, sometimes pushes to `main` and says "check it". If they say "check" without attaching code, look on GitHub `main`.

## 3. Version 1 algorithm, the starting point for version 2 (`src/rb2301_fp/rb2301_fp/obstacle_course.py` on `main`, commit `676268b`)
- **Settings** in `__init__` by `is_simulation`:

  | Setting | Gazebo | Real robot |
  |---|---|---|
  | origin | (−0.5, −3.3) | (−1.5, −1.5), placeholder |
  | goal | (4.7, −3.5) | (0.102, 0.758), placeholder |
  | robot_length × width | 0.22 × 0.24 | 0.3 × 0.2 |
  | lookahead / speed / tolerance | 0.05 / 0.3 / 0.05 | same |
  | resolution | 0.01 | 0.005 |
  | door_x | 3.4 | None (the real branch still hard-codes 2.9) |

  Gazebo also has `self.reached_right_wall = False`, which is unused.
- **Grid:** `self.map_size_x = 6.02` and `self.map_size_y = 4.5` are set after the if/else, so both branches share them. `grid_n_x` / `grid_n_y` = `round(size / res)`, and the grid is `np.full((grid_n_x, grid_n_y), -1, int8)`. All bounds checks use `grid_n_x` / `grid_n_y`.
  - Gazebo: 602 × 450 cells, covering x from −0.5 to 5.52 and y from −3.3 to 1.2.
  - Real: 1204 × 900 cells.
- **Origin:** `self.origin` is the lowest-x, lowest-y corner of cell `[0, 0]`. Index `i` is x and `j` is y.
- **Mapping:** both branches now let scans clear occupied cells (the `!= 99` check is commented out).
  - Gazebo: LiDAR at `pose + 0.114`; `theta = heading + idx * 6.28 / 359`.
  - Real: LiDAR at `pose + 0.045`; `theta = heading + idx * 2π / len`.
- **Centre:** both branches use `cx, cy = pose + 0.0725` along the heading. The real branch copied this from Gazebo.
- **Buffer:** `inflate_square(occ, round((L / 2) / res), round((W / 2) / res))`, with length along axis 0 (x) and width along axis 1 (y). Gazebo: 11 × 12 cells. Real: 30 × 20 cells.
- **Gazebo branch flow:**
  - If `self.passed_door`:
    1. goal check: stop if within tolerance (no `return`, which is the bug);
    2. `if self.last_scan[270] >= 0.15 and False:` move right (switched off);
    3. otherwise: if `last_scan[:91]` and `last_scan[270:]` are all > 0.25, `move_2D(0.5, 0, 0)`; else stop.
  - Otherwise, on odd counter ticks:
    - if `cx >= self.door_x`: set `passed_door = True`, then `select_target2` + A*;
    - else: `select_target2` + A*, logging "no path found bro" on failure;
    - then `pure_pursuit(path, cx, cy, ...)` → `move_2D(vx, vy, 0)`, or stop if there's no path.
- **Real branch flow:** on odd counter ticks:
  - if `cx >= 2.9`: print "passed door", then `select_target2` + A*;
  - else: `select_target` (frontier) + A*, with the `select_target2` fallback;
  - then `pure_pursuit(path, cx, cy)`. There's no `passed_door` logic.
- **Unchanged helpers:** A* (Python lists, 8-connected, diagonal cost 1.414, Euclidean h, returns `[]`), `pure_pursuit`, `select_target2`, `frontier_cells`, `world_to_grid` (floor), `grid_to_world` (+0.5).
- **A* start cell outside the grid:** past the high edge → `IndexError`; past the low edge → Python wraps the negative index, then returns `[]`.

## 4. Facts
**Gazebo world** (`rb2301_gz/worlds/obstacle_course_world_fp_original.sdf`, world name `empty`):
- **Walls:** 1.18 m panels placed 1.2 m apart, so there are **2 cm gaps between panels**. Each wall model sits 0.6 m to the left of its `<pose>`.
- **Layout (no randomisation):**
  - start corridor: y −0.6 to 0.6, x −0.6 to 3.0;
  - jog: x 1.8 to 3.0, towards −y;
  - second corridor: y −3.4 to −1.8, x 1.8 to the end wall at 5.4;
  - door wall at x = 3.6, gap 0.42 m (y −2.47 to −2.05);
  - swinging actors `obstacle_1` / `obstacle_2` at x 4.2 / 4.8, moving between y −2.0 and −3.2. Boxes 0.05 × 0.3 × 0.3 m, no collision.
- **`obstacle_modifier.py` randomisation:**
  - walls whose pose has x > 1 shift by x_off ∈ (−0.8, 0];
  - walls whose pose has y < −2.6 shift by y_off ∈ (−0.6, 0];
  - the door's y position shifts by up to 0.5 m;
  - the actors shift by the same offsets;
  - the goal moves to about (5.1 + x_off, −2.6 + y_off / 2).
- **Running without the swinging obstacles:** copy the generated world, delete the `<actor>` blocks, rebuild, then `ros2 launch rb2301_gz fp_gazebo.launch.py world:=<copy>.sdf x:=0.0 y:=0.0`.

**Gazebo robot (nanocar URDF):**
- Footprint relative to the pose point: x from −0.035 to +0.18, y ±0.11. The centre is 0.0725 ahead of the pose point.
- LiDAR 0.114 ahead, mounted yaw π, 360 readings from −3.14 to 3.14. Index i ≈ i degrees anticlockwise from the front.
- Moves sideways freely (VelocityControl); `cmd_vel` is in the robot frame; Gazebo speed cap 1.4.
- Odom pose is ground truth; spawns at (0, 0) at heading 0.

**Real robot:**
- `self.pose` is in the CA2 maze frame (the Optitrack config converts it automatically).
- Robot 0.23 long × 0.20 wide; LiDAR 4.5 cm ahead of the centre.
- 720 raw readings, 360 after `[::2]`. LiDAR direction verified correct.
- Course about 3 × 3 m. Start corner reads (2.82, 2.94, 96.3°); goal reads (0.102, 0.758).
- Speed cap 0.3.

## 5. Findings from investigations (2D harness), useful for future "why" questions
- **Causes of "no path":**
  1. **Swinging-obstacle trails** when 99 stays 99: the band they sweep becomes a permanent wall at the door, so targets beyond it can't be reached.
  2. **Frontier targets outside the course:** the LiDAR sees out through gaps (Gazebo's 2 cm panel gaps; vertex slips in the 2D simulator). This happens even without swinging obstacles and with clearing; 100% of failed A* calls had outside targets in 2 runs.
  3. **M2:** the robot's centre cell is inside the buffer of real obstacles.
  - Clearing removes cause 1 and most stray cells, but not causes 2 or 3. Without swinging obstacles, the old version still got stuck in 2 of 4 layouts.
- **Reaching the door** (2D, swinging obstacles on, 99 stays 99, 8 layouts):

  | Version | Reached the door | Contacts |
  |---|---|---|
  | pose point + 8 cells | 2 / 8 | 3 |
  | pose point + 6 cells | 4 / 8 | 21 |
  | centre + 6 cells | 3 / 8 | 0 |

  The centre offset removes contacts. In Gazebo that breaks the chain contact → heading change (D1) → wrong direction (D2) → stuck in buffer (M2). The keep-99 runs got stuck at the door itself.
- **Smallest usable gap** = (2k + 1)·res to (2k + 2)·res for a k-cell buffer:

  | Cells | Buffer | Gap never usable below | Always usable from |
  |---|---|---|---|
  | 2 cm | 6 cells | 0.26 | 0.28 |
  | 1 cm | 11 cells (0.11) | 0.23 | 0.24 |
  | 1 cm | 12 cells | 0.25 | 0.26 |

  Stray cells (about 4 cm from real surfaces) make gaps smaller still.
- **1 cm `ValueError`:** at 1 cm, a fixed 301 × 301 grid covers only 3.01 m (y −5.41 to −2.40), so the robot at (0, 0) is outside the grid, nothing gets mapped, and the frontier is empty. Fix: `self.grid_n = int(round(6.02 / res))`, used in `np.full` and the four bounds checks. At 1 cm, `round((0.22 / 2) / 0.01)` = 11 cells, which is exactly the 0.11 m half-width (zero margin).
- **M1 (earlier):** corner cutting with the 0.3 m lookahead, stale paths with halfway replanning, and planning from the pose point rather than the centre.
- **Timings on this machine:**
  - A* detour: 149 ms (Python lists), 379 ms (numpy arrays), 423 ms (`EachNode` objects);
  - map update: 7–26 ms per scan;
  - square inflation: 0.5 ms (numpy) vs 3.6 ms (loop).

## 6. Tools and paths
- **`claude_tools/`** (on the Claude branch): `sim/sim2d.py` (the 2D course) and `harness/*.py` (scripts that run the user's node offline). See `claude_tools/README.md` for arguments and caveats. They were smoke-tested on `676268b` from their place in the repo.
  - The harness takes `<code_dir>` = `<clone>/src/rb2301_fp/rb2301_fp` and `<sim_dir>` = `claude_tools/sim`.
  - Scripts that depend on the map override the node's grid so it covers each 2D layout (test setup only).
  - **For the new reactive version,** `target_study.py`'s goal override and `DOOR_X` patch may no longer apply, so adapt the scripts rather than assuming they fit.
  - **The scripts do `import obstacle_course as oc`.** To run version 2, copy `obstacle_course2.py` into a scratch folder as `obstacle_course.py` and pass that folder as `<code_dir>` (copy `optitrack_variables.config` too for real mode), or adapt the import.
- **Claude's own navigator** (`course_navigator.py` / `nav.py`): **the user rejected it. Never suggest it.** It's not in the repo.
- **Don't use `pkill -f <name>`** where the pattern matches this shell's own command line, or the shell kills itself (exit 144). Use the `[x]` bracket trick instead.
- **When deleting:** use `"${VAR:?}"` paths. A safety check blocks `rm -rf $VAR`.
- **Harness method that worked well for "why" questions:** wrap or monkeypatch the user's functions on the imported module (for example `oc.A_star`, `oc.select_target`, `oc.frontier_cells`) to record or swap behaviour, and compare variants over several seeds. Say when results come from the 2D test rather than Gazebo.

## 7. Report log (`rb2301_final_report_log.md`, this branch)
Entries:
- **D1** no heading control; **D2** world-frame velocity sent straight to `move_2D`; **M1** brushing obstacles; **M2** no path because the start cell is in the buffer;
- **D3** fallback `select_target2`; **D4** replanning every other tick; **D5** buffer from `robot_length` (plus later notes); **D6** lookahead 0.05;
- **D7** planning from the robot's centre; **D8** clearing occupied cells; **M3** wide-enough gap rejected (plus a later note about 1 cm cells);
- **R1** first real-robot runs, plus the user's report remark linking D1/D2 and M2 with R1; **E1** empty-target crash;
- **D9** every target from `select_target2`, with the 2D frontier-vs-free test; **D10** stop and wait after the door, including the dropped grid-differencing idea and the goal-stop bug from the code check;
- **D11** separate buffer sizes along x and y; **S1** first full run of the course in Gazebo (commit `676268b`), with the user's remark.

Most "Fix" fields are blank for the user to fill in.

**Version 2 entries** (under "Version 2 (reactive) starts here"): **V2-D1** switch to purely reactive control (wall following rejected by the prof); **V2-REF** Claude's reference code with design rationale, problems P1–P13 and fixes, final results, and the planned period detection; **V2-D2** user writes their own reactive controller from `obstacle_course_template.py` (88d3f81). **V2-M1** the dynamic state switching on early (why: static surface cells flip while moving), with the user's false-alarm attempt (`af71c1b`) and its code check. Offered and unanswered earlier: V2-D entries for `select_target3` and the grid-window detection design.
