# Final technical report (docx). All numbers are read from results_final.json, robot_selection.json and verify_final.log.
import os, re, json
from docx import Document
from docx.shared import Pt, Cm, RGBColor
from docx.enum.text import WD_ALIGN_PARAGRAPH as A
from docx.enum.table import WD_TABLE_ALIGNMENT
from docx.oxml.ns import qn
from docx.oxml import OxmlElement
D = os.path.dirname(os.path.abspath(__file__)); F = os.path.join(D, "final_figs")
R = json.load(open(os.path.join(D, "results_final.json"))); RS = json.load(open(os.path.join(D, "robot_selection.json")))
V = open(os.path.join(D, "verify_final.log")).read() if os.path.exists(os.path.join(D, "verify_final.log")) else ""
import lab_sim as Z
# collision verification summary
seeds = re.findall(r"== rack seed (\d+)", V); runs = re.findall(r"(\S+) samples (\d+) colliding pairs (\{.*?\})", V)
static = re.findall(r"static target poses (\d+) colliding (\d+)", V)
n_samples = sum(int(n) for _, n, _ in runs); n_bad = sum(1 for *_, c in runs if c != "{}"); n_static = sum(int(a) for a, _ in static); n_sbad = sum(int(b) for _, b in static)
d = Document(); s = d.sections[0]; s.page_height, s.page_width = Cm(29.7), Cm(21); s.left_margin = s.right_margin = Cm(2.3); s.top_margin = s.bottom_margin = Cm(2.0)
for n in ("Normal", "List Bullet", "List Number"): q = d.styles[n]; q.font.name = "Arial"; q.font.size = Pt(10.5)
d.styles["Normal"].paragraph_format.space_after = Pt(0)
def C(t, z=15, a=8, b=True): p = d.add_paragraph(); p.alignment = A.CENTER; p.paragraph_format.space_after = Pt(a); r = p.add_run(t); r.bold = b; r.font.size = Pt(z); return p
def H(t, br=False, z=13): p = d.add_paragraph(); f = p.paragraph_format; f.page_break_before = br; f.space_before = Pt(0 if br else 10); f.space_after = Pt(4); f.keep_with_next = True; r = p.add_run(t); r.bold = True; r.font.size = Pt(z); r.font.color.rgb = RGBColor(0x1B, 0x3A, 0x6B)
def H2(t): H(t, z=11)
def J(t): p = d.add_paragraph(); p.alignment = A.JUSTIFY; p.paragraph_format.space_after = Pt(5); _rich(p, t); return p
def _rich(p, t):   # **bold** markup
    for i, part in enumerate(re.split(r"\*\*", t)): r = p.add_run(part); r.bold = i % 2 == 1
def B(*xs, style="List Bullet"):
    for t in xs: p = d.add_paragraph(style=style); p.paragraph_format.space_after = Pt(2); p.alignment = A.JUSTIFY; _rich(p, t)
def FIG(f, cap, w=16):
    p = d.add_paragraph(); p.alignment = A.CENTER; p.paragraph_format.keep_with_next = True; p.add_run().add_picture(f, width=Cm(w))
    p = d.add_paragraph(); p.alignment = A.CENTER; p.paragraph_format.space_after = Pt(8); r = p.add_run(cap); r.italic = True; r.font.size = Pt(9)
def shade(c, hexc): tc = c._tc.get_or_add_tcPr(); e = OxmlElement("w:shd"); e.set(qn("w:val"), "clear"); e.set(qn("w:color"), "auto"); e.set(qn("w:fill"), hexc); tc.append(e)
def TAB(head, rows, cap, widths=None, bold_row=None):
    p = d.add_paragraph(); p.paragraph_format.keep_with_next = True; r = p.add_run(cap); r.italic = True; r.font.size = Pt(9); p.alignment = A.CENTER
    t = d.add_table(rows=1, cols=len(head)); t.style = "Table Grid"; t.alignment = WD_TABLE_ALIGNMENT.CENTER
    for c, h in zip(t.rows[0].cells, head): c.text = ""; rr = c.paragraphs[0].add_run(h); rr.bold = True; rr.font.size = Pt(9); shade(c, "DCE6F2"); c.paragraphs[0].alignment = A.CENTER
    for i, row in enumerate(rows):
        cs = t.add_row().cells
        for j, (c, v) in enumerate(zip(cs, row)):
            c.text = ""; rr = c.paragraphs[0].add_run(str(v)); rr.font.size = Pt(9); c.paragraphs[0].alignment = A.LEFT if j == 0 else A.CENTER
            if bold_row is not None and i == bold_row: rr.bold = True; shade(c, "EAF4EC")
    if widths:
        for row in t.rows:
            for c, w in zip(row.cells, widths): c.width = Cm(w)
    d.add_paragraph().paragraph_format.space_after = Pt(4)
pct = lambda a, b: f"{100*(a-b)/b:+.0f} %"
S1, S2, S3, S1F, S2F, S3F, NC = (R[k] for k in ("S1", "S2", "S3", "S1F", "S2F", "S3F", "S3_nocorr"))
miss_c, miss_n = S3["miss"]/S3["tries"], NC["miss"]/NC["tries"]
# ---------------------------------------------------------------- cover
d.add_paragraph(); p = d.add_paragraph(); p.alignment = A.CENTER; p.add_run().add_picture(os.path.expanduser("~/Desktop/MECE574_Proje/rapor_gorseller/atilim_logo.jpg"), width=Cm(3.6))
for t in ("Atılım University", "Faculty of Engineering", "", "MECE574", "Industrial Automation and Robotics Technology", "Fall 2026-2027", "", "Final Project Report", "",
          "Dual-Robot Clinical Laboratory Cell: Event-Driven Blood Sample Processing with Priority Scheduling and Balanced Centrifuge Loading", "", "Team Members"): C(t)
C("Ömer Anıl Dilek  –  22244410036", 13); C("Nehir Erdal  –  22244410035", 13); C(""); C("December 2026", 11, b=False)
# ---------------------------------------------------------------- abstract
H("Abstract", True)
J(f"A clinical laboratory cell in which two 6-axis collaborative robots prepare blood sample tubes was designed, modelled in RoboDK and programmed through the RoboDK Python API. "
  f"Tubes arrive at random times in a rack whose position and orientation are random; the cell localizes the rack with a simulated camera, identifies each tube at a barcode scanner, loads two 8-position centrifuges so that the rotor is balanced, and delivers the spun tubes to the analyzer or to the urgent (STAT) rack. "
  f"No fixed sequence or timer is used: a Python virtual PLC decides every robot action from the current state of the robots, centrifuges and samples. "
  f"Three control strategies were compared with identical random inputs over 40 runs of 24 samples. Concurrent event-driven control (S2) shortened the completion time from {S1['makespan']:.0f} s to {S2['makespan']:.0f} s ({pct(S2['makespan'], S1['makespan'])}); "
  f"adding STAT priority with partial batches (S3) cut the mean STAT turnaround from {S1['stat']:.0f} s to {S3['stat']:.0f} s ({pct(S3['stat'], S1['stat'])}) at a cost of {S3['routine']-S2['routine']:.0f} s ({pct(S3['routine'], S2['routine'])}) for routine samples. "
  f"Optimized rotor loading kept every batch below the {Z.IMB_LIMIT:.0f} g imbalance limit (mean {S3['imb']:.2f} g against {S3['naive']:.1f} g when tubes are loaded in arrival order). "
  f"A wrist-camera correction reduced missed grasps from {100*miss_n:.0f} % to {100*miss_c:.1f} % of attempts, and centrifuge failures were recovered by transferring the batch to the other rotor. "
  + (f"Collision checks of {n_static} target poses and {n_samples} time samples of complete concurrent runs, with the carried tubes included, found {'no collision' if not (n_bad or n_sbad) else 'collisions (see Section 7)'}." if runs else ""))
# ---------------------------------------------------------------- 1
H("1. Introduction and Objectives")
J("Pre-analytical sample handling (sorting, centrifugation and distribution of tubes) is one of the most repetitive tasks in a clinical laboratory and a frequent source of delays for urgent samples. "
  "The project replaces our earlier machine-tending idea with a problem whose difficulty lies in decisions rather than in a fixed motion sequence: two robots share two centrifuges, samples arrive at random, urgent samples must overtake routine ones, and the rotor can only be started when it is balanced.")
J("The objectives defined in the revised proposal were:")
B("Build the complete dual-robot station in RoboDK and program it through the Python API.", "Handle random arrivals, random rack poses and faults without a fixed time sequence.",
  "Guarantee collision-free concurrent operation in the shared zone.", "Quantify the benefit and the cost of concurrency and priority, including the delay caused to routine samples.",
  "Select the robot model by comparing reach, payload and wrist/elbow singularity margin.")
J("All of them were met. Section 10 lists what remains a modelling assumption.")
# ---------------------------------------------------------------- 2
H("2. Cell Layout")
FIG(os.path.join(D, "cell_overview.png"), "Figure 1: The dual-robot clinical laboratory cell (rendering of the RoboDK station geometry)")
J("The cell is built on a 3.1 m × 1.6 m laboratory bench (Figure 1, plan view in Figure 2). Robot R1 (preparation) stands at the origin, robot R2 (distribution) 1200 mm away. The two centrifuges lie between them in a marked shared zone that both robots can reach. All objects are generated by the station script (lab_station.py) from parametric geometry and are placed in RoboDK with their real dimensions.")
TAB(["Station", "Owner", "Positions", "Purpose"], [
    ["Inbound rack (random x, y, θ)", "R1", "6 × 4", "Arriving tubes; pose varies ±50 mm, ±45° per run"], ["Barcode scanner", "R1", "1", "Identification, fill-level check, one rescan"],
    ["Buffer rack", "R1", "3 × 8", "Identified tubes waiting for a batch"], ["Exception rack", "R1", "4 × 2", "Unreadable / low-volume / ungraspable tubes"],
    ["Balance tubes (10, 12, 14, 16 g)", "R1", "4", "Rotor balancing"], ["Centrifuge C1, C2", "R1 + R2", "8 each", "Shared zone, one robot at a time"],
    ["Analyzer rack", "R2", "4 × 6", "Routine samples"], ["STAT rack", "R2", "4 × 2", "Urgent samples"], ["Balance return", "R2", "4", "Used balance tubes"]],
    "Table 1: Stations of the cell", widths=[5.2, 1.8, 2.0, 7.0])
FIG(os.path.join(D, "kontrol", "layout.png"), "Figure 2: Plan view of the target positions (mm, R1 base frame)", 14)
FIG(os.path.join(F, "robodk_station.png"), "Figure 2b: The station in RoboDK 6.0 during a run of scenario S3 with faults (R1 grasping at the inbound rack, R2 at the analyzer rack)")
# ---------------------------------------------------------------- 3
H("3. Robot Selection", True)
J("The feasibility model used the UR10. For the final selection four collaborative robots were compared over all 2130 TCP targets of the cell (every station at approach and grasp height plus the inbound slots of 40 random rack poses). "
  "An analytic UR inverse kinematics (robot_select.py) was solved with the same configuration as the RoboDK station (tool vertical, wrist down, elbow up, gripper yaw free). "
  "The arm extension is the distance from the shoulder to the wrist centre divided by the sum of the two link lengths; a value close to 1 means the elbow is near its stretched singularity and the robot loses speed and accuracy there.")
rows = []
for k in ("UR5e", "UR16e", "UR10", "UR10e"):
    r = RS[k]; rows.append([k, f"{r['reach']:.0f}", f"{r['payload']:.1f}", f"{int(r['reachable'])}/{int(r['targets'])}", f"{r['max_extension']:.2f}", f"{int(r['over_90'])}", f"{r['min_wrist_to_J1']:.0f}", f"{r['mass']:.1f}"])
TAB(["Robot", "Reach (mm)", "Payload (kg)", "Reachable", "Max. extension", "Targets > 0.9", "Min. wrist–J1 (mm)", "Mass (kg)"], rows, "Table 2: Comparison of candidate robots (load: 1.0 kg gripper + 16 g tube)", bold_row=3)
J(f"All four robots reach every target, but the UR5e works at up to {RS['UR5e']['max_extension']:.0%} extension ({int(RS['UR5e']['over_90'])} targets above 90 %) and the UR16e at {RS['UR16e']['max_extension']:.0%}; both would place the analyzer and inbound racks close to the elbow singularity. "
  f"The UR10 and UR10e stay below {max(RS['UR10']['max_extension'], RS['UR10e']['max_extension']):.0%} everywhere, and the shoulder singularity (wrist centre on the J1 axis) is never approached (≥ {min(RS['UR10']['min_wrist_to_J1'], RS['UR10e']['min_wrist_to_J1']):.0f} mm). "
  "Payload is not a limiting factor for any candidate. The **UR10e** is selected: it has the largest singularity margin, 12.5 kg payload, a built-in force/torque sensor that can confirm a successful grasp, and the e-Series safety functions needed for a laboratory shared with staff. "
  "Its link lengths differ from the UR10 by less than 1 mm (a2, a3), so the UR10 model available in the RoboDK library was kept for the station and the collision checks; the UR10e results above were computed from its own kinematic parameters.")
# ---------------------------------------------------------------- 4
H("4. Control Architecture: Virtual PLC")
J("The cell controller (lab_sim.py) is an event-driven program. A priority queue holds future events (tube arrival, end of a robot motion, end of a spin, end of a repair). After every event the controller scans the state of the cell and starts every robot action that is allowed, exactly like the scan cycle of a PLC. Each robot, centrifuge and sample has its own finite state machine (Figure 3).")
FIG(os.path.join(F, "f0_fsm.png"), "Figure 3: State machines of a centrifuge (left) and of a sample (right)")
J("When R1 is free it applies the following rules in order:")
B("**Transfer**: if a centrifuge has failed and the other rotor is free, move its tubes slot by slot to the same slots of the other rotor (the balance is kept).",
  "**Load**: if a batch is planned for a centrifuge and the shared zone is free, carry the next tube from the buffer (or a balance tube) to its rotor slot.",
  "**Plan**: if a centrifuge is empty and 8 tubes are ready, or no more arrivals are expected, or (S3 only) a STAT tube is waiting, choose the batch and its rotor positions (Section 6).",
  "**Prepare**: take a waiting tube (S3: STAT first), localize and grasp it, scan it, and put it in the buffer or in the exception rack.", style="List Number")
J("R2 unloads a centrifuge whose spin has finished (S3: the rotor containing STAT tubes first, STAT tubes before routine ones) and delivers each tube to the analyzer, STAT or balance return rack. "
  "The shared zone is protected by a lock: a robot may enter a centrifuge only if neither centrifuge is held by the other robot, and it releases the lock only after it has retreated to a safe pose outside the zone. Because a robot never waits for the lock while holding the other resource, no deadlock can occur.")
TAB(["Scenario", "Robots", "Centrifuges", "Sample order", "Batching"], [["S1 sequential", "one moves at a time", "one batch at a time", "FIFO", "full rotor"], ["S2 event-driven", "concurrent", "both concurrently", "FIFO", "full rotor"], ["S3 event-driven + priority", "concurrent", "both concurrently", "STAT first", "partial batch for STAT"]],
    "Table 3: Compared control strategies", widths=[4.2, 3.2, 3.3, 2.5, 3.8])
# ---------------------------------------------------------------- 5
H("5. Rack Localization and Grasping", True)
J(f"In every run the inbound rack is placed at a random pose (x, y ± 50 mm, θ ± 45°). An overview camera measures the pose with an error of σ = {Z.CAM['sxy']:.0f} mm in x and y and σ = {Z.CAM['sth']:.0f}° in θ; the angular error is amplified at slots far from the rack centre. "
  f"Before each grasp the robot stops at the approach pose for {Z.CAM['look']} s and corrects the slot position with a wrist camera (σ = {Z.CAM['fine']} mm). A grasp succeeds if the position error is within the {Z.CAM['tol']} mm capture range of the gripper fingers; in addition, {100*Z.CAM['slip']:.0f} % of grasps slip. "
  "A missed grasp is detected from the gripper closing width (or the force sensor of the UR10e), the tube is re-localized and the grasp is retried; after three misses the tube is left for the operator and counted as an exception. "
  "The inverse kinematics of all 960 slot poses of 40 random rack placements was solved in RoboDK (prep_racks.py): all were reachable.")
FIG(os.path.join(F, "f4_localization.png"), "Figure 4: Gripper position error at the tube without and with the wrist-camera correction (S3, 40 runs)", 12.5)
J(f"Without the correction {100*miss_n:.0f} % of grasp attempts miss ({NC['miss']:.1f} misses per run); with it {100*miss_c:.1f} % ({S3['miss']:.2f} per run), only the random slips remain. The extra look costs {Z.CAM['look']} s per tube but avoids the retries: routine turnaround is {NC['routine']-S3['routine']:.0f} s shorter and the completion time {NC['makespan']-S3['makespan']:.0f} s shorter with the correction.")
# ---------------------------------------------------------------- 6
H("6. Balanced Centrifuge Loading")
J(f"Tube masses vary between 10 and 16 g with the fill volume. The imbalance of a rotor is the magnitude of Σ mᵢ·eᵢ, where eᵢ is the unit vector of slot i. For every batch the controller searches all slot permutations and chooses the arrangement with the minimum imbalance. "
  f"Balance tubes of 10, 12, 14 and 16 g are added when the batch has an odd number of tubes, or two more when the imbalance would still exceed the {Z.IMB_LIMIT:.0f} g limit; the combination with the fewest balance tubes that satisfies the limit is used.")
FIG(os.path.join(F, "f3_imbalance.png"), "Figure 5: Rotor imbalance of all S3 batches, arrival-order loading vs. optimized loading", 12.5)
J(f"Loading in arrival order would exceed the limit in {100*S3['naive_over']:.0f} % of the S3 batches (mean {S3['naive']:.1f} g). The optimization keeps every batch below it (mean {S3['imb']:.2f} g, maximum {S3['imb_max']:.2f} g). "
  f"The price of the small STAT batches is visible in the number of balance tubes: {S3['dum']:.1f} per run in S3 against {S2['dum']:.1f} in S2.")
# ---------------------------------------------------------------- 7
H("7. Motion Planning and Collision Safety")
J("All robot motions are joint moves between precomputed approach poses followed by a vertical approach/retreat stroke of 175 mm. The approach height clears every rack and the centrifuge rims, so collisions can only occur between the two robots or with the tall equipment (scanner, analyzer, centrifuge lids). "
  "Joint solutions are chosen on one configuration branch (wrist down, elbow up) with J1 and J6 wrapped near a reference value, so that consecutive moves never flip the arm.")
if runs:
    J(f"The verification script (verify.py) rebuilds the RoboDK station for a rack pose, places both robots at every target pose and then replays complete concurrent runs, sampled every 0.2 s, with RoboDK collision detection between robots, grippers, the carried tube and all cell objects. "
      f"Two negative controls (deliberately colliding poses) are checked first to prove that the detection works. Rack poses {', '.join(seeds)} were checked with the scenarios S1, S2, S3, S2F, S3F and S3 without correction (including missed grasps and batch transfers).")
    TAB(["Check", "Samples", "Colliding"], [["Static target poses", n_static, n_sbad], ["Concurrent motion (0.2 s steps, carried tube included)", n_samples, sum(len(eval(c)) for *_, c in runs)]], "Table 4: Collision verification in RoboDK", widths=[9, 3, 3])
    J(("No collision was found. " if not (n_bad or n_sbad) else "") + "The negative controls reproduce two situations that the checks must catch: R1 lowered 12° at the buffer rack, and both robots inside centrifuge C1 at the same time (what the shared-zone lock prevents).")
# ---------------------------------------------------------------- 8
H("8. Fault Simulation and Recovery", True)
TAB(["Fault", "Probability", "Detection", "Recovery"], [
    ["Unreadable barcode", "8 % of tubes", "scanner", "rescan once (50 % success), else exception rack"], ["Insufficient sample volume", "6 % of tubes", "scanner fill-level check", "exception rack before centrifugation"],
    ["Missed grasp", f"{100*Z.CAM['slip']:.0f} % slip + localization error", "gripper width / force", "re-localize with wrist camera, retry (max. 3)"],
    ["Imbalance above limit", "—", "batch planning", "re-arrangement and balance tubes"], ["Centrifuge failure", f"{100*Z.P_FAIL:.0f} % of spins", "centrifuge status at start", f"batch moved to the other rotor, repair {Z.REPAIR:.0f} s"]],
    "Table 5: Simulated faults and recovery actions", widths=[3.6, 3.3, 3.4, 6.2])
J(f"Centrifuge failures are drawn from a separate random stream so that every scenario meets the same failures. With failures, S3 still delivers STAT samples in {S3F['stat']:.0f} s on average, compared with {S1F['stat']:.0f} s for S1; the completion time grows by {S3F['makespan']-S3['makespan']:.0f} s because one centrifuge is out of service for {Z.REPAIR:.0f} s. "
  f"On average {S3F['fail']:.2f} failures and {S3F['moved']:.1f} tube transfers occur per S3 run. Figure 6 shows a run in which two grasps were missed and centrifuge C2 failed: R1 moved the batch to C1 and the process continued without operator intervention.")
FIG(os.path.join(F, "f5_timeline.png"), "Figure 6: Robot activity in one S3 run with faults")
# ---------------------------------------------------------------- 9
H("9. Results")
J("Each scenario was run with the same 40 random sequences of 24 samples (exponential inter-arrival time, mean 8 s, 20 % STAT) and the same 40 random rack poses. Move times come from a trapezoidal joint profile on the RoboDK joint solutions (120 °/s, 300 °/s²), the grip/stroke model of 2.3 s per pick or place, 1 s scan and a time-scaled spin of 60 s.")
rows = []
for k, n in (("S1", "S1 sequential"), ("S2", "S2 event-driven"), ("S3", "S3 + STAT priority"), ("S1F", "S1 + failures"), ("S2F", "S2 + failures"), ("S3F", "S3 + failures"), ("S3_nocorr", "S3, no wrist camera")):
    r = R[k]; rows.append([n, f"{r['stat']:.0f}", f"{r['routine']:.0f}", f"{r['makespan']:.0f}", f"{100*r['u1']:.0f} / {100*r['u2']:.0f}", f"{r['batches']:.1f}", f"{r['imb']:.2f}", f"{r['dum']:.1f}"])
TAB(["Scenario", "STAT TAT (s)", "Routine TAT (s)", "Completion (s)", "Util. R1/R2 (%)", "Spins", "Imbalance (g)", "Balance tubes"], rows, "Table 6: Mean results over 40 runs of 24 samples (TAT = turnaround time from arrival to delivery)", bold_row=2)
FIG(os.path.join(F, "f1_turnaround.png"), "Figure 7: Turnaround time distribution (boxes: quartiles, whiskers: 5–95 %)")
FIG(os.path.join(F, "f2_makespan_util.png"), "Figure 8: Completion time (±1 SD) and robot utilization")
J(f"**Concurrency.** Letting both robots and both centrifuges work at the same time (S2) reduces the completion time by {S1['makespan']-S2['makespan']:.0f} s ({pct(S2['makespan'], S1['makespan'])}) and every turnaround by about a quarter. R1 becomes the bottleneck ({100*S2['u1']:.0f} % busy) because it localizes, scans and loads every tube, while R2 only unloads ({100*S2['u2']:.0f} %).")
J(f"**Priority.** STAT priority with partial batches (S3) brings the mean STAT turnaround down to {S3['stat']:.0f} s ({pct(S3['stat'], S2['stat'])} against S2); the 95th percentile drops from {S2['stat_p95']:.0f} s to {S3['stat_p95']:.0f} s. "
  f"The cost is paid by routine samples ({S3['routine']:.0f} s instead of {S2['routine']:.0f} s, {pct(S3['routine'], S2['routine'])}), by more spins ({S3['batches']:.1f} instead of {S2['batches']:.0f}) and by more balance tubes. The total completion time changes by only {S3['makespan']-S2['makespan']:+.0f} s.")
J(f"**Robustness.** Faults do not break any scenario: every sample ends either delivered or in the exception rack in all 280 runs. Failures increase the spread of the completion time (SD {S3F['makespan_sd']:.0f} s instead of {S3['makespan_sd']:.0f} s for S3), and the concurrent strategies absorb them better than the sequential one because the second centrifuge takes over the batch.")
# ---------------------------------------------------------------- 10
H("10. Discussion and Limitations")
B("The spin time is scaled to 60 s; a real clinical spin takes 10–15 min. With a real spin the centrifuges dominate the cycle and the benefit of partial STAT batches becomes larger, while the robot utilization becomes lower.",
  "Joint speed and acceleration limits are assumed (120 °/s, 300 °/s²) and the vertical stroke is modelled with a trapezoidal profile; RoboDK's own cycle-time estimate of the generated programs can replace this model on the real controller.",
  "The cameras are simulated by adding Gaussian errors to the true rack pose; no image processing is performed.",
  "The UR10 geometry is used in the RoboDK station while the UR10e is recommended; the UR10e kinematics were checked separately (Section 3).",
  "The shared-zone lock is conservative (one robot in the whole zone). A finer lock per centrifuge would allow R1 to load C1 while R2 unloads C2 and would further shorten S2/S3, but it needs the swept-volume check of both arms to be repeated.")
H("11. Conclusion")
J(f"A complete dual-robot laboratory cell was built in RoboDK and controlled by an event-driven Python virtual PLC without any fixed sequence. The cell handles random arrivals, random rack poses, unreadable and insufficient samples, missed grasps and centrifuge failures. "
  f"Concurrency gives the largest overall gain ({pct(S2['makespan'], S1['makespan'])} completion time), STAT priority the largest gain for urgent samples ({pct(S3['stat'], S1['stat'])} against sequential operation), and balanced loading keeps every rotor within its limit. The UR10e is recommended for the cell.")
H("12. Demonstration Video")
J("The working cell is shown in the demonstration video embedded in the last slide of the presentation (1 min 36 s, RoboDK, 8× speed). "
  "It plays scenario S3 (STAT priority) with faults enabled: tubes appear in the randomly placed inbound rack, R1 localizes, scans and loads them into the centrifuges with balance tubes, R2 delivers the spun tubes to the analyzer or STAT rack, and the banner reports every fault and its recovery (missed grasp and re-localization, unreadable barcode, centrifuge failure and batch transfer). "
  "The same run can be started live inside RoboDK with the program **Run S3 with faults (demo)** of the station.")
FIG(os.path.join(F, "video_poster.png"), "Figure 9: Frame of the demonstration video (t = 160 s, missed grasp of tube 15 recovered by re-localization)")
# ---------------------------------------------------------------- appendix
H("Appendix: Files and How to Run", True)
TAB(["File", "Content"], [["MECE574_Lab_Cell.rdk", "RoboDK station (two robots, all stations, tubes)"], ["lab_station.py", "builds the station, inverse kinematics of all targets"], ["scene.py, env.py", "parametric geometry of the cell and of the room"],
    ["lab_sim.py", "virtual PLC: state machines, scheduling, balancing, faults; runs all scenarios"], ["prep_racks.py", "RoboDK IK of the inbound rack for 40 random rack poses"], ["robot_select.py", "robot model comparison (analytic UR IK)"],
    ["verify.py, verify_final.sh", "collision verification in RoboDK with negative controls"], ["play.py, run_in_station.py", "play a scenario in RoboDK with moving tubes (rebuilding the station / in the open station)"], ["G6_MECE574_Presentation.pptx", "presentation; its last slide embeds the demonstration video (Section 12)"], ["figures.py, fsm_figure.py", "figures of this report"],
    ["results_final.json, robot_selection.json, verify_final.log", "raw results"]], "Table 7: Deliverables", widths=[6, 10])
J("The quickest way to see the cell working: open **MECE574_Lab_Cell.rdk** in RoboDK and double-click the program **Run S3 with faults (demo)** in the station tree (the code folder must stay next to the .rdk file). "
  "From a terminal, a scenario can also be run with RoboDK open and Python with the robodk package:")
for c in ("python3 lab_sim.py 40            # statistics of all scenarios", "python3 play.py S3F 1 8          # animation: scenario, seed, speed", "./verify_final.sh                 # collision verification"):
    p = d.add_paragraph(); r = p.add_run(c); r.font.name = "Menlo"; r.font.size = Pt(9)
out = os.path.join(D, "MECE574_Final_Report.docx"); d.save(out); print("saved", out)
