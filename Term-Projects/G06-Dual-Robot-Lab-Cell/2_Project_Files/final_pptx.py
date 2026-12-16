# Final presentation as a PowerPoint file (same content as the online deck). Numbers from results_final.json / robot_selection.json.
import os, json
from pptx import Presentation
from pptx.util import Emu, Pt
from pptx.dml.color import RGBColor
from pptx.enum.text import PP_ALIGN
D = os.path.dirname(os.path.abspath(__file__)); F = os.path.join(D, "final_figs")
R = json.load(open(os.path.join(D, "results_final.json"))); RS = json.load(open(os.path.join(D, "robot_selection.json")))
INK, PAPER, PAPER2, BLUE, ORANGE, MUTED, WHITE = (RGBColor.from_string(h) for h in ("14213D", "F7F8F5", "EAEFF5", "2F6DB5", "C2611A", "4A5568", "FFFFFF"))
P = Presentation(); P.slide_width, P.slide_height = Emu(12192000), Emu(6858000); BL = P.slide_layouts[6]
px = lambda v: Emu(int(v*6350))    # 1920 px canvas -> 12192000 EMU
def bg(s, c): f = s.background.fill; f.solid(); f.fore_color.rgb = c
def text(s, x, y, w, h, t, size=28, color=INK, bold=False, font="Arial", align=PP_ALIGN.LEFT):
    tb = s.shapes.add_textbox(px(x), px(y), px(w), px(h)); tf = tb.text_frame; tf.word_wrap = True
    for i, line in enumerate(t.split("\n")):
        p = tf.paragraphs[0] if i == 0 else tf.add_paragraph(); p.alignment = align; r = p.add_run(); r.text = line
        r.font.size = Pt(size*0.75); r.font.color.rgb = color; r.font.bold = bold; r.font.name = font
    return tb
def head(s, eyebrow, title, dark=False):
    text(s, 128, 90, 1664, 40, eyebrow, 22, (RGBColor.from_string("8FB6E8") if dark else BLUE), True)
    text(s, 128, 130, 1664, 110, title, 48, WHITE if dark else INK, True)
def img(s, f, x, y, w=None, h=None): s.shapes.add_picture(f, px(x), px(y), px(w) if w else None, px(h) if h else None)
def card(s, x, y, w, h, big, cap, warm=False, bz=50, cz=22):
    r = s.shapes.add_shape(1, px(x), px(y), px(w), px(h)); r.fill.solid(); r.fill.fore_color.rgb = WHITE; r.line.fill.background()
    b = s.shapes.add_shape(1, px(x), px(y), px(w), px(8)); b.fill.solid(); b.fill.fore_color.rgb = ORANGE if warm else BLUE; b.line.fill.background()
    text(s, x+28, y+30, w-56, 80, big, bz, INK, True); text(s, x+28, y+40+bz*1.6, w-56, h-140, cap, cz, MUTED)
def notes(s, t): s.notes_slide.notes_text_frame.text = t
def table(s, x, y, w, rows, colw, size=20, hl=None):
    t = s.shapes.add_table(len(rows), len(rows[0]), px(x), px(y), px(w), px(56*len(rows))).table
    for j, cw in enumerate(colw): t.columns[j].width = px(cw)
    for i, row in enumerate(rows):
        for j, v in enumerate(row):
            c = t.cell(i, j); c.text = str(v); p = c.text_frame.paragraphs[0]; p.runs[0].font.size = Pt(size*0.75); p.runs[0].font.bold = i == 0 or i == hl; p.runs[0].font.color.rgb = INK
            c.fill.solid(); c.fill.fore_color.rgb = RGBColor.from_string("DCE6F2" if i == 0 else "DCE8F5" if i == hl else "FFFFFF")
S1, S2, S3, S1F, S3F, NC = (R[k] for k in ("S1", "S2", "S3", "S1F", "S3F", "S3_nocorr"))
pc = lambda a, b: f"{100*(a-b)/b:+.0f} %"
# 1 cover
s = P.slides.add_slide(BL); bg(s, INK); img(s, os.path.join(D, "cell_overview.png"), 960, 0, h=1080)
text(s, 128, 150, 820, 40, "MECE574 · FINAL PROJECT", 22, RGBColor.from_string("8FB6E8"), True)
text(s, 128, 210, 800, 300, "Dual-Robot Clinical Laboratory Cell", 64, WHITE, True)
text(s, 128, 560, 780, 200, "Event-driven blood sample processing with STAT priority scheduling and balanced centrifuge loading", 30, RGBColor.from_string("D6E2F0"))
text(s, 128, 820, 800, 100, "Ömer Anıl Dilek · Nehir Erdal\nAtılım University · Fall 2026–2027", 26, WHITE)
notes(s, "Two collaborative robots prepare blood sample tubes: localize a random rack, scan, load two centrifuges in balance, deliver. STAT samples overtake routine ones. RoboDK + Python.")
# 2 problem
s = P.slides.add_slide(BL); bg(s, PAPER); head(s, "THE PROBLEM", "Decisions, not a fixed sequence")
text(s, 128, 260, 1600, 120, "Tubes arrive at random times in a rack at a random pose. Two robots share two centrifuges. A rotor may only spin when balanced, and urgent samples must overtake routine ones.", 28, MUTED)
for i, (t, c, w) in enumerate((("Randomness", "Arrival times, rack pose (±50 mm, ±45°), tube mass 10–16 g, 20 % STAT", False), ("Sharing", "Two robots, two 8-slot centrifuges, one robot in the shared zone", False), ("Faults", "Unreadable barcode, low volume, missed grasp, centrifuge failure", True), ("Virtual PLC", "Python decides every action from the current cell state", False))):
    card(s, 128+i*424, 440, 392, 380, t, c, w, bz=32)
text(s, 128, 900, 1664, 60, "RoboDK 6.0 station + Python API · 3 strategies · 40 random runs × 24 samples", 22, MUTED)
# 3 layout
s = P.slides.add_slide(BL); bg(s, PAPER2); head(s, "THE CELL", "Two robots, one shared zone")
img(s, os.path.join(F, "robodk_station.png"), 128, 270, w=1060)
for i, (b, c) in enumerate((("R1", "Preparation: inbound → camera → scanner → buffer → centrifuge"), ("R2", "Distribution: centrifuge → analyzer or STAT rack"), ("C1 · C2", "8-position centrifuges in the shared zone, guarded by a lock"))):
    text(s, 1240, 290+i*200, 560, 70, b, 50, INK, True); text(s, 1240, 365+i*200, 560, 110, c, 22, MUTED)
# 4 robot
s = P.slides.add_slide(BL); bg(s, PAPER); head(s, "ROBOT SELECTION", "UR10e: every target far from singularity")
text(s, 128, 250, 1664, 60, "2130 targets (all stations + inbound slots of 40 random rack poses), analytic UR IK, tool vertical", 24, MUTED)
rows = [["Robot", "Reach (mm)", "Payload (kg)", "Reachable", "Max. extension", "Targets > 90 %"]]
for k in ("UR5e", "UR16e", "UR10", "UR10e"):
    r = RS[k]; rows.append([k+(" (selected)" if k == "UR10e" else ""), f"{r['reach']:.0f}", f"{r['payload']:g}", f"{int(r['reachable'])}/{int(r['targets'])}", f"{r['max_extension']:.2f}", f"{int(r['over_90'])}"])
table(s, 128, 340, 1664, rows, [420, 230, 250, 260, 260, 244], 24, hl=4)
text(s, 128, 700, 1664, 200, "Extension = shoulder-to-wrist distance ÷ (a2 + a3); 1 = stretched-elbow singularity. UR10e also brings a force/torque sensor for grasp confirmation and e-Series safety; its link lengths differ from the UR10 station model by under 1 mm.", 24, MUTED)
# 5 plc
s = P.slides.add_slide(BL); bg(s, PAPER2); head(s, "CONTROL ARCHITECTURE", "A virtual PLC built from state machines")
img(s, os.path.join(F, "f0_fsm.png"), 128, 260, w=1664)
text(s, 128, 880, 1664, 120, "R1 rules in order: transfer a failed batch → load a planned batch → plan a batch → prepare the next tube. R2: unload a finished rotor, STAT first. Shared-zone lock released only after retreat.", 22, MUTED)
# 6 localization
s = P.slides.add_slide(BL); bg(s, PAPER); head(s, "RANDOM RACK · CAMERA LOCALIZATION", "Wrist-camera look removes most misses")
img(s, os.path.join(F, "f4_localization.png"), 128, 270, w=1000)
for i, (b, c) in enumerate(((f"{100*NC['miss']/NC['tries']:.0f} %", "of grasp attempts miss with the overview camera only"), (f"{100*S3['miss']/S3['tries']:.1f} %", "with a 0.8 s wrist-camera correction (only slips remain)"), ("960 / 960", "slot poses of 40 random rack placements reachable"))):
    text(s, 1200, 290+i*200, 600, 80, b, 54, INK, True); text(s, 1200, 385+i*200, 600, 100, c, 22, MUTED)
# 7 balancing
s = P.slides.add_slide(BL); bg(s, PAPER2); head(s, "BALANCED CENTRIFUGE LOADING", "Every rotor under the 3 g limit")
img(s, os.path.join(F, "f3_imbalance.png"), 128, 270, w=1000)
for i, (b, c) in enumerate(((f"{S3['naive']:.1f} g", f"mean imbalance in arrival order; {100*S3['naive_over']:.0f} % of S3 batches over the limit"), (f"{S3['imb']:.2f} g", f"optimized slot assignment (max. {S3['imb_max']:.1f} g)"), ("10–16 g", "balance tubes chosen by the optimizer"))):
    text(s, 1200, 290+i*200, 600, 80, b, 54, INK, True); text(s, 1200, 385+i*200, 600, 100, c, 22, MUTED)
# 8 safety
s = P.slides.add_slide(BL); bg(s, PAPER); head(s, "MOTION PLANNING AND COLLISION SAFETY", "Zero collisions in 32 611 instants")
for i, (b, c, w) in enumerate((("516", "static target poses (2 random rack poses): 0 colliding", False), ("32 611", "time samples (0.2 s) of 12 concurrent runs, carried tube included: 0 colliding", False), ("2 / 2", "negative controls caught: R1 into the buffer rack, both robots inside C1", True))):
    card(s, 128+i*564, 300, 532, 360, b, c, w, cz=24)
text(s, 128, 720, 1664, 200, "Shared-zone lock · one IK branch (wrist down, elbow up) · checked in RoboDK for S1, S2, S3, S2F, S3F and S3 without correction, including missed grasps and batch transfers", 24, MUTED)
# 9 faults
s = P.slides.add_slide(BL); bg(s, PAPER2); head(s, "FAULT SIMULATION AND RECOVERY", "Faults are handled, not avoided")
table(s, 128, 260, 1664, [["Fault", "Rate", "Recovery"], ["Unreadable barcode", "8 % of tubes", "rescan once, else exception rack"], ["Low sample volume", "6 % of tubes", "exception rack before centrifugation"], ["Missed grasp", "2 % slip + pose error", "re-localize, retry up to 3 times"], ["Centrifuge failure", "10 % of spins", "batch moved slot by slot to the other rotor; repair 300 s"]], [420, 380, 864], 22)
img(s, os.path.join(F, "f5_timeline.png"), 128, 600, w=1664)
# 10 tat
s = P.slides.add_slide(BL); bg(s, PAPER); head(s, "RESULTS · 40 RUNS × 24 SAMPLES", f"Priority cuts STAT turnaround by {-100*(S3['stat']-S1['stat'])/S1['stat']:.0f} %")
img(s, os.path.join(F, "f1_turnaround.png"), 200, 260, w=1520)
text(s, 128, 880, 1664, 80, f"S1 sequential · STAT {S1['stat']:.0f} s · routine {S1['routine']:.0f} s      S2 event-driven · {S2['stat']:.0f} s · {S2['routine']:.0f} s      S3 + priority · {S3['stat']:.0f} s · {S3['routine']:.0f} s", 24, INK, True)
# 11 cost
s = P.slides.add_slide(BL); bg(s, PAPER2); head(s, "RESULTS · BENEFIT AND COST", "Concurrency pays; priority has a price")
for i, (b, c, w) in enumerate(((pc(S2['makespan'], S1['makespan']), f"Completion S1 → S2: {S1['makespan']:.0f} → {S2['makespan']:.0f} s; R1 is the bottleneck ({100*S2['u1']:.0f} %)", False), (pc(S3['stat'], S2['stat']), f"STAT S2 → S3: {S2['stat']:.0f} → {S3['stat']:.0f} s", False), (pc(S3['routine'], S2['routine']), f"Routine S2 → S3: {S2['routine']:.0f} → {S3['routine']:.0f} s; {S3['batches']:.1f} spins instead of 3", True), (f"{S3F['stat']:.0f} s", f"STAT with failures in S3, against {S1F['stat']:.0f} s in S1", True))):
    card(s, 128+i*424, 260, 392, 330, b, c, w, bz=44, cz=20)
img(s, os.path.join(F, "f2_makespan_util.png"), 260, 610, h=420)
# 12 conclusion
s = P.slides.add_slide(BL); bg(s, PAPER); head(s, "CONCLUSION", "All proposal objectives met")
text(s, 128, 270, 800, 600, "Delivered\n• RoboDK station with two robots, built from Python\n• Virtual PLC: random arrivals, rack poses and faults\n• Collision-free concurrent operation, verified in RoboDK\n• Quantified trade-off of concurrency and priority\n• UR10e selected on singularity margin", 26, INK)
text(s, 1000, 270, 800, 600, "Limitations and next steps\n• Spin scaled to 60 s (real: 10–15 min)\n• Assumed joint limits; cameras simulated with Gaussian error\n• One lock for the whole shared zone; a lock per centrifuge would let both robots work there", 26, INK)
# 13 demo video (last slide): the cell running in RoboDK
s = P.slides.add_slide(BL); bg(s, INK); head(s, "DEMO · THE CELL RUNNING IN ROBODK", "Scenario S3 with faults, 8× speed", dark=True)
vw, vh = 1300, 1300*916/1600
s.shapes.add_movie(os.path.join(D, "MECE574_S3_faults_simulation.mp4"), px(128), px(250), px(vw), px(vh), poster_frame_image=os.path.join(F, "video_poster.png"), mime_type="video/mp4")
for i, (b, c) in enumerate((("Random", "arrival times and rack pose; wrist camera re-localizes"), ("Faults", "missed grasp, bad barcode, low volume, centrifuge failure"), ("STAT", "urgent tubes overtake routine ones in partial batches"))):
    text(s, 1480, 260+i*210, 330, 60, b, 40, WHITE, True); text(s, 1480, 330+i*210, 330, 120, c, 20, RGBColor.from_string("D6E2F0"))
text(s, 1480, 900, 330, 120, "Thank you —\nquestions?", 30, WHITE, True)
text(s, 128, 1010, 1300, 40, "Ömer Anıl Dilek · Nehir Erdal · MECE574 · Atılım University", 20, RGBColor.from_string("BFD0E4"))
notes(s, "Click the video to play (1:36). R1 localizes the random rack, scans and loads balanced batches; R2 delivers. The banner shows each fault and its recovery. Live alternative: in RoboDK double-click 'Run S3 with faults (demo)'.")
out = os.path.join(D, "MECE574_Final_Presentation.pptx"); P.save(out); print("saved", out)
