GROUP G13 | FALL 2026

MECE574 - INTELLIGENT ROBOTIC CINEMATOGRAPHY

Robot: UR10
Simulation: RoboDK
Programming language: Python

FINAL RESULTS
Validated configurations: 1252
Fixed camera detection: 100%
Robot camera detection: 100%
Camera penetration frames: 0
Reported collisions: 0
Minimum camera clearance: 64.929 mm
Minimum mounting clearance: 38.054 mm
Maximum joint increment: 0.247 degrees
Final framing error: 6.896 pixels

FINAL VIDEOS
Phase8_Results/FINAL_THIRD_PERSON_DEMO.mp4
Phase8_Results/FINAL_VERIFIED_CINEMATIC_DEMO.mp4

Both videos: 41.733 seconds, 30 FPS.
Both use the cleaned workcell with one grounded post.

HOW TO RUN
1. Open MECE574_Robotic_Cinematography_FINAL.rdk.
2. Install RoboDK and the required Python packages.
3. Open a command prompt in this project folder.
4. Run:

   py -3.12 Run_Final_Demonstration.py

The standalone script validates and replays the saved
trajectory in simulation mode.

The development notebook documents the experimental
process. Do not use Run All on the final station.

LIMITATIONS
- Simulation-based validation only.
- Camera clearance envelope concerns the tall post.
- Camera and mounting dimensions are assumed.
- Target pauses during obstacle avoidance.
- Videos are offline trajectory replays.
- Continuous visibility does not imply perfect centering.
- Standalone replay does not rerun live planning.
- Historical evidence includes superseded experiments.
- Dual-camera video recovered using 1225 existing
  frames and 27 newly captured frames.

COURSE SUBMISSION DOCUMENTS
G13_Project_Report.docx and G13_Project_Report.pdf
G13_Project_Presentation.pptx (10 slides; both videos embedded and also provided separately)
G13_Project_Proposal.pdf (original proposal, approval status not independently verified)

UPLOAD SIZE NOTE
Videos and visual assets are compressed for the 10 MB submission limit.
Original video export summaries describe the full-resolution verified exports.
The RoboDK station, source code, recorded trajectory, numerical results and PDF report are unchanged.
