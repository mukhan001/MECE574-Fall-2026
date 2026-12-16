MECE 574 Industrial Automation and Robotics Technology - Term Project, Fall 2026
Group G11: Hussein Ali Rashid Flaicha, 21244410060
Design and Simulation of a Robotic Arc Welding Cell with a 6-Axis Welding Robot Arm in RoboDK

HOW TO RUN THE PROJECT
1. Extract the zip file.
2. Open MECE574_Welding_Cell.rdk in RoboDK (made with version 6.1).
3. Double-click Main_Weld_Cycle in the station tree. The robot welds the three seams,
   cleans the torch and returns home.
The axes of the targets and frames are hidden to keep the view clear.

WHY THE MOTION PLANNER IS NEEDED (optional)
1. Turn on Tools > Check Collisions.
2. Double-click Demo_Unsafe_S1_to_S2. The torch hits the rib and the robot stops.
   This is on purpose.
3. Turn the check off again before you start another program. If it stays on, the next
   program stops too, because the torch still touches the rib.

FILES
MECE574_Welding_Cell.rdk              RoboDK station (the working project)
MECE574_Project_Report.docx and .pdf  Project report
MECE574_Presentation.pptx             Presentation, with the simulation video on slide 11
CAD                                   STEP files of the robot, torch, part and cell
Python                                Scripts that build the station and run the cycle
Results                               Pictures, joint angles, cycle time and checks

TO BUILD THE STATION AGAIN (optional, needs Python with cadquery, numpy, matplotlib and pillow)
Run in the Python folder, in this order: make_cad.py, build_station.py, plan_paths.py,
simulate_and_report.py, check_results.py
