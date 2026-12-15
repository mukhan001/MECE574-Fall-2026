# G03 – Automated Multi-Robot Color Sorting and Packaging System

**MECE 574 – Industrial Automation and Robotics Technology**

**Fall 2026 Term Project – Group G03**

- Kaan Cem İrengün (20244410023)
- Göktuğ Can (21244410042)

## Project Overview

A RoboDK simulation of an automated color sorting and packaging workcell consisting of four industrial robots, one input conveyor, three color-specific output conveyors, and three packaging stations.

The system uses the RoboDK Python API to coordinate robot movements, conveyor operations, color-based sorting, carton loading, and interlock mechanisms.

Incoming boxes are sorted according to their assigned colors and transferred to dedicated packing robots. Each carton contains four boxes arranged in a 2 × 2 pattern.

The system supports pipelined and sequential operation, randomized box sequences, automatic carton replacement, and interlock testing.

## Folder Contents

| File | Description |
| --- | --- |
| `G3_Fall2026.rdk` | Complete RoboDK simulation station, including robots, conveyors, targets, tools, and programs |
| `main.py` | Main Python controller for robot coordination, conveyor movement, sorting, packing, and interlocks |
| `environment.py` | Workcell environment generation and visualization settings |
| `G3_Fall2026_Presentation-compressed.pptx` | Final project presentation |
| `G3_Fall2026_Report.pdf` | Final technical report |
| Proposal (.docx) | Project proposal |
| `video_compressed.mp4` | Project demonstration video |
| `Readme.md` | Project documentation and execution instructions |

## System Architecture

| Component | Function |
| --- | --- |
| R1 – Sorting Robot | Picks incoming boxes and transfers them to the corresponding color conveyor |
| R2 – Yellow Packing Robot | Packs yellow boxes |
| R3 – Red Packing Robot | Packs red boxes |
| R4 – Green Packing Robot | Packs green boxes |
| C0_Input | Feeds incoming boxes to the sorting robot |
| CY_Yellow | Transfers yellow boxes |
| CR_Red | Transfers red boxes |
| CG_Green | Transfers green boxes |
| Vacuum Tools | Simulate box grasping and releasing |
| Carton Frames | Define packaging positions and carton placement |

## Requirements

- RoboDK desktop application with Python API support
- Python 3
- RoboDK Python package

Install the required Python package if it is not already available:

```bash
pip install robodk
```

The remaining Python modules used in the project are part of the Python standard library.

Keep the RoboDK station and both Python scripts together in the same local folder.

## How to Run

### Standard 12-box Demonstration

1. Download `G3_Fall2026.rdk`, `main.py`, and `environment.py` from this GitHub project folder.
2. Place all three files in the same local folder.
3. Open RoboDK.
4. Select **File > Open** and open `G3_Fall2026.rdk`.
5. Expand the **Run** folder in the station tree.
6. Double-click **Reset_Cell** and wait for the reset to finish.
7. Double-click **Run_Demo** to start the simulation.
8. Observe the sorting, conveyor transfers, and packaging operations.
9. At the end of the demonstration, verify that three filled cartons are present in the output area.

Each filled carton should contain four boxes of the corresponding color in a 2 × 2 arrangement.

To repeat the demonstration, wait for the current run to finish and execute **Reset_Cell** before starting again.

## Available Simulation Programs

The following programs are available inside the **Run** folder of the RoboDK station.

| Program | Description |
| --- | --- |
| `Run_Demo` | Standard 12-box mixed-order demonstration |
| `Run_Demo_RealTime` | Real-time demonstration |
| `Run_Random_24` | Demonstration using 24 randomly colored boxes |
| `Run_Sequential` | Sequential operating mode |
| `Run_Interlock_Test` | Conveyor interlock validation |
| `Reset_Cell` | Resets the workcell for a new simulation |

## Control Logic

The Python controller coordinates the complete simulation through the following operations:

1. Feed an incoming box to the R1 pickup position.
2. Determine its assigned color.
3. Check whether the corresponding output conveyor is available.
4. Transfer the box to the selected conveyor.
5. Move the box toward the corresponding packing robot.
6. Pick and place the box into the next available carton slot.
7. Update the carton counter.
8. Replace the filled carton after four boxes have been packed.

Non-blocking robot movements allow coordinated operations in pipelined mode.

Conveyor locks and shared-zone locks are used to coordinate robot movements and material handoffs.

## Interlock Test

1. Open the **Run** folder.
2. Execute **Reset_Cell**.
3. Double-click **Run_Interlock_Test**.
4. Observe the yellow conveyor loading position.

R1 should wait while the yellow line cannot accept another box and resume transferring boxes after the loading position becomes available.

The input queue should subsequently clear and packaging should continue.

## Validation Results

### Mixed-order Batch Test

A shuffled sequence containing 12 boxes was processed during the reported simulation run.

| Output Carton | Expected | Observed |
| --- | ---: | ---: |
| Yellow | 4 | 4 |
| Red | 4 | 4 |
| Green | 4 | 4 |
| Total | 12 | 12 |

All 12 boxes were transferred to their assigned color lines and packed into the corresponding cartons.

### Robot Path and Collision Verification

The robot programs were individually checked using RoboDK's path and collision verification tool (Shift+F5).

| Robot | Programs Checked | Result |
| --- | ---: | --- |
| R1 – Color Sorting | 3 | Passed |
| R2 – Yellow Packing | 4 | Passed |
| R3 – Red Packing | 4 | Passed |
| R4 – Green Packing | 4 | Passed |
| Total | 15 | 15/15 Passed |

No path problems or collisions were reported for the individually checked programs under the configured collision map.

### Interlock Validation

| Test Condition | Result |
| --- | --- |
| R1 waits when the yellow loading position is occupied | Passed |
| R1 resumes after the loading position clears | Passed |
| Input queue clears after operation resumes | Passed |
| Packaging continues | Passed |

## Notes and Limitations

- Color sorting is based on the color value assigned to each simulated box rather than a physical camera or color sensor.
- Vacuum gripping is represented through simulated object attachment and detachment.
- Carton replacement is implemented through simulated object and frame operations.
- Path and collision verification was performed individually for the 15 robot programs. Continuous collision checking is disabled during execution of the Python controller.
- The RoboDK license used during development prevented changes to robot speed parameters. Therefore, comparative batch cycle-time measurements at different robot speeds could not be completed.
- Further technical details and validation results are available in the final project report.

## Demonstration Video

The file `video_compressed.mp4` contains the project demonstration.

## Submission

Final term project submission for MECE574 – Fall 2026.
