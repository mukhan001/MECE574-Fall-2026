# Automated Multi-Robot Color Sorting and Packaging System



**MECE 574 Industrial Automation and Robotics Technology**  


**Group 3, Fall 2026**  


Kaan Cem İrengün and Göktuğ Can

## 

## Requirements

* RoboDK with Python script execution available.



* The project station file (.rdk) and any accompanying Python files (.py). Keep the extracted folder structure intact so the station can find its scripts.

## 

## Run the 12-box demonstration

1. Extract the entire `G3\_Fall2026.zip` archive to a local folder.

2. Open RoboDK. Use **File > Open** to open the project's .rdk station file from the extracted folder.

3. In the station tree, expand the **Run** folder.

4. Double-click **Reset\_Cell** and wait for the reset to finish. The conveyors and packing cartons should be clear of any boxes from the previous run.

5. Double-click **Run\_Demo** to start the demonstration.

6. Watch R1 sort the incoming boxes onto their color conveyors. R2 packs yellow boxes, R3 packs red boxes, and R4 packs green boxes.

7. At the end of the 12-box run, check the output area for three filled cartons. Each should contain four boxes of the matching color in a 2 × 2 arrangement.

To repeat the demonstration, wait for the current run to finish and start again at step 4.

## 

## Run the interlock test

Run **Reset\_Cell**, then double-click **Run\_Interlock\_Test** in the **Run** folder. Watch the yellow conveyor's loading position. R1 should hold the next transfer while that position is occupied and resume once it clears.

## Submission
Final term project submission for MECE574 - Fall 2026.
