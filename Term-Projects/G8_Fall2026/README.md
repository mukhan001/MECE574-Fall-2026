# Colour-Based Dual-Robot Laser Marking

A RoboDK simulation controlled through the Python API. The cell reads a plate's colour, generates the corresponding text path and completes a handling and marking cycle using two robots.

- **R1 — UR10:** picks up the plate, holds it still during marking and transfers it to the outfeed.
- **R2 — UR5:** moves the laser head along the generated text strokes.
- **Default texts:** red plates receive `MECE 574`; green plates receive `ROBOTICS`.

Colour is read from the RoboDK object's RGB property, rather than a camera. The laser and marking traces are simulated; the project does not model material removal or control physical laser hardware.

## Requirements

- **RoboDK:** tested with version 6.1.1.
- **Python:** tested with RoboDK's embedded Python 3.10.
- **Python package:** `robodk`, included with the RoboDK Python environment. No additional third-party packages are required for text generation.
- **Robot models:** `assets/UR10.robot` and `assets/UR5.robot` when rebuilding the station.

In RoboDK, check **Tools > Options > Python** and select the Python interpreter installed with RoboDK. Use the actual installation path on your computer; a path copied from another computer may be invalid.

If using an external Python interpreter, install the dependency from the project root:

```bash
python -m pip install -r requirements.txt
```

## Project Files

Keep the following items in the same project folder:

- `README.md` — setup and run instructions.
- `DualRobotLaserMarking.rdk` — saved RoboDK station, if included.
- `requirements.txt` — dependency for an external Python interpreter.
- `assets/` — UR10 and UR5 robot model files.
- `src/` — configuration, station builder, cell control and text path generation.
- `logs/` — generated run logs; created as needed.
- `scripts/` — optional development and inspection utilities.

The important source files are `config.py`, `build_station.py`, `reset_cell.py`, `run_cell.py`, `cell.py`, `text_path.py` and `stroke_font.py`. The launchers in `src/station_items/` provide the station's **RunCell** and **ResetCell** items.

Download or clone the whole project. If downloading a ZIP, extract it before running. Do not move the `.rdk` file away from `src/`: the station launchers locate the Python scripts relative to the opened station folder.

## Run the Saved Station

1. Start RoboDK and open `DualRobotLaserMarking.rdk` from the project root.
2. In the station tree, double-click **ResetCell**. This returns both robots to their home positions, switches the laser off, clears the signals and creates fresh plates at the infeed. Previous marking traces and generated programs are removed.
3. Double-click **RunCell** and allow the sequence to finish.
4. Inspect the marked plates at the outfeed and the generated files in `logs/`.

For each recognised plate, the script performs the following sequence:

1. Read the plate colour and select its configured text.
2. Generate, scale and centre the text strokes within the usable marking area.
3. Use R1 to load the plate into the marking position.
4. Hold R1 stationary while R2 marks the text. The laser is off during travel between strokes.
5. Retract R2, then use R1 to unload the plate.

**Before another run, double-click ResetCell again, followed by RunCell.** Resetting replaces the previous plates and their traces; it does not preserve the previous simulation result.

## Build the Station from Source

Use this procedure if the `.rdk` file is not included or if the station layout must be rebuilt.

1. Confirm that `assets/UR10.robot` and `assets/UR5.robot` exist. If either is missing, obtain the corresponding robot model from RoboDK's robot library and save it under that exact filename. Use the UR10 and UR5 models used by the project.
2. In RoboDK, choose **File > New Station**. The active station must be empty.
3. Add `src/build_station.py` using **File > Open** or drag it into RoboDK, then double-click the Python item to execute it.
4. Wait for the builder to create the table, robots, tools, supports, frames, plates and run/reset items. It saves `DualRobotLaserMarking.rdk` in the project root.
5. Remove the temporary `build_station` Python item from the station tree, save the station and reopen the saved `.rdk` file.
6. Run **ResetCell**, then **RunCell**.

Alternatively, with RoboDK open and an empty station active, run this command from the project root using the Python environment with `robodk` installed:

```bash
python src/build_station.py
```

Do not run the builder inside a populated station. It checks for existing items and refuses to rebuild there. `src/prepare_assets.py` is an optional asset collection helper; it relies on RoboDK installation files and, for a missing UR5 model, a robot named `UR5` in the active station. It is unnecessary when both model files are already supplied.

## Change the Marking Text

Edit `COLOR_TEXT_MAP` in `src/config.py`:

```python
COLOR_TEXT_MAP = [
    {"name": "RED",   "rgb": (0.85, 0.10, 0.10), "text": "MECE 574"},
    {"name": "GREEN", "rgb": (0.10, 0.65, 0.20), "text": "ROBOTICS"},
]
```

For example, replace `"ROBOTICS"` with `"HELLO"`. Save the file, then run **ResetCell** and **RunCell**. The program automatically generates a path for the new text; individual letter targets do not need to be taught, and the station does not need to be rebuilt for a text-only change.

The supplied stroke font supports printable ASCII characters (32–126). Turkish-specific characters such as `Ç`, `Ğ`, `İ`, `Ö`, `Ş` and `Ü` are not supported. Empty text and unsupported characters produce a path-generation error. Text is fitted proportionally to the available area, so longer text may produce smaller letters.

Other settings in `config.py` include colour tolerance, initial plate colours, robot speeds and laser approach distances. Changes to geometry or robot placement require rebuilding the station in a new, empty station.

## Outputs and Status

After a run, inspect:

- `logs/run_cell_last.json` — latest recorded run.
- `logs/run_cell_YYYYMMDD_HHMMSS.json` — timestamped run record.
- `logs/run_cell_console.txt` — movement checks and joint information.

The station also contains generated target folders and programs such as `Targets_Plate_01`, `Plate_01_R1_Load`, `Plate_01_R2_Mark` and `Plate_01_R1_Unload`.

The final controller version distinguishes these `CELL_STATE` outcomes:

- `DONE` — all processed plates were marked.
- `DONE_WITH_REJECTIONS: ...` — the cycle finished with one or more rejected plates.
- `ERROR: ...` — an error prevented normal completion.

An unrecognised plate colour is left at the infeed without marking. Use the final `src/run_cell.py` version containing the corrected error-state handling when preparing the repository.

## Quick Checks and Troubleshooting

**Check text generation without RoboDK:** from the project root, run:

```bash
python src/text_path.py "MECE 574"
python src/text_path.py "ROBOTICS"
```

Each command prints JSON containing the text bounds, stroke and point counts, and `inside_area: true` for a valid path. This checks text generation, not robot reachability or collision clearance.

**Test an unknown colour:** set `INCLUDE_UNKNOWN_COLOR_PLATE = True` in `src/config.py`, save, then run ResetCell and RunCell. An additional blue plate should remain at the infeed. Set the flag back to `False` and reset to restore the default two-plate setup.

**“Failed to run Python script”:** check the interpreter path under Tools > Options > Python and confirm that the selected interpreter can import `robodk`.

**“src/run_cell.py not found”:** open the `.rdk` file from the folder containing `src/`. If necessary, rebuild the station from that project folder.

**“No plates on the infeed”:** run ResetCell before RunCell.

**Missing station items or robot models:** check the asset filenames and rebuild in an empty station. Keep the generated station item names unchanged.

**IK or movement-check error:** read the message and logs, restore any modified frame or motion settings, then run ResetCell before retrying. The nominal `Mark_Frame` position is X = 700 mm, Y = 0 mm, Z = 420 mm, with zero rotation relative to `World_Ref`. Keep collision checking enabled.
