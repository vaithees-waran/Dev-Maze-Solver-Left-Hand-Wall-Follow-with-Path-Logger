# LinkX Maze Solver — Left-Hand Wall-Follow with Path Logger

## Objective
Autonomously solve a small physical maze using the classic left-hand-on-the-wall rule with 3 short-range IR wall sensors, while logging every move to LittleFS and streaming a live path-replay to the dashboard.

## Real-World Applications
Micromouse-style STEM competitions, autonomous exploration robots, teaching maze-solving algorithms (wall-following vs flood-fill).

## Hardware & Pin Mapping
| Component | Pin | Notes |
|---|---|---|
| Motor driver, RGB, Buzzer | built-in | |
| Left IR wall sensor | GPIO35 | short-range digital obstacle sensor |
| Center IR wall sensor | GPIO36 | |
| Right IR wall sensor | GPIO37 | |

## Wiring
| IR Module Pin | ESP32-S3 Pin |
|---|---|
| VCC | 3.3V or 5V (per module spec) |
| GND | GND |
| OUT (Left) | GPIO35 |
| OUT (Center) | GPIO36 |
| OUT (Right) | GPIO37 |

Mount all three at the front of the chassis, angled slightly outward (left/right ones) so they detect the maze walls to their side as well as ahead.

## Maze-Solving Algorithm (Left-Hand Rule)
At every decision point, in priority order:
1. **No wall on the left** → turn left, then advance one cell
2. **No wall ahead (center)** → advance one cell straight
3. **No wall on the right** → turn right, then advance one cell
4. **Walls on all three** → dead end, U-turn (180°), then advance

This guarantees solving any simply-connected (no isolated-loop) maze eventually, same principle as the real "hand on the wall" trick for solving physical mazes.

## Movement Calibration (do this first)
Since the board has no wheel encoders, movement is timed:
```cpp
const unsigned long FORWARD_CELL_MS = 400;   // one maze cell
const unsigned long TURN_90_MS      = 300;   // ~90° pivot
const unsigned long TURN_180_MS     = 600;   // ~180° pivot
```
Test in Manual mode first: drive forward for `FORWARD_CELL_MS` and measure the actual distance traveled vs your maze's cell size, then adjust. Do the same for the turn durations by watching how far the robot actually pivots.

## Dashboard
- Live LEFT/CENTER/RIGHT wall sensor tiles (WALL/CLEAR)
- **Auto-Solve** / **Manual** mode switch
- **Reset Path Log** button (starts a fresh run)
- Manual D-pad (disabled during Auto-Solve)
- **Path Replay**: live-growing row of colored chips (F=forward, L=left, R=right, B=U-turn/backtrack) showing the exact sequence the solver took, plus CSV download

## RGB / Buzzer
- Green = idle | Blue = actively solving | **Red = dead end detected** (U-turn in progress) | Purple = boot
- 2 beeps whenever a dead end triggers a U-turn

## Automation & Safety Rules
- **Move cap**: Auto-Solve automatically stops after 300 moves to prevent an infinite loop from an unsolvable/looping wall configuration
- **Manual dead-man safety**: manual drive auto-stops after 800ms without a refreshed command

## Data Logging & OTA
Two separate LittleFS logs: `/log.csv` (general events) and `/path.csv` (the move-by-move maze solution), both downloadable from the dashboard. OTA via `ArduinoOTA` hostname `linkx-mazesolver`.

## Testing Procedure
1. Calibrate `FORWARD_CELL_MS`/`TURN_90_MS`/`TURN_180_MS` in Manual mode first (see Calibration above)
2. Build or find a simple maze with walls at your calibrated cell spacing
3. Place the robot at the maze entrance, switch to Auto-Solve
4. Confirm it wall-follows correctly: turns left when possible, goes straight when boxed on the left, turns right as a last resort before straight, U-turns at true dead ends
5. Watch the dashboard path-replay build up live as it solves
6. Download the path CSV afterward and confirm it matches what you observed

## Folder Structure
```
maze_solver/
├── maze_solver.ino
├── data/
│   └── index.html
└── README.md
```

## Libraries
`ESPAsyncWebServer`, `AsyncTCP`, `ArduinoJson`, `LittleFS`, `ArduinoOTA` (bundled).

## Future Improvements
- Add wheel encoders for accurate distance/turn measurement instead of timing
- Upgrade to a flood-fill algorithm (requires building an internal maze map) for a truly shortest-path solve on the second run
- Add a "replay solution" mode that re-runs the logged path directly without re-sensing, once the maze is known
