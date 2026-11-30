# Workspace calibration (GUI tab 8)

Use this tab to check that the robot's idea of where the needle tip is matches the real paper.

## Set up
1. Print the board from **Printable board** (or with `python3 -m surface_printing_gui.board_pdf out.pdf --layout letter|a4|single`).
   - Print at **100 % / Actual size**, never "Fit to page".
   - Check the 5 in scale bar with a ruler.
   - Letter and A4 tile the board over 6 pages. `a4-max` (or `letter-max`) prints the largest centred part that fits one sheet: 7 × 11 squares on A4 (columns G–M, rows 5–15), with the same labels as the GUI. Each page is whole squares, so trim the marked edges, butt the pages together with the grid lines continuing, and tape them on the back.
2. Tape the board down with the arrows lined up with world +X and +Y (shown in RViz). The `CENTRE` cross marks the saved centre point. It sits half a square left of the grid middle, at the middle of column J on the line between rows 10 and 11, so a single sheet is symmetric left to right.
3. Start the robot stack. Move the tip onto the centre cross, just touching the paper, using freedrive or the jog buttons. Then click **Save tip as centre**.
4. Optional: if the paper is not square to the robot, jog along the board +X line at least 20 mm and click **Save tip as +X axis point**. The board rotation is then set from those two points.

The centre is saved separately for mock and physical mode in `~/.local/share/surface_printing_gui/workspace_<mode>.json`. If the needle (TCP) changes, the tab asks you to save the centre again.

## Moves
1. Tick **Moves armed**.
2. Click a square on the board, or type its name (for example `C7`) and click **Go to square**. The tip goes to the small cross in that square, **Height above board** mm above the saved centre height. The move lifts by **Travel clearance**, travels across, then comes down.
3. Every move runs the same bounded route as printing: `make_custom_path`, then plan, then check, then execute.
   - Extrusion is always off.
   - The needle keeps its current orientation.
   - In physical mode the tab asks for confirmation before planning and again before executing.
4. After each move the live tip is read back. The error is shown on the square: green ≤ 1 mm, amber ≤ 3 mm, red above that.
5. On the paper, the needle should sit over the small cross. Measure any offset with a ruler.

If a far square fails with "no straight-line path", the target is out of reach, hits a wrist limit or causes a collision from where the tip is now. Save the centre closer to the robot so the whole 20 × 20 in board is reachable.

## Measuring the TCP by pivoting (Tool tab)
The needle tip position (TCP) can be measured instead of taken from CAD and the needle length.
1. Put the needle tip on one fixed point, for example the `CENTRE` cross, and keep it there.
2. Click **Capture pivot pose**. Re-orient the tool around the tip with freedrive, keeping the tip on the point, and capture again.
   - Capture at least 4 poses, tilted 30° or more apart in different directions. 6 to 8 poses is better.
   - Each capture reads the flange pose twice. If the tool moved during the reading, the capture is rejected.
3. The tab solves for the tip in tool0 by least squares. It shows the residual: how far the tip wandered off the point (under 0.5 mm is good; the limit is 1.5 mm). It also shows how far the measured tip is from `printing_tool.yaml`.
4. **Apply measured TCP** writes `tcp_xyz` with `calibrated: false` and keeps a backup. Then restart the robot stack, click **Check live TCP** and confirm, as for any needle change.

Touching a single point fixes the tip position only, not the needle direction. For the direction (optional), point the needle straight down, for example checked with a square, and click **Capture needle-vertical pose**. The tab reports the angle to the configured needle axis. Tick **Also apply the measured needle direction** to write `tcp_rpy` as well.

## Working plane (paper elevation)
Without this step the paper is treated as level, at the height of the saved centre. To measure its real height and tilt:
1. Set **Height above board** to 5 mm and **Go to square** to a corner of your sheet. On the A4 single sheet the corners are G5, M5, M15 and G15; on the full board, A1, T1, T20 and A20.
2. Jog **Z −** in 0.5 mm steps until the tip just touches the paper, then click **Capture touch point**.
3. Repeat for all 4 corners (3 is the minimum; the 4th checks flatness).
4. The card shows the fitted tilt, the flatness (RMS of the points off the plane, limit 1 mm), and how the plane compares with the saved centre height. Click **Save plane**.

From then on, every square's target height follows the plane, so "Height above board" is measured from the paper at that square.
- The plane is tied to the needle it was measured with. After a TCP change it is ignored until you measure it again.
- **Use level plane** goes back to a flat board at the centre height.
- Measure the plane after the TCP calibration and after saving the centre. Saving the centre again with the same needle keeps the plane.
