# Workspace calibration (GUI tab 8)

Use this tab to check that the robot's idea of where the needle tip is matches the real paper.

## Set up
1. Print the board from **Printable board** (or with `python3 -m surface_printing_gui.board_pdf out.pdf --layout letter|a4|single`).
   - Print at **100 % / Actual size**, never "Fit to page".
   - Check the 5 in scale bar with a ruler.
   - Letter and A4 tile the board over 6 pages. `a4-max` (or `letter-max`) prints the largest centred part that fits one sheet: 7 × 11 squares on A4 (columns G–M, rows 5–15), with the same labels as the GUI. Each page is whole squares, so trim the marked edges, butt the pages together with the grid lines continuing, and tape them on the back.
2. Tape the board down with the arrows lined up with world +X and +Y (shown in RViz). The middle of the board is the `CENTRE` cross.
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
