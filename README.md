# Linkage design simulator

fixtures/four-bar.json gives pivot positions for a movable four-bar linkage.

## Viewer

`make run` builds `build/linkage-view` (C, GTK 3 and Cairo) and opens the fixture: joints are drawn at their file coordinates at one uniform scale with y up, fixed joints get a ground symbol, and the link between two fixed joints is dashed. Each joint is labelled with its name. A small panel in the bottom right corner gives the crank angle as it is now, in degrees, counter-clockwise from +x and between -180° and 180°. While a traced point is being dragged, the panel grows a row at the top, marked with a dot in that point's colour, that gives the point's coordinates. The panel sits in the margin kept around the linkage, clear of every pose it can reach. Pass another file as `./build/linkage-view path.json`.

Drag the `driver` link (the crank, drawn orange) to turn it about its fixed joint: take hold of it anywhere along its length. The other joints follow so that every link keeps its length, and the crank stops where the links can reach no further. A press right on the crank's fixed joint takes hold as well, and the crank starts to follow once the pointer has moved off the joint. The view is sized to hold every reachable pose, so it does not rescale while dragging. A linkage can be moved when each other moving joint is linked to two joints that are fixed or already placed.

Two points on the coupler (the link from the crank end to the next moving joint), green and purple to begin with, each leave a curve of their own colour behind them as the crank turns. The curves stay on screen and cover every crank position visited so far.

The first point (green at first) starts at the middle of the coupler and the second (purple at first) a third of the way along it from the crank end. Drag either to move it along the coupler, anywhere between the two joints; its curve is redrawn as the point slides, as the path that point takes over the crank positions already visited, and the other point's curve stays as it is. A point dragged to within 10 px of either joint snaps onto it, and is then exactly at the joint. Where the two points sit on the same spot, a press takes the second one (purple at first), which is drawn on top. When a point sits on the crank end, press its dot to move the point and just outside it to turn the crank.

Beside the "Clear paths" button, each point has a button that shows its colour as a dot and opens a menu of six colours: green, purple, red, pink, teal and brown. Picking one recolours the point and its curve at once. The colour the other point has is greyed out in the menu, so the two curves can always be told apart.

The "Clear paths" button beside the "Run crank" toggle wipes both curves and forgets the crank positions visited, so a point moved afterwards, or a new length, brings none of the old curves back. The curves start again from where the crank is, and a run in progress carries on drawing them.

After the colour buttons there is a field for the length of each link, named by the joints it joins. Type a length and the drawing follows at every keystroke, with no Enter needed:

- The crank keeps its angle and the other joints move to where the new lengths put them. If the links cannot be joined at that angle, the crank goes to the nearest angle where they can, and comes back when a later length allows it.
- Each curve is redrawn as the new linkage's path over the crank positions already visited, as far as the crank can still reach them, and the view is sized again for the new linkage's reach.
- A length that will not do (not a number above zero, or one the links cannot be joined with at any crank angle) turns its field red, a line under the caption says what is wrong, and the drawing keeps the last lengths that worked. The other fields go on working meanwhile. A field with nothing in it yet is just waiting.
- Escape puts a field back to the length drawn, and so does leaving it empty.
- The link between two fixed joints is changed by moving one of them along it, the crank's own pivot only if the other cannot move. Where fixed joints brace each other, so that neither end is free to move, the field is greyed out.
- When there are more fields than fit across the window, the row scrolls sideways.

The lengths are not saved to the file.

The "Run crank" toggle turns the crank by itself at 45° a second. It switches itself off when the crank reaches a limit, and the next run goes back the other way; a crank with no limits runs until the toggle is switched off. Switching it off partway, or taking hold of the crank, stops the run, and the next one carries on the same way. A traced point can be moved during a run: while it is held it stays at the spot on the coupler nearest the pointer, sliding along as the coupler moves under it.

`make test` runs the kinematics, link length, trace and motor tests.

The Linux desktop environment has GTK 3, Cairo and SDL2 development files. Xvfb and xdotool are installed for headless interaction tests.
