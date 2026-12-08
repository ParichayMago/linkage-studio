# Linkage design simulator

fixtures/four-bar.json gives pivot positions for a movable four-bar linkage.

## Viewer

`make run` builds `build/linkage-view` (C, GTK 3 and Cairo) and opens the fixture: joints are drawn at their file coordinates at one uniform scale with y up, fixed joints get a ground symbol, and the link between two fixed joints is dashed. Each joint is labelled with its name. A small panel in the bottom right corner gives the crank angle as it is now, in degrees, counter-clockwise from +x and between -180° and 180°. While the green point is being dragged, the panel grows a row at the top, marked with a green dot, that gives the point's coordinates. The panel sits in the margin kept around the linkage, clear of every pose it can reach. Pass another file as `./build/linkage-view path.json`.

Drag the `driver` link (the crank, drawn orange) to turn it about its fixed joint: take hold of it anywhere along its length. The other joints follow so that every link keeps its length, and the crank stops where the links can reach no further. A press right on the crank's fixed joint takes hold as well, and the crank starts to follow once the pointer has moved off the joint. The view is sized once to hold every reachable pose, so it does not rescale while dragging. A linkage can be moved when each other moving joint is linked to two joints that are fixed or already placed.

The green point on the coupler (the link from the crank end to the next moving joint) leaves a green curve behind it as the crank turns. The curve stays on screen and covers every crank position visited so far.

The point starts at the middle of the coupler. Drag it to move it along the coupler, anywhere between the two joints; the curve is redrawn as the point slides, as the path that point takes over the crank positions already visited. When the point sits on the crank end, press the green dot to move the point and just outside it to turn the crank.

The "Run crank" toggle turns the crank by itself at 45° a second. It switches itself off when the crank reaches a limit, and the next run goes back the other way; a crank with no limits runs until the toggle is switched off. Switching it off partway, or taking hold of the crank, stops the run, and the next one carries on the same way. The green point can be moved during a run: while it is held it stays at the spot on the coupler nearest the pointer, sliding along as the coupler moves under it.

`make test` runs the kinematics, trace and motor tests.

The Linux desktop environment has GTK 3, Cairo and SDL2 development files. Xvfb and xdotool are installed for headless interaction tests.
