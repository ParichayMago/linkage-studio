# Linkage design simulator

fixtures/four-bar.json gives pivot positions for a movable four-bar linkage. Its crank cannot go all the way round: the other links stop it at about 92° either side of +x.

fixtures/crank-rocker.json is the same frame and crank (A–D 80 mm, A–B 25 mm) with a longer coupler and rocker (B–C 53 mm, C–D 68 mm), which let the crank keep turning all the way round while C rocks to and fro.

## Viewer

`make run` builds `build/linkage-view` (C, GTK 3 and Cairo) and opens the four-bar fixture: joints are drawn at their file coordinates at one uniform scale with y up, fixed joints get a ground symbol, and the link between two fixed joints is dashed. Each joint is labelled with its name. A small panel in the bottom right corner gives the crank angle as it is now, in degrees, counter-clockwise from +x and between -180° and 180°. While the traced point is being dragged, the panel grows a row at the top, marked with a dot in the point's colour, that gives the point's coordinates. The panel sits in the margin kept around the linkage, clear of every pose it can reach. Pass another file as `./build/linkage-view path.json`.

Drag the `driver` link (the crank, drawn orange) to turn it about its fixed joint: take hold of it anywhere along its length. The other joints follow so that every link keeps its length, and the crank stops where the links can reach no further. A press right on the crank's fixed joint takes hold as well, and the crank starts to follow once the pointer has moved off the joint. The view is sized to hold every reachable pose, so it does not rescale while dragging. A linkage can be moved when each other moving joint is linked to two joints that are fixed or already placed.

A point on the coupler (the link from the crank end to the next moving joint), green to begin with, leaves a curve of its own colour behind it as the crank turns. The curve stays on screen and covers every crank position visited so far.

The point starts at the middle of the coupler. Drag it to move it along the coupler, anywhere between the two joints; the curve is redrawn as the point slides, as the path that point takes over the crank positions already visited. Dragged to within 10 px of either joint, the point snaps onto it, and is then exactly at the joint. When the point sits on the crank end, press its dot to move the point and just outside it to turn the crank.

Click the coupler itself, on a stretch clear of the dot, and a curve lands at that spot while the point stays where it is. The curve is the path that spot of the coupler takes over the crank positions already visited, drawn thinner than the point's curve and in the same colour, and it grows with the point's curve as the crank turns. Each click drops another, and a second click on the same spot adds nothing. A dropped curve has no dot and cannot be moved. A click within 10 px of a joint drops the curve on the joint. The click may be up to 10 px to either side of the coupler. Within 16 px of the crank end it takes the crank instead, and where the crank and the coupler are both in reach, as when one is folded over the other, it goes to the one whose line is nearer.

After the "Clear paths" button, a button shows the point's colour as a dot and opens a menu of six colours: green, purple, red, pink, teal and brown. Picking one recolours the point, its curve and the dropped curves at once.

The "Clear paths" button after the speed slider wipes the point's curve, removes the dropped curves and forgets the crank positions visited, so moving the point afterwards, or a new length, brings none of the old curves back. The point's curve starts again from where the crank is, and a run in progress carries on drawing it.

After the colour button there is a field for the length of each link, named by the joints it joins. Type a length and the drawing follows at every keystroke, with no Enter needed:

- The crank stays where it is and the other joints move to where the new lengths put them. If the links cannot be joined at that angle, the crank goes to the nearest angle where they can, and that is where it is from then on: the next length is worked out from there, and the crank does not go back to its earlier angle when a later length would allow it. Since the drawing follows every keystroke, a number typed digit by digit can move the crank on the way: 70 typed over a length of 68 passes through 7, and if the links can only be joined with 7 at another crank angle, the crank is left at that angle.
- A length the links can only just be joined with is drawn too, at the one crank angle that allows it, with the links stretched out in line: the crank-rocker with C–D at 2 lies flat along its frame. The crank cannot be turned from there until a length gives it room, so 2.5 typed in that field is drawn at 2 on the way, and at 2.5 with the crank still along the frame.
- Each curve is redrawn as the new linkage's path over the crank positions already visited, as far as the crank can still reach them, and the view is sized again for the new linkage's reach.
- A length that will not do (not a number above zero, or one the links cannot be joined with at any crank angle) turns its field red, a line under the caption says what is wrong, and the drawing keeps the last lengths that worked. The other fields go on working meanwhile. A field with nothing in it yet is just waiting.
- The Up and Down keys step the length in the field by 0.1, and by 1 with Shift held, and the drawing follows as it does for a length typed. The step is taken from the number in the field, or from the length drawn when the field holds none, and keeps its decimal places: Up on 50.99 gives 51.09. A step that would leave nothing above zero is not taken.
- Escape puts a field back to the length drawn, and so does leaving it empty.
- The link between two fixed joints is changed by moving one of them along it, the crank's own pivot only if the other cannot move. Where fixed joints brace each other, so that neither end is free to move, the field is greyed out.
- The fields sit beside the buttons while the window is wide enough for all of them. In a narrower window, such as the one the viewer opens with, they drop to a row of their own under the buttons, and go back up when the window is widened. When there are more fields than fit across the window even so, that row scrolls sideways. A field keeps the focus and what was typed in it as it moves.

The lengths are kept by saving the linkage from the File menu.

The "Run crank" toggle turns the crank by itself, at the speed set on the slider beside it: 45° a second to begin with, and anywhere from 5° to 360° a second. The speed is written next to the slider. Moving the slider changes the speed of a run in progress at once, and the setting stays as it is when a fixture is picked or a file is opened; it is not saved in a file. With the slider in focus, the arrow keys change the speed by 5° a second. When the crank reaches a limit it stops there, and the toggle stays lit for 0.6 seconds before it switches itself off, so that the stop can be seen; the next run goes back the other way. Switching the toggle off or taking hold of the crank in that time puts it out at once. A crank with no limits runs until the toggle is switched off. Switching it off partway, or taking hold of the crank, stops the run, and the next one carries on the same way. The traced point can be moved during a run: while it is held it stays at the spot on the coupler nearest the pointer, sliding along as the coupler moves under it.

### Fixtures

The Fixtures menu lists the two fixtures, Four-bar (Ctrl+1) and Crank-rocker (Ctrl+2), and marks the one on show. Neither is marked while the linkage on show is a file's.

- Picking a fixture loads it from its file, in place of the linkage on show: the joints where the file has them, the traced point at its starting place and no curves. Nothing of the linkage it replaces is kept, so the crank's angle, the lengths typed and the curves drawn are gone unless they were saved.
- Picking the fixture already on show loads it again, which puts it back as its file has it.
- A run in progress stops.
- Each fixture is drawn at the scale that fits its own reach, so the two are not at quite the same scale or place in the window.
- The fixtures are looked for where `make run` starts the viewer, in `fixtures/`.

### Saving and opening

The File menu has Open (Ctrl+O), Save (Ctrl+S), Save As (Shift+Ctrl+S) and Quit (Ctrl+Q).

Save writes the linkage as it is drawn: the joints where they are now, so the lengths typed and the crank's angle go with them, and the traced point with where it sits on the coupler, its colour and its curve, and the dropped curves. Open shows a file in place of the linkage on show, and one that was saved comes back as it was, curves included. In a window of the same size it is drawn at the same scale and place too, pixel for pixel, so the same drag of the point along the coupler puts the point, and its curve, where it put them before. A file with no traced point in it, such as the fixture, opens with the point at its starting place.

- Save writes to the file that was opened or last saved to. A fixture, whether it is the one that `make run` shows when no file is given or one picked from the Fixtures menu, is not written over: the first Save asks for a name, as Save As does. Once saved, the linkage on show is that file's.
- Nothing asks before a linkage that has not been saved is replaced by Open or by a fixture, or before Quit.
- A fixture's file passed on the command line or brought in by Open is a file like any other, and Save writes over it.
- A file that cannot be read, or whose traced point is not in a colour from the menu, is refused with a message, and the linkage on show stays.
- A file with more than one traced point in it opens with the first of them. The others are left out, and Save writes the file without them.

A saved file is a linkage file like the fixture, with three members more:

```json
"lengths": [25, 50.99019513592785, 33.54101966249684, 80],
"counterclockwise": [["B", "D", "C"]],
"traces": {
  "crank": 70.2,
  "drawn": [25.0, 70.2],
  "visited": [25.0, 70.2],
  "ends": [[22.6, 10.6, 71.1, 26.3], [22.5, 10.7, 71.1, 26.4]],
  "points": [
    {"along": 0.5, "color": "green", "path": [[40, 25], [39.9, 25.1]]}
  ],
  "curves": [
    {"along": 0.8, "path": [[55, 28], [54.9, 28.1]]}
  ]
}
```

- `lengths` gives the length of each link, in the order of `links`. With the crank against a limit the links lie in line, and the distances between the joints give their lengths less closely than the limit depends on them, so a linkage opened from the joints alone would stop a hair further on, short of which its curves would end. A length is taken when it is the distance between the link's joints to within one part in a million of the longest link. One that is not is passed over for the distance, so joints moved by hand in the file have their way, and a file with no `lengths`, such as the fixture, takes every length from its joints.
- `counterclockwise` says which way the linkage is put together: going from B to D and on to C turns counter-clockwise. It is only looked at when the pose has C on the line from B to D, as it is with the crank against a limit, where the coordinates cannot say.
- `crank` is the crank's angle in degrees, `drawn` the crank angles the curves cover and `visited` the ones the crank has been turned to, which is more than `drawn` only after a change of lengths has put some of them out of reach.
- `ends` is where the two ends of the coupler were at each crank angle the curves cover, from the lowest angle to the highest: the crank end's x and y, then the other end's. The curves come back from these as they were saved, point for point: each is its spot of the coupler at every one of them, and so is the curve of a point moved along the coupler afterwards. They are taken as they are. `ends` changed by hand changes the curves, and a file whose joints or lengths have been changed by hand still opens with the curves it was saved with, until Clear paths or a length typed draws them afresh.
- A file with `traces` but no `ends`, as files were once saved, has its curves drawn again by turning the linkage through the `drawn` angles: the same curves, with their points at other crank angles.
- `along` is how far along the coupler the point sits, from 0 at the crank end to 1.
- `curves` lists the dropped curves, each with how far `along` the coupler its spot is. A file with none dropped leaves it out.
- `path` is the curve, in the file's coordinates, for other programs to draw. The viewer does not read it, so editing `path` by hand changes nothing.

`make test` runs the kinematics, link length, length field text, trace, file and motor tests.

The Linux desktop environment has GTK 3, Cairo and SDL2 development files. Xvfb and xdotool are installed for headless interaction tests.
