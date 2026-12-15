# Scan to model

> **Status: being built.** The design below is agreed. Built so far: the building blocks (`cloud/query.rs`, `cloud/fit.rs`),
> `measure` in 3D, `scan_levels` and `scan_walls` (straight walls; `scan_model.rs`), `scan_roofs` (`scan_model/roofs.rs`),
> `scan_accept`, and the desktop's Scan to Model window in its first form (below, *The desktop today*). The rest is still the plan, and this page changes as each part
> lands.

A point cloud of an existing building becomes walls, floors, ceilings, doors and windows. The user reviews each one before it
counts. This is assisted modelling, not a one-button conversion. No tool, commercial or open, models a real building
unattended; the aim is to do the tedious 80% and make the remaining 20% quick to check and fix.

## What is realistic

| Recognised | How well | Notes |
|---|---|---|
| Storeys: floor and ceiling heights | Reliably | Peaks in a histogram of the heights of horizontal points |
| Straight vertical walls | Well on a clean interior scan | Lines in a horizontal slice above the furniture |
| Wall thickness | Where both faces were scanned | Paired parallel faces; one face only gives a typical type, flagged |
| Floors and ceilings | Well | From the walls (`floor` with no boundary) and the storey heights |
| Doors | Fairly | Gaps in a wall's face that reach the floor |
| Windows | Partly | Glass returns no points, and sills, curtains and radiators confuse the edges |
| Curved walls | Later | Arcs fitted to the slice, after straight walls work |
| Columns | Later | Small closed outlines in the slice |
| Beams, stairs, MEP, ornament | Not planned | Left to manual modelling over the cloud |

The recognition is **classical geometry, written in `bimcraft-core`**: voxel thinning, normals by PCA, RANSAC and region
growing for planes and lines, rasters of slices and faces. These are public, long-known methods.

- **No C++ libraries.** PCL, Open3D, CloudCompare and PDAL would break the pure-Rust core, and CloudCompare is GPL.
- **No machine-learned segmentation for now.**
  - There is no mature Rust runtime with models for point clouds.
  - The usual training sets (S3DIS, ScanNet) are licensed for non-commercial use.
  - Results would differ between runs and be hard to test.

## The engine: commands

Everything is a command, so the desktop, scripts, MCP agents and the assistant all drive the same steps. Each command
**proposes** by default: it returns JSON and changes nothing. `apply: true` builds what it proposed, as one undo step.

- **`scan_levels {cloud, apply?}`.** Finds storeys, each with a floor elevation, a ceiling height and a confidence. Applying creates or moves `level`s.
  **How `scan_levels` decides** (`scan_model.rs`):
  - **Level surfaces.** Points lying level (normal within 18° of up, on a flat patch) make a histogram of heights. Its peaks
    are surfaces of 10 m² or more (`min_area`); two peaks less than 200 mm apart over the same squares of plan are one.
  - **Floor or ceiling.** In the squares a surface fills, a floor has things just over it (walls, furniture) and the
    solid slab under it; a ceiling the other way round.
  - **What stays unclear,** the neighbours decide: a slab's two faces lie close, a room's a storey apart.
  - **Storeys.** Each floor gets the ceiling 1.8–8 m over it that covers most of it. A floor with no level ceiling over it
    is still a storey's where the scan shows something over 60% of its squares from 0.7 m to 8 m over it (`COVERED`): an
    attic under its sloping roof, its ceiling none. Else it is a roof where a ceiling lies under it, and the ground,
    open to the sky, where none does. A smaller floor inside another's storey (a landing, a stage) is no storey of its own.
  - **Wings.** Storeys side by side in plan (neither over a third of the other) whose floors lie less than 1.8 m apart
    are one storey's wings, their floors a step apart: one storey at the larger's floor, its reasons saying how much
    higher or lower each other wing is and how large; the floors step finds each room's floor at its own height.
  - **On an attic scan** (a fourth storey under a large pitched roof round a courtyard, 4.1 million points), it found
    nothing before these two rules: its floors had no level ceiling, so they were the ground. Now it finds the attic at
    181 mm, its wing of 151 m² 309 mm higher, and the loft over its rooms at 3000 mm.
  - **On the test scan** (1.4 billion points, two storeys, a single-storey annex, sloping ground), it reads 2.6 million
    points at 50 mm and finds both storeys in about 4 s.
- **`scan_walls {cloud, level, band?, min_length?, directions?, apply?}`.**
  - Slices the band above the level (by default 0.8–1.6 m, over most furniture) and finds wall faces.
  - Pairs the faces into walls, each with an axis, a thickness, a base and a top, and joins them at corners.
  - Returns a proposal with a confidence and its reasons for each wall: "one face only", "short", "crosses a door gap".
  - Applying makes a wall type for each thickness (rounded, reused if one exists) and the walls.
  **How `scan_walls` decides** (`scan_model.rs`):
  - **Where it looks.** Faces are looked for between the doors' heads and the ceiling (2150 mm over the level to 100 under
    the ceiling `scan_levels` finds). There walls run unbroken over doors and windows, and over most furniture.
  - **Faces.** Points standing upright on flat faces give the walls' directions (up to six, from a histogram of their
    normals, each holding a twentieth of the points at least: an old house's wings may be turned a dozen degrees to each
    other, each with its own pair). Along each direction, the peaks of where the points lie across it are faces.
  - **Breaks.** A face breaks where its points stop for 300 mm, unless the sill under a window bridges the break, seen
    300–700 mm over the level.
  - **Pairs.** Two faces 40–700 mm apart, running together over half the shorter, with nothing scanned between them, are a
    wall: the longest together first. Something scanned between them still makes a wall when they are at most 450 mm apart
    and run together 1.5 m at least (a facade's window recesses hold blinds' boxes, frames and glass): less sure, with why.
    Old masonry up to 1.8 m thick pairs too, its faces together 0.8 m at least (its doors and vaults' springs break them),
    with nothing scanned between them farther than 100 mm in from either (hand-plastered faces stray), and no floor seen
    from 300 mm under the storey's floor to 650 over it (old floors step) in their middle third over more of their length than doors take: a corridor's two sides have
    their floor between. Pairs with nothing between go first. Two faces don't pair when one runs on down under the band (along half of it) and the other hangs
    (along a fifth at most): a wall's face, or a glazed front's, beside a lowered ceiling's step or a beam's side.
  - **Slanted walls** (`scan_model/slanted.rs`): an attic's wall under the roof, upright from its floor to a knee height and
    leaning on into the room up to a ceiling, which the band, looking for upright faces, passes by.
    - Points whose faces lean 15°–60° from upright and hang over the room grow into regions, neighbour to neighbour (within
      120 mm, their normals within 10°, each on the other's tangent plane within 25 mm): a lining and the roof behind it,
      parallel, stay apart. Each region rising 500 mm at least and 1.5 m long at least is a plane.
    - It is a lining only where a ceiling meets its top: level points from its top edge on into the room, within 150 mm of
      its height. The roof's own underside, cut short by its rafters or a brace, meets none, and goes.
    - Its knee wall: the upright points on its foot's line (within 80 mm, facing along its normal), unbroken from its foot
      down (but a step's gap) to 300 mm at least, down to the floor when they reach within 200 mm of it. Then it `bend`s at
      its foot. The floor is the room's in front of it: the lowest height of level points within a metre in front holding
      30% of the most any height holds, as a wing's attic stands a step over the storey's floor. Where, under what was seen
      of the knee wall, something stands in front of it all the way down (a cupboard, stored boards: upright points facing
      the room within a metre), the knee wall was hidden, not missing, and goes down to the floor, saying so.
    - Proposed seen from one side, its thickness a guess, its `from` and `to` its inner face's line, the room on its right,
      with `slant` (degrees, leaning in: negative), `bottom`, `bend` and `top` (elevations). `scan_accept` builds the knee
      wall upright from `bottom` to `bend` and a slanted wall on it to `top` (Revit's Cross-Section Slanted), both on the
      inner face's line (`location: interior-finish`). Check with the Assistant looks at each across a section.
  - **Where the finder fell short.** `scan_walls` lists as `unexplained` the places whose upright faces in the band no wall
    or column it proposed explains (more than 150 mm from each): the points joined in 250 mm cells, a place 600 mm across and
    40 points at least, one wider than 6 m in tiles of 5 m, each boxed 500 mm round, the twelve with most points. `scan_look`
    lists those its picture reaches into. They are for a closer look, the assistant's (below).
  - **A wall laid along a line** (`scan_fit`, `scan_model/fitted.rs`): where a person or the assistant saw a wall the finder
    missed, a line drawn roughly along it is laid on the scan. The upright points within 2 m of it in the band are read; the
    faces turned within 20° of it, within 700 mm across, are found as the finder finds them, and the pair nearest the line
    with nothing between (40 to 1200 mm apart) is the wall, else the face nearest it with the wall behind it. Clutter's
    normals pull the direction off: it is turned to the normals on the face picked, and picked again. A face's pieces on its
    line, broken by pipes in front, are joined across breaks up to 1.5 m. Its ends are the faces', not the line's. It
    proposes; `scan_accept` builds.
  - **Seen from one side.** A face left alone is a wall seen from one side, its body behind the face, away from the room
    it was scanned from. Which side that is, in order:
    - a parallel face 40–700 mm away, beside it for 300 mm at least with nothing between, is its other face, seen along
      part of it only: the wall lies between them, as thick as they are apart;
    - failing a face, the points: when on one side only each stretch's nearest point lines up 40–700 mm away along 30% of
      it at least, with nothing nearer, that is its other face (no scanner sees into a wall; a room has things anywhere);
    - a face that runs on down past the floor (60–400 mm under it, along 30% of it at least) is an outer wall's outside:
      the room it was seen from is outdoors, the side the storey's floor is clearly not under;
    - else the side more was scanned on near it, the wall as thick as the walls it meets.
  - **What is kept.** A wall stands inside the storey, or beside it: its axis or a point just past either face lies over
    the floor or under the storey's ceiling, as an outer wall's inner side does. The ceiling counts for a strip whose floor
    lies lower or wasn't scanned (on the test scan, a strip 1.4 m wide along an outer wall, which was left out
    before); its ends off the floor are cut off (a face run on over a gap to a
    post or a fence outdoors). One seen from one side is a metre long at least, and its points are not faint: where the
    scan has intensities, a face whose points' middle intensity is under a third of the wall faces' is glass, or what a
    pane of glass mirrors (on the test scan, a ghost wall behind the arcade's shop windows), and is left out. Of two
    overlapping walls, the one read in the band, then the one seen from both sides, then the one with more points, is kept.
    One seen from one side that a wall of two faces runs on through, past its line by 300 mm on both sides and away from
    its ends, is the front of what stands against a wall (tall cupboards or a boxing on both sides of a partition): a wall's
    face would have stopped the partition. It is left out (on the test scan, two such fronts by the courtyard wall).
    A wall's tallest face stands through 300 mm of the band at least (two thirds of a lower band), its points' heights
    counted in steps of 50 mm: one only a step high is a stair's riser or a shelf's edge, and is left out (on the test
    scan, a riser of the flight up to the first floor, under the stairs).
    One seen from one side whose face stands before a wall of two faces, parallel and nearer it than 600 mm (no passage
    between them), along it all its length, is what hangs or stands before the wall (a curtain, a blind, a screen, a
    cupboard), and is left out (on the test scan, a blind before a window and a hanging screen behind a sofa).
  - **Under a window.** Where the band sees only a window's glass (a faint face, longer than a window the sill bridges),
    the wall it stands in is read under it, in the sill's band (300–700 mm): two lines of faces a wall's thickness apart
    with the glass between them, each along half the glass at least, its pieces broken by radiators or cupboards counted
    together. The wall runs as far as the glass, cut where a wall read in the band runs on along its line, and is less
    sure ("its band is a window's glass").
  - **On pillars.** Under the band, from 1.2 m (over planters, benches and parapets) to its foot, a wall stands on something
    but for its windows and doors; a wall seen from one side is looked at only at its face. One open there for more than
    85% of its length stands on nothing: a beam's side or a lowered ceiling's edge, left out. One open for more than half
    is a beam or a lintel on pillars or posts (the test scan's arcade): it is cut where it is open for more than 1.5 m;
    a piece under a metre long is left out as a pillar, and one still open for over half its own length as a beam
    (`dropped`). Each wall's `open` says how much of it stands on nothing.
  - **Ends.** Each end is joined to the axis of the wall it runs into, within half its thickness and 400 mm. At a corner,
    where the other wall ends too, an end is lengthened to it from as far as a metre (a face in shadow, or hidden by what
    stands in the corner), never cut back; one read under a window ends at its jamb.
  - **Columns.** What stands both under the band (from 1.2 m) and in it, in cells of 50 mm, gathered where they lie within
    two cells, is a column when it stands on the floor too (half its cells seen 300–700 mm over the level, so a lamp or a sign
    hanging into the band is not one), is 150–1500 mm each way, at most three times longer than wide, seen on two sides at least
    (a third of each side, or of a round one's eighths), over the floor and in no proposed wall nor against one (a pier, a
    wall's end, shelves or a curtain by a wall are the wall's). But a wall that ends in it ran on along its face, the
    pillar's face in line with the wall's (the arcade's corner pillar): that pillar is a column, and the wall is cut back
    to its face. It is measured square to the walls' first direction, and round when a circle round its middle fits its points
    closer than half as far as the rectangle's sides do. Seen on fewer than all sides, it is less sure: its size is what was
    seen. A cabinet stops short of the band; the arcade's pillars, which the beam over them leaves out as walls, come back
    as columns. On the test scan's ground floor it finds six: four of the arcade's pillars (its corner one too), a post on
    the street and one by a stool, the last two for review to drop. `scan_accept {columns}` builds each of a column type as wide (`Scan 400 x 400`, `Scan Ø300`, or one of the
    project's within 3 mm).
  - **On the test scan's ground floor** (two blocks, about 400 m² together), it reads 20 mm apart and proposes 54 walls in
    about 12 s, 47 of them seen from both sides, 15 less sure than 80%. Tuned by sections across each doubtful wall against
    the scan: the exterior walls and partitions are right, those seen from one side lie behind their faces, and none runs
    out of the building. The shop fronts along the arcade are a wall about 360 mm thick with
    windows high in it: the band runs through their frames, so it comes out less sure (something scanned in it). Still to judge in review: a few walls by a lowered ceiling's edge, and a beam's piece in the
    arcade. `dropped` lists what was left out and why, for tuning.
- **`scan_accept {levels?, replace_levels?, renumber?, walls?, level?, height?}`.** Builds what a review kept, without reading
  the scan again: a level at each elevation where none stands. With `replace_levels` the project's other levels go, but for
  those something stands on (`kept`, each with why); a scan on one moves to the new level nearest, staying where it is. Every
  level named by number and each new one is numbered again from the lowest up among all the levels (`renumber`, on by
  default); a level the user named keeps its name. And each wall (`from`, `to`, `thickness`) on `level`, `height` tall, of a wall type as
  thick, and each of `roofs` (each as `scan_roofs` replies it) as `scan_roofs` with `apply` builds it, all in one step. The
  desktop's window builds through it.
- **Existing.** What `scan_accept` and `scan_walls` or `scan_roofs` with `apply` build stood before the work: in a project of
  two phases or more each wall, column and roof is given the status existing, as the renovation palette gives it (made in
  the phase before the last), whatever phase is drawn, so new construction is drawn over the survey and a comparative view
  tells them apart. `existing: false` builds them in the phase drawn.
- **Walls attached.** A roof `scan_accept` or `scan_roofs {apply}` builds takes the tops of the walls under it that reach up
  to it, as Attach Top does: the roof over a wall's axis but for a tenth at either end (where an outer wall meets the eaves),
  the wall's top within 500 mm of the underside where
  they are nearest, and more than 50 mm under it somewhere (`ATTACH_REACH`, `ATTACH_GAP`). So a gable's end and a wall
  across from eave to eave rise into the roof, the eaves (already meeting it) and a partition well under the slope are left,
  and a wall poking up through it is cut back to it. The reply lists them in `attached`; `attach: false` leaves them, and the
  desktop's Roofs step has the box. A wall already attached, curved, with an edited profile or in a curtain wall's cell is left.
- <a id="roofs"></a>**`scan_roofs {cloud, spacing?, min_area?, apply?}`.** Finds the roofs over the whole scan.
  **How `scan_roofs` decides** (`scan_model/roofs.rs`):
  - **The top seen from above.** The highest point in each 100 mm cell of plan. The ground is the 2nd percentile of the
    tops; a cell 2.2 m over it whose top faces up (its 3×3 neighbours' plane within 15 mm, sloping under 70°) may be a roof.
  - **Planes.** Cells grow into planes from the flattest seeds (normals within 10°, heights within 60 mm of the plane,
    refitted as it grows); a plane of under `min_area` (2 m²), or a strip with few cells two cells inside it all round (a
    gutter, a ridge's capping, an eave's edge), is left out.
  - **Roofs.** Two planes are one roof where their heights agree (within 150 mm) halfway between cells up to three apart,
    along three cells at least: across a ridge, a hip or a valley, whose cells are too bent for either plane.
  - **Its outline.** The roof's cells' outer edge, simplified, laid along its main directions (edges within 12° snapped,
    short ones and corners its hips cut off dropped), kept only where it stays a simple outline.
  - **Each edge** takes the slope of the plane just inside it, seen square to the edge; an edge along a plane's fall line,
    or one no plane drops to, is a gable. The eaves are the edges' heights' weighted median; the kind is flat, shed,
    gable, hip or complex.
  - **Eaves on their planes.** Each eave edge is laid on the line where the plane inside it crosses the eaves' height (if
    it runs within 25° of it and lies within 1.5 m), a short step of a ragged eave between two such pieces is left out, and
    edges on one line become one: the faces the `roof` command makes are then the scanned planes, though the eaves of a
    gable at different heights move the higher one's edge out. Kept where it fits better.
  - **Fit.** The roof its outline and slopes make, by the straight skeleton as the `roof` command builds it, is compared
    with the tops (`fit`, mm); over 150 mm, or eaves 300 mm apart, lower its confidence.
  - **One roof, folded.** A roof whose planes make no one footprint within 150 mm (wings at other heights, eaves at
    different heights, a rounded end, a dormer) is still one roof: its outline round all its cells (each plane taking the
    cells between it and its neighbours whose top it lies nearest), each corner at the height of the plane nearest it, and
    `folds`, the lines it folds along: where two planes lie side by side (within 400 mm of the line they meet along; farther,
    one steps over the other and there is no fold), the stretch of that line, ends within a metre one point (where their
    lines cross: three planes meeting), or a corner of the outline; a free end runs on to the outline within 2 m, and a
    fold is cut to the parts inside the outline.
  - **Plane by plane,** where its outline can't be read so: each plane a roof of its own, with the roof's `group` and
    `group_kind`. Its outline is its cells' hull where that covers at most a third more (a roof's plane is nearly always
    convex, so what bit into its edge doesn't), else their outline, laid along its directions and those of the lines it
    meets its neighbours along, with 12 edges at most; an edge with a neighbour beyond it moved onto the line they meet
    along, its lowest edge along its level line its eave, the others gables; narrower than 300 mm on average, a sliver,
    left out.
  - **Terraces.** A flat roof against a higher roof's side (its outline within a metre of the other's, its top a metre or
    more under the other's eaves), 60 m² at most and at most half the other, may be a terrace, a balcony or a canopy as well
    as a lower roof: its confidence is cut to 0.6, with the reason, so review sees it first. A larger one is a lower
    building's roof.
  - **A flat plane at a slope's foot.** A flat plane is one roof with a sloping one only at its top, the slope rising over
    where it lies (a mansard's flat top); at a slope's foot, at its eaves' height, it is a roof of its own, a terrace's or
    a lower wing's, and the slope stays whole (on the second test project a long shed roof had folded into a fan with the
    flat roof below it).
  - **Reflections.** Each roof's `lit` is its points' intensity in the middle; one under a third of the roofs' (in the
    middle) is what a pane of glass mirrors, or glass, and is left out, listed in `dropped` with why. A scan without
    intensities keeps every roof. On the second test project it leaves out 3 (11 to 29 against the roofs' 120): a long strip
    standing alone in a yard and two small pieces by the hall.
  - **Falls and spikes.** A flat roof's planes falling to its drains (each under 5°) are one flat roof, built level at their
    middle, while its top falls 600 mm at most. An outline's corner turning back sharper than 20° (a finger of cells out of
    the roof, a slit into it) is left out, after simplifying and after laying it along its directions.
  - <a id="attic"></a>**An attic under it.** Where the scan was taken inside the attic, the roof's lining (plasterboard under
    the rafters) shows how thick the roof is: in each of the roof's cells sloping 10° or more, the nearest surface 80 mm to
    1 m under the plane its top makes there (tiles and battens lie nearer), three points within 20 mm together, its depth
    taken square to the slope; the median over the roof, where a quarter of its sloping cells show it and half of them
    agree within 30 mm, is its `thickness` (`undersides`, `LINING_*`). Built, it is of a roof type as thick (the project's
    within 3 mm, else `Scan roof <thickness>`), its offset set so its top still lies at the scan's eaves, so its underside
    is where the lining is and Check measures the lining against it. A flat roof's underside is a ceiling's, found by
    `scan_ceilings`. The lining is no wall: a face is a wall's only where its normal lies within about 15° of level
    (`STANDS`), and a roof's slope of 15° or more takes it out. Knee walls are walls, found with the storey's, and their
    tops are attached to the roof over them as every wall's is. On the first test project the roofs are flat but for a
    shed of 7 m² whose lining the scan doesn't show: every roof keeps the default type.
  - **Building it.** A roof by footprint of the project's roof type on the highest level a metre under the eaves, its
    `offset` set so its top lies at the scan's eaves, the slopes per edge and the gables as found; a flat one flat. A
    folded roof (or a plane on its own) is a flat roof whose corners are raised to its `heights` and which folds along its
    `folds` (`edit_shape`): the `roof` command's slopes can't make such a roof, nor reach every part of an outline a plane
    covers. Where a shape is refused (folds crossing), its corners alone are raised, else it stays flat, so one roof never
    stops the others being built.
  - **Pitched sheds.** A plane on its own whose eave edge it falls square to, its corners within 30 mm of the footprint roof
    sloping on that edge alone (`PITCHED`), is marked `pitched`: built so, its pitch then edited edge by edge as any roof
    by footprint, with its `heights` kept for where the model can't slope it so (a notch in its eave the slope doesn't
    reach behind), when it is built flat by them instead. On the second test project 10 of its 13 sheds are pitched, 9
    built so.
  - **On the first test project** (one scan of a block of two flat-roofed buildings, 1.4 billion points), it reads 137,000
    cells in under three minutes and finds 4 roofs: the two buildings' flat roofs (338 and 154 m², the larger falling to its
    drains), a lower one and a shed, all sure. Their outlines still follow the parapets' notches.
  - **On the second test project** (two scans of a town block: gable, hip, shed and flat roofs and a hall with a rounded
    hip end), it reads 180,000 cells in about a second and finds 22 roofs on one scan, each one element. The hall is one
    roof folding along its ridge and hips, its rounded end a fan of folds; the small roofs, sheds and flat roofs have clean
    outlines. Still to judge in review: flat pieces that are terraces and canopies, and a few faces that fold slightly
    where a corner took the height of a neighbouring plane.
- <a id="floors"></a>**`scan_floors {cloud, level?, spacing?, apply?, existing?}`.** The floors a scan shows on the levels
  walls stand on (`scan_model/floors.rs`), after the walls are built.
  - **What the walls close in.** Each level's walls rastered in 100 mm cells as thick as they are, gaps up to 1.2 m closed
    (`SHUT`: doors, a wall not found); what the outside can't reach is closed in, and each piece of walls and what they
    close in is a floor's candidate, 2 m² at least (`LEAST`).
  - **Its height, room by room.** The scan read within 300 mm of the level (`NEAR_LEVEL`), so a level a little off the floor
    the scan shows still finds it. Each room the walls close in has its floor's height: the highest of the 10 mm bins
    (three together) holding half the fullest's points at least, so not the ceiling of the storey under it, from 20 points
    (`SHOWN_LEAST`). Rooms side by side within 30 mm (`SAME`: tiles beside boards) are one floor; rooms at heights further
    apart are floors of their own, each built at its height (`offset`), meeting on the middle of the wall between them, as
    Revit models a step in a storey: an offset from the level, not a level of its own (a storey half a storey apart is a
    level, which `scan_levels` finds). A room the scan shows no floor in, or a part under 2 m², joins the floor beside it
    nearest its height (the longest border on a tie). Its points within 60 mm of its height (`BAND`) are what it is seen by.
  - **A sloped floor.** In each floor's rooms, each 100 mm cell's top (the highest of its points' heights together, 30 mm
    apart at most, holding a third of them); a plane fitted through them by least squares, what lies off it (furniture,
    the storey under it through a well) left out and the plane fitted again, five times. Where it rises from 1 in 100 to
    1 in 5 (`SLOPE_LEAST`, `SLOPE_MOST`), 30 mm at least across the floor, with 70% of the cells within 15 mm of it
    (`PLANE_FIT`, `PLANE_SHARE`), the floor is built sloped: `slope` degrees along `arrow`, from its tail at its lowest
    edge to its highest, its `offset` the height at the tail, seen within 60 mm of the plane. An old floor uneven by a
    few mm, or one falling to a drain from every side, is built flat: what it is off the scan the Check step shows.
  - **Where the scan shows it.** A candidate the scan shows a floor over 15% of (`SEEN`) is proposed, sure from 50%. The
    street outside, at the same height, is no floor: the walls close none of it in.
  - **Its outline** along the walls' outer faces: the cells' outline simplified (150 mm, then 300 and 600 where laid along
    the walls it crosses itself) and laid along the walls' directions (the longest's first), as a roof's is.
  - **None where one stands.** A floor of the level over half of it, or a roof's underside from 600 under the level to 300
    over it (the roof's deck the top storey's walls close in), and it is left out.
  - **Building them.** `apply`, or `scan_accept {floors}` with the review's: a floor of the default type on its level, its
    top at its height, existing as the rest.
  - **On the first test project**, over the walls found on its four levels: three floors in under half a second, two on the
    raised ground floor (181 and 311 m², 14 and 10 corners) and one on the upper (159 m²), each along the walls' outer
    faces. The level at the street has walls but no floor seen inside, the third a roof over it.
    With the floor's height read room by room, its raised ground floor's rooms (1276 to 1304) and its attic's (4797 and
    4803) stay one floor each: they are within a finish of each other.
    No floor of it slopes.
  - Still to come: a floor falling to a drain as a floor with shape points, and a slab's thickness where both its faces
    were scanned.
- <a id="ceilings"></a>**`scan_ceilings {cloud, level?, spacing?, apply?, existing?, again?}`.** The ceilings a scan shows
  over the rooms each level's walls close in (`scan_model/ceilings.rs`), after the walls are built.
  - **The rooms.** The walls rastered as for floors (100 mm cells, gaps up to 1.2 m closed), and each piece of what they
    close in, the walls themselves left out, is a room, 2 m² at least: a floor runs under the walls, a ceiling stops at them.
  - **Its height.** The scan read from 1.8 m over the level to 100 mm over the next (6 m where none stands over it); in each
    room the lowest of the 10 mm bins (three together) holding half the fullest's points at least (`BROAD`): a suspended
    ceiling, not the slab seen between its panels, nor the next storey's floor over it.
  - **Where the scan shows it.** Over 20% of the room at least (`SEEN`), sure from 60%.
  - **Building them.** `apply`, or `scan_accept {ceilings}` with the review's: Ceiling clicked at the room's middle (`at`,
    the cell farthest from its edge), so out to the walls' faces as the model draws them, its underside at the height
    found; along the room's outline (`boundary`) where the click finds no room. None is proposed where a ceiling of the level
    stands over the room's middle, unless `again`.
  - **On the first test project**, in the whole building: 13 ceilings, 11 over the raised ground floor's rooms at 3.13 to
    3.16 m (2 to 54 m²) and 2 over the next at 2.95 m, all sure; the upper storey under the pitched roofs shows none flat.
- <a id="stairs"></a>**`scan_stairs {cloud, level?, spacing?, apply?, existing?, again?}`.** The stairs between each
  level and the next, and the wells over them (`scan_model/stairs.rs`), after the walls are built (2 m round them read).
  - **Treads.** In 100 mm cells, the 30 mm layers holding enough points spread over the cell (a riser's or a wall's points,
    on a line, don't), joined with their neighbours within 25 mm into level surfaces of 0.06 to 8 m².
  - **Climbing.** Surfaces a riser apart (100 to 230 mm, within two cells of each other) chained lowest first: for each
    riser a stair may have (5 mm apart) the longest chain within 25 mm of it, then the one scoring best by its surfaces
    less as its risers differ from their middle, so a riser letting a stray surface or two in loses. Four at least; a
    tread's middle within 700 mm of the next unless one is as big as a landing. Each stair found takes its surfaces out and
    the search goes on.
  - **The floors by its ends.** A surface as big as a landing near the upper level (0.8 m², within 400 mm) is the floor the
    stair reaches, and it ends there; else the fullest height a riser or two over its top tread, within 800 mm; under its
    first likewise. A storey in parts at different heights has its stair from the floor it starts on to the one it
    reaches: `base_offset` and `top_offset` against the levels.
  - **Its layout,** as Stair takes it: a surface 1.8 times a tread's area is a landing (`at` the risers under it), the
    flights either side of it saying its turn (0, ±90, ±180; left positive); each flight's direction and going from its
    treads' middles, its width from theirs across, its first riser half a going before its first tread (a going more for
    each tread missed under it), as many risers as the floors' heights apart make of the risers measured.
  - **The well.** Over the box round its surfaces, the slices along it and across it where the floor over it mostly
    doesn't show, where the floor shows over a fifth of the metre round it at least: built as a shaft through that
    floor (500 mm under and over it), so the floor built round it is cut.
  - **How sure:** the treads seen of those it has (sure from 60%), less where its risers measure other than the floors
    apart make them, or no well shows over it.
  - None is proposed where a stair of the level stands over the middle of it, unless `again`.
  - **The chain's ends.** A surface at either end under half a tread's area is a stray one (a sill, a box) and goes; laid
    out, the chain grows at its ends by a surface a riser up or down where the next tread would be (within 0.6 of a
    going), so a stray surface that took a tread's place in the search gives it back. Flights' directions and goings are
    fitted through all their treads' middles against how many risers up each is, so one stray middle or a tread missed
    turns them little.
  - **On the first test project**, in the whole building (26 s): both its stairs, sure and built with their wells. The
    lower from the raised ground floor (1287) to the upper floor round its top (2981, though the upper level is at 3000
    and another part of that storey at 3274): 11 risers of 154, going 300, 1.6 m wide, along the building's 33°. The upper,
    to the attic, 11 risers of 163 the other way. Four less sure proposals (a third to a half of their treads seen) are
    left to review. Rounding the scan's points to the millimetre changed the lower stair's chain before the ends were
    cleaned and grown; it no longer does.
- <a id="terrain"></a>**`scan_terrain {cloud, spacing?, apply?}`.** Finds the ground over the whole scan, as survey points
  a toposolid takes (`scan_model/terrain.rs`).
  - Each 500 mm cell's lowest point (`GROUND_CELL`), read in the same pass as each 100 mm cell's top.
  - **Under roofs.** The roofs `scan_roofs` would find are found from those tops; a cell under one whose lowest point is
    within a metre of the roof's top (nothing seen under it) is left out, however wide the roof: the slope alone would take
    the middle of a wide flat roof for ground. A floor seen under a roof (a scan inside) stays.
  - **Over the ground.** The rest's lowest ground: each cell's height less 0.3 times the distance from it (`SLOPE`), the
    lowest over every cell, swept over the grid twice as a chamfer distance is, so with no reach to tune. A cell more than
    300 mm over that (`STEP`: a car, a tree's crown, a wall's top) is left out; ground rising steeper than 0.3 loses its
    upper cells.
  - **Survey points.** The ground thinned to cells 1 m wide (`POINT_CELL`), wider by a quarter until there are at most 1500
    (`MOST_POINTS`, under the 2000 a toposolid's shape holds), each the point at its cell's median height; round them the
    convex hull of their cells, so where the ground bends in (between two wings) the toposolid runs flat across.
  - **Building it.** `apply`, or `scan_accept {terrain}` with the review's `terrain` ({boundary, points, level}), makes a
    toposolid of the project's default type on the level nearest the ground's lowest, its flat top at the lowest point and
    its top shaped by the points, given the status existing as the others are. Its sides drop from the lowest point, so a
    pit (a cellar's steps) deepens them.
  - **On the test projects.** The first: 5,700 cells, 4,600 ground, 110 under roofs, 1,280 points over 1,540 m², the street
    rising past the block. The second: 7,300 cells, 3,000 ground, 230 under roofs and 4,100 over the ground (cars, the hall's
    parked vans, trees), 920 points over 1,920 m², in about two seconds.
- <a id="openings"></a>**`scan_openings {cloud, level?, walls?, spacing?, apply?, existing?}`.** The doors and windows a
  scan shows in the model's walls (`scan_model/openings.rs`): after the walls are built, whether found or drawn by hand.
  - Each straight wall's points (30 mm apart), within 80 mm of either face (`NEAR`), rastered over its face in 100 mm cells
    (`CELL`), each face's count apart. A face is seen where 30% of its cells hold points (`SEEN`); a cell is solid where a
    face seen holds a fifth of its usual cell (`SOLID`).
  - **A run of solid cells one cell thin** (`THIN`: a transom, a mullion, a blind's slat) stands in an opening, not round it,
    so the gaps either side are one.
  - **A gap** clear of the wall's ends and top, filling 75% of its box (`FILL`), 450 mm wide and tall at least (`LEAST`, 6 m
    at most). Its edges are in the ring of cells round it, at the dense front of the points there (a share of 15% within 30
    mm, `FRONT`): the reveals and the faces, not the glass, a frame or a blind inside it, which are sparse.
  - **A door** where it reaches the floor (150 mm, `FLOOR`) and is 1700 mm tall at least (`DOOR`; lower, it is what stood
    before the wall); **a window** otherwise, its sill over the wall's base.
  - **Less sure** with one face seen (something standing before the wall looks the same), a gap filling under 90% of its
    box, one wider than 2.5 m (`WIDE`: a passage, or what the scan didn't reach), a door reaching the wall's top.
  - Where a door or a window stands already, a gap is left out, so it runs again after a review without finding them twice.
  - **Building them.** `apply` (true, or the keys), or `scan_accept {openings}` with the review's: each a `door` or a `window`
    in its wall at its offset, of a type of its category within 20 mm of its size, else a new one (`Door 900 x 2100`), its
    sill the window's own, existing as the rest.
  - **On the first test project**, over the 234 walls found and built: 55 in a second (18 doors, 37 windows, 48 sure). The
    rooms' doors come out 760 to 820 by 1960 to 1990, the facade's windows 640 to 750 by 1470 to 1530; the doubtful are
    wide gaps at the ground floor and walls seen from one side.
- <a id="snap"></a>**`scan_snap {cloud, ids, reach?, spacing?, thickness?, apply?}`.** Snap to Scan: walls drawn or moved by
  hand put on the faces the scan shows of them (`scan_model/snap.rs`). The points round each wall, `reach` mm (200) beyond
  where its faces are drawn and 150 mm in from its ends, base and top, are counted by how far to its left they lie in 5 mm
  bins; each peak of 30 points or more is a face, a line fitted through the points within 20 mm of it (twice, the second
  time to the first line). Two faces 40 to 1500 mm apart with little between them (under 30% of the thinner face's points:
  a cupboard's front and the wall behind it have the wall's face between) are the wall's, the pair nearest where it is
  drawn, as thick as drawn within 0.6 to 1.6 times and 60 mm apart at least (a rough face's two sides are nearer); else one face, the thickness kept: the one whose points, each counting for e^(−d/150 mm) by how far d it stands from where the wall's nearer face is drawn, are most, so a cupboard or a wall's other layer that shows more but stands farther doesn't win. The wall moves across its line and turns as its faces do (up to
  5°; more, and it keeps its direction), its ends where they were along it, each end moved as Move moves one, so the walls
  joined to it stretch to keep the corner; with both faces showing it takes their thickness where it differs by 10 mm or
  more (a project's type as thick, else `Scan <thickness>`). A wall within 2 mm stays as it is (`changed: false`). A face
  seen along less than 1 m keeps the wall's direction; a wall the scan shows along less than a tenth of is left alone.
  After each end has moved, the walls snapped are set where they were found, two that meet at a corner (10° apart at
  least) ending where their new lines cross, since a neighbour snapped after a wall pulls its end with its own.
  Curved, slanted, profiled, curtain and pinned walls are skipped, with why.
  - **On the first test project**, every wall `scan_building` built moved 50 mm to its left as if drawn off by hand (115
    walls; `move` refused ten): in 9.6 s, 75 found their move within 5 mm of it and 81 ended within 15 mm of where they were; the model stands within 20 mm of
    46% of the scan again (49% before the move, 17% after it). Walls seen from one side come back as often as walls seen
    from both (76% of each within 15 mm); most of the rest end 15 to 25 mm off where `scan_building` put them, nearer
    their faces than it did, and a few were stretched tens of metres by the moves of the test itself.
- <a id="building"></a>**`scan_building {cloud, sure?, terrain?, existing?}`.** A whole building in one step, one undo: the
  storeys, each level's walls and columns (lowest first, as tall as its storey), the roofs (the walls under them attached),
  the floors, the doors and windows and the ground, each finder's proposals of `sure` confidence (0.8) built as `scan_accept`
  builds a review's, then the model measured against the scan. What it was less sure of comes back in `left` by step, as
  the finders reply it (a wall with its `level` and `height`), for a review to build with `scan_accept`; a step that fails is
  said in `errors` and the rest go on.
  - **On the first test project**, from the project with its scan alone: in 18 s, 2 levels, 129 walls on four levels (109
    less sure left), 4 roofs with 31 walls attached, 3 floors, 25 doors and windows (9 left), and the ground; the model
    stands within 300 mm of 66% of the scan, the median 20 mm.
- <a id="deviation"></a>**`scan_deviation {cloud, spacing?, reach?, sample?}`.** How far the model stands from the scan
  (`scan_model/deviation.rs`): the check after modelling, by these commands or by hand, and the measure the finders are
  tuned by.
  - The scan read 100 mm apart (`spacing`), each point's distance to the nearest triangle of the 3D scene (masses left out),
    up to 300 mm (`reach`), found through a grid of cells as wide as twice the reach; signed by the triangle's side, so more
    than 0 is a scan in front of the face (the element stands behind it).
  - **The whole:** the points measured, those with a face within reach (`coverage`), the share of those within 10, 20, 50 and
    100 mm (`bands`), their median and root mean square.
  - **Each element** the points are nearest: how many, the median distance, the mean signed, the box of its points, and `off`
    when its median is over 30 mm (`OFF`) with 100 points or more (`SEEN`).
  - **What the model lacks:** the points with nothing within reach, in 500 mm cubes of 5 points or more, joined where they
    touch, flat cubes (rising at most 100 mm) only with flat ones, so a missing floor is not one place with the walls over
    it; each `ground` (flat, on the scan's lowest), `flat` (a floor, a ceiling, a slab) or `other`, the largest 100.
  - `sample` points (20,000) with their distances, for drawing. It changes nothing, and runs ahead in the window.
  - **On the first test project**, with its storeys, walls, roofs and terrain found and built: 827,000 points in 1.1 s, 76%
    with the model near, 51% of those within 20 mm, the median 19 mm; 72 of 234 walls and 2 of 4 roofs off. Most of what it
    lacks is the floors and ceilings no step builds yet.

A proposal's items carry **stable keys**, so an agent or the review panel can say "apply walls 3, 7 and 12" (`apply: [3, 7,
12]`). Each item also carries the evidence it came from (a point count and the fitting error in mm), so the reasons can be
shown.

### Building blocks (first PR)

- `Cloud::points_in(box, spacing, most)`: points inside a box at a chosen density, read from the index or COPC through
  `lod::select` (`cloud/lod.rs`). It follows `Cloud::nearest_of_all` and honours the point cap and `Progress`.
- `cloud/fit.rs`: voxel thinning, a 3D grid for neighbours, normals, `fit_plane` (PCA, as `adaptive/geometry.rs`
  `profile_normal`), RANSAC for planes and 2D lines, and region growing.
- `measure` with `z` for 3D distances between snapped scan points.

The long commands run on a session of their own with progress and Cancel, as `rebuild_index_ahead` does
(`engine.rs`). The window takes their result back as one step.

## <a id="modelled"></a>A project modelled in part

Every finder leaves out what the model holds, so a scan can complete a project drawn by hand or brought in from elsewhere,
and running a step or the whole building twice builds nothing twice (`again: true` proposes as if nothing stood):

| Step | Left out |
|---|---|
| `scan_levels` | an elevation where a level stands: said as that `level` |
| `scan_walls` | a wall where a wall stands along it (10° at most, their bodies touching, over half the storey's height at least): `dropped` as `modelled already`; where one stands along part of it, the rest proposed (500 mm at least); a column where one stands; `modelled` lists the walls met, with `off` and `snap` (more than 20 mm off) |
| `scan_roofs` | a roof where the model's roofs stand over half of it: `modelled` lists them |
| `scan_floors` | a floor where a floor of the level or a roof's underside stands over half of it |
| `scan_ceilings` | a ceiling where one of the level stands over the room's middle |
| `scan_stairs` | a stair where one of the level stands over the middle of it |
| `scan_openings` | a gap where a door or a window stands |
| `scan_terrain` | everything, where a toposolid stands: `terrain` null, `modelled` lists them |

The pure part is `scan_model/existing.rs`: a proposal's stretches no wall covers, and a column standing where one does.
`scan_building` counts what it left out by step (`modelled`) and lists the walls modelled off the scan (`off`), or puts
them on it with `snap`. A split level's walls are not each other's: a wall covers a proposal only over half the storey's
height, so a lower storey's walls rising into a half storey beside it leave that storey's walls proposed.

- **On the first test project**, the whole building built (117 walls, 4 roofs, 3 floors, 10 doors, 15 windows, the
  ground), then 39 walls and a roof deleted and the whole building run again: in 16.5 s it built 111 walls, the roof,
  and the doors and windows the deleted walls took with them, with no wall twice; the six walls missing were left to
  review (under 80% sure this time), and the ground was left as it was.

## Where proposals live: a design option

`apply` can put what it builds into a **design option set** called "Scan to model". Each run adds an option (`option` command,
`phasing.rs`) instead of going straight into the main model, so proposed walls are real elements:

- Every existing tool edits them: move, drag an end, change type, split, join.
- The main model stays untouched until accepted. Accepting an option keeps it, and throwing it away removes it in one step.
- Views show them through the option's visibility, and nothing new is needed to draw them.

Accepting one element at a time moves it out of the option into the main model.

## The desktop: Scan to Model

A panel opened from the point cloud's context menu and from the Insert tab, with four steps in order: **Storeys → Walls →
Floors and ceilings → Openings**. Openings need the walls accepted first.

```
┌───────────────────────────────────────────────┬──────────────────────────────┐
│ Plan at the level, the cloud's slice under it │ Scan to Model  · Ground floor│
│                                               │ ① Storeys ✓  ② Walls  ③ ④    │
│  ███ accepted (model's own lines)             │ Band 800–1600  Min 300 mm    │
│  ━━━ proposed, coloured by confidence:        │ [ Find walls ]  ▓▓▓▓░ 62%    │
│      green ≥ 0.8, amber 0.5–0.8, red < 0.5    │──────────────────────────────│
│  ┄┄┄ rejected (faint, can be restored)        │ ● W12 200 mm  0.41  one face │
│                                               │ ● W07 300 mm  0.55  short    │
│  selected item: its points highlighted,       │ ● W03 150 mm  0.92           │
│  handles to drag its ends and faces           │ …  42 proposed · 18 accepted │
│                                               │ [A]ccept [R]eject [N]ext     │
│                                               │ Accept all ≥ 0.8             │
└───────────────────────────────────────────────┴──────────────────────────────┘
```

- **The list** is sorted least sure first. Each row shows the kind, the type or thickness, the confidence and its reasons, and the assistant's note if it looked.
- **Selecting a row** zooms the plan to it, highlights the points it came from, and selects the element, so its handles and Properties work.
- **Keys:**
  - A accepts, R rejects, N or Tab goes to the next undecided one, Shift+A accepts all above a threshold.
  - Ctrl+Z undoes the last decision, as any step.
- **Fixing:** drag ends and faces, or change the type in Properties. A fixed item counts as accepted.
- **Missing walls** are drawn with the ordinary Wall tool, snapping to scan points (`snap.rs`, `cloud_point`). They go into the main model.
- **A section view of the selected wall**, beside the plan, shows its face raster: it's where openings are checked.
- **Deviation:** a toggle colours the cloud by distance to the model (blue on it, red off by more than 50 mm). The panel ends
  with the summary of `scan_deviation`.

Everything the panel does is a command (`scan_*`, `option`, `modify`), so it is tested with egui_kittest like the rest, and an
agent can drive the same flow.

### The desktop today

Insert > Scan to Model (`crates/ui-egui/src/scan.rs`) is a window beside the views, so the plan stays free to pan and zoom:

- **It opens** under the ribbon over the palettes on the left, so the plan and the ribbon stay in sight. Before any step has
  run it says how to go step by step: Find, then review on the plan (A keeps, R drops, N goes on), then Create.
- **Model the Whole Building**, the window's one coloured button, over the steps, runs them in turn, each found on a thread of its own as its Find
  button would: the storeys, then each level's walls lowest first, the roofs, the floors, the ceilings, the stairs, the doors and windows and the
  ground, building what each is sure of (Shift+A, then Create) before the next, and at the end the Check. What it was less
  sure of stays in its step to review; a step that fails is said at the end and the rest go on; Cancel stops it. In a
  project modelled in part it adds only what is missing (below).
- **Each step's tab** says how it stands: `…` while it reads, `· 3` with three proposals left to review, `✓` when every
  one is decided or built (the Check once it has measured).
- **The Walls step** has **Snap Selected Walls to the Scan** (grey, with why, until walls are selected), which runs `scan_snap`
  on them in one undo step and says how many moved, how many fit already and how many it left; and, after Find Walls has
  met walls modelled more than 20 mm off the scan, **Snap N Modelled Walls Off the Scan**.
- **The scan** placed in the project, picked at the top, and five steps: **1 Storeys**, **2 Walls** (on a level picked),
  **3 Roofs** and **4 Terrain** (both over the whole scan), **5 Openings** (in the walls built), **6 Floors**, **7 Ceilings** (over the rooms the walls close in; drawn and
  reviewed as the floors are), **8 Stairs** (each its outline on its level's plan, its well dashed; its row its risers,
  width, landings and whether a well shows) and **9 Check**.
- **Find Storeys**, **Find Walls**, **Find Roofs** and **Find Terrain** read the scan on a thread of their own (`Session::propose_ahead`,
  which runs `scan_levels`, `scan_walls`, `scan_roofs` or `scan_terrain` on a session of its own and never applies), with the stage, a bar and Cancel.
- **The list** is sorted least sure first, each row with what was said of it (To review, Keep, Drop, Made), its length,
  thickness, faces and how sure the finder is ("85% sure"), and its reasons under it; the buttons say Keep (A), Drop (R),
  Next (N), Keep the Sure (Shift+A) and Keep All. The Walls step lists the columns `scan_walls` found among the
  walls, each row saying Column with its size (or Ø across), kept and built as the walls are. The Roofs step lists each roof's
  kind, area, eaves, slope, folds and confidence.
- **The plan** of the walls' level draws each proposal as thick as proposed (a column as its rectangle or its circle): blue at
  least 0.8 sure, amber from 0.5, red under; kept green, dropped faint grey, built faint green; the current one outlined and
  numbered. Picking a row, and each decision, opens that plan and centres it on the current wall.
- **The 3D view** draws them too, over its picture: each a translucent box (a round column a sixteen-sided prism) from the
  level up to the height it would be built, coloured as on the plan, the current one in the accent and numbered. While the 3D
  view is open, picking a row and each decision keep it and turn it about the current proposal, half way up it.
- **Roofs** are drawn on every plan and in the 3D view as their outlines (in 3D at their corners' heights, a roof by its
  slopes at its eaves) and their folds, coloured the same way; a click inside one (the smallest holding it) picks its row, and
  picking a row centres the plan on it, or turns the 3D view about it at its eaves.
- **The ground** is one row: its survey points, area and lowest and highest, and the cells left out under roofs and over the
  ground; every plan draws its outline and its points as dots, the 3D view its points where they are and its outline at the
  lowest. **Create Terrain** builds the toposolid with `scan_accept {terrain}`.
- **Openings** (Find Doors and Windows, `scan_openings`) lists each door or window with its size, sill, wall and confidence,
  least sure first, kept or dropped as the rest; every plan draws those in its level's walls as bars across the wall as wide
  as they are, the 3D view each as the rectangle it would cut; picking a row centres on it. **Create N Doors and Windows**
  builds the kept with `scan_accept {openings}`.
- **Floors** (Find Floors, `scan_floors`) lists each floor with its level, area, its height over the level (30 mm or more
  off it), its slope, how much of it the scan shows and its confidence; its level's plan draws its outline (a sloped
  floor's arrow up its slope), the 3D view at its height; picking a row opens its level's plan centred on
  it. **Create N Floors** builds the kept with `scan_accept {floors}`.
- **Check** (Check Against the Scan, `scan_deviation`) says how much of the scan has the model near, its middle distance and
  the share in each band, and lists the elements off (most off first, how far, in front of the scan or behind it) and then
  the places the model lacks (the ground last). Its points are drawn coloured by distance: green within 10 mm, yellow 20,
  orange 50, red further, magenta with nothing near; a plan only its storey's, from its level up to the next. Picking an
  element's row selects it and shows it in the plan it stands in (in the 3D view, turns about it); picking a place outlines
  its box and centres on it. It has nothing to accept.
- **Keys**, while the pointer is over the window: A keeps, R drops, N leaves the current row, each going on to the next open one;
  Shift+A keeps every open one at least 0.8 sure, and Accept All every open one, those dropped staying dropped. The same
  are buttons. The window is as tall as its list, which scrolls past half the screen. A click on a proposal in the plan
  (with Modify) or in the 3D view (on its box's top or a side, the nearest) makes its row the current one and scrolls the
  list to it; the scan or the model under it isn't selected.
- **Delete the other levels**, a check box on the Storeys step, makes Create Levels replace the project's levels (but for
  those something stands on, said after); either way the levels are numbered from the lowest up. A storey found where a level
  stands already comes kept, so the level stays; dropped, it goes with the others.
- **Create N Levels / Create N Walls** (or **Walls and Columns**, when a column was kept) **/ Create N Roofs** builds what was kept with one `scan_accept`, one undo step, without reading the scan again.
  Walls are as tall as the storey's ceiling over its floor, as `scan_walls` measured it.

Until proposals go into a design option, they live in the window: closing it forgets the ones not built.

## Where AI helps

The engine finds the geometry; a language model is no use on millions of coordinates. The AI is a second layer that reads the
proposal and looks at pictures of it:

- **Triage.** Read each wall's confidence and reasons, and look at a picture of the slice with the proposals drawn over it.
  Flag the doubtful ones: "a cabinet, not a wall", "a wall missing behind the shelving", "a glass partition".
- **Types and names.** Choose wall types and materials from the project's library by thickness and position (exterior or
  interior), name the rooms, and pick door and window families.
- **Questions.** Ask the user where it can't tell, rather than guess.
- **Never decide.** The AI only sorts and annotates; the user accepts.

Both routes go through one command, `scan_look` (`scan_model/look.rs`): a picture of the scan, drawn the same for an agent and a
person.

- **A plan** (`level`, `band` over it, `box`): the points of the band seen from above, coloured by the share of the band's height
  each pixel's points stand through. Black is a face seen through most of the band (a wall, a column, a frame); blue only its bottom
  (furniture, a sill), green only its middle, orange only its top (a beam, a lintel). Blue, green and orange side by side in a broad
  strip is a sloping surface the band cuts (a roof over an attic, a vault, a ramp), lowest blue: not a wall. With `walls`, the
  proposals are drawn over it in magenta, labelled `#key` and how sure, fainter when less; `walls: true` runs `scan_walls` and draws
  what it finds in the band it found it in, and lists in the reply those the picture shows, short (key, ends, thickness, faces,
  how sure; their reasons while 40 or fewer): a storey's hundred proposals in full would be cut from an agent's reply, a box's
  dozen fit with their reasons. The model's own walls are filled tan.
- **A section** (`section: {from, to, depth}`): the points within `depth` of a vertical plane seen square to it, black where they run
  through the whole depth (what the plane cuts: a floor, a ceiling, a vault), blue nearer one side; the project's levels are drawn
  in dark red with their names. It shows the scan's whole height unless `heights` narrows it.
- **Colour** `intensity` (how strongly the points came back: a reflection is weak, sparse and mirrors a room across glass) or
  `density`. The grid is labelled in mm; the reply's `legend` says all of this in words, and `note` says when the picture holds no
  points and where to look instead.

Two routes:

1. **An agent over MCP (Claude Code and others).** `scan_look` returns the PNG as `pngBase64`, or writes it to `path`.
2. **The built-in assistant**: its `look` tool, behind its own consent and caps, with the PNG sent in each provider's form
   ([the assistant](assistant.md#a-picture-of-a-scan-look)). Without consent it triages from the numbers alone.
3. **Check with the Assistant**, in the window's Walls step, once walls are found: the Assistant palette opens with the message
   that asks the model to sort them (`bimcraft_assistant::review::walls_prompt`, the prompt the models were measured with) and sends
   it (the first time to a provider, after the palette's Agree and send; the same key, model and Pictures consent as any message).
   When the model has answered, the window reads the JSON verdict at its end (`review::walls_verdict`) and shows each row's
   (*AI: wall*, *AI: not a wall*, *AI: unsure*) and how many walls it says no proposal lies on. **Follow the Assistant** keeps the open
   rows it called walls and drops those it called none; the unsure, and what the user decided, stay. The model never builds:
   the user still presses Create. Not in a Co-Work session.

   The prompt sends the model to the `unexplained` places too, eight at most, with their boxes and a section when the plan
   can't tell, to name the walls no proposal lies on as lines read off the picture's grid. The window lays each on the scan
   (`scan_fit`) and adds what it finds as a row of its own, open, *AI: wall*, its reasons saying the assistant proposed it:
   the model finds where, the scan says exactly where, the user decides.

### What the models made of it (December 2026)

The task: look at a storey's plan with `walls: true`, then each quarter of it with `box`, and a section across it, and sort every
proposal into real, not and unsure, naming any wall none lies on. Scored against a reference sorted by hand from zoomed plans, on
the proposals it is clear about (the Zichy palace's ground floor, 45 of 81, and its attic, 41 of 48; the rest are thick joints,
vaults' edges or a face proposed twice, which a person can't tell from the picture either). The runner and the scorer are kept out
of the repository.

| Model | Ground floor | Attic | Said real of a non-wall | Tool errors | Cost a storey |
|---|---|---|---|---|---|
| Claude Haiku 5.5 | 89–91% | 93–98% | none | none | about 2 US cents |
| Claude Sonnet 5.5 | | 95% | none | none | about 1.3 US dollars |
| `qwen3-vl:8b`, local | | 10% | none | one | nothing |

Haiku also ran clean on the palace's other three storeys, on a small modern house (Radošiná: 55 proposals, 3 left unsure) and on
a school whose walls the project mostly held (Bánovce: two proposals, and a wall outside the model it named as missed). On the attic's full scan
(9.5 GB of index, rather than the subsampled one the table's are from) the finder made 58 proposals and Haiku sorted 95% of
those it could tell, two left unsure, none wrong, in a minute and a half. Sonnet
also named ten stretches of outer wall the finder left out, all real. The local model, with Ollama on a 24 GB card and its context
raised to 64k, drives the tools but calls nearly everything not a wall: good for working on the flow, not for the judgement.

With the `unexplained` places (the attic's dense scan, 73 proposals of which 15 slanted): Haiku looked at five of them closely
and named four walls missed, all real faces on the plans: `scan_fit` laid them as an 8.8 m outer wall at 17° (both faces, rms
5 mm), a 7.5 m partition along a corridor, and two outer walls seen from inside, one 3.2 m behind pipes. It sorted the
proposals 91% right, none called real wrongly, for about 5 US cents.

What moved the numbers, each now in the tool rather than in a prompt:

- **The list with the picture.** A storey's hundred proposals made `scan_walls`' reply too long, and cut, the model sorted a fifth of
  them from labels it could barely read; `scan_look` lists those its picture shows, and a quarter's box lists its own with their
  reasons.
- **Reading one-sided faces.** Haiku threw away outer walls seen from inside only (76% on the attic); the legend now says a
  proposal on a black line at the building's edge is the outer wall, and furniture is short among blue and green (93–98%).
- **A picture too big** (a dense part in a small box) is drawn smaller instead of refused, and a local model's tool call written
  in its words is run.
- Earlier: a model copies a long list badly (`walls: true` instead), a small one asks for `look` through `execute` (taken as
  `look`), a result too long loses its biggest member first, an elevation given for a level gets the levels by id back, a picture
  of nothing says so, and the roof's coloured strips are named as a slope.

## Tests

- **A synthetic flat** in `crates/core/examples/cloud_corpus.rs`:
  - rooms with walls of several thicknesses, one wall scanned from one side only;
  - doors, a window, furniture, and noise and gaps like a real scan.
- **What the tests check:**
  - walls found within ±20 mm in axis and thickness;
  - storeys within ±10 mm;
  - doors by position and width;
  - nothing proposed for the furniture;
  - the same answer every run.
- **Hostile parameters** (bands, sizes, empty and huge clouds) join `hostile_params_never_panic_or_break_the_model`.
- **The UI** by kittest: find, accept, reject, the keys, and undo of one decision.
- **A real scan** (a building with little surroundings) gives the numbers for each PR. The model drawn by hand from it is the
  benchmark: the share of its walls found, and the false walls proposed.

## Order of work (stacked PRs)

1. Building blocks, `scan_levels`, 3D `measure`.
2. `scan_walls` (straight) and its proposal.
3. Proposals as a design option, and the Scan to Model panel for storeys and walls.
4. `scan_slabs`, `scan_openings` and their panel steps.
5. `scan_deviation` and the deviation colours.
6. AI triage: `render` of a proposal for MCP, then the assistant's `look` behind consent.
7. Later: curved walls, columns.
