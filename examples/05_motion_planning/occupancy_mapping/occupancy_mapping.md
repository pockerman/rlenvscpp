\page bitsim_example_occupancy_mapping Building a map from range scans

\ref bitsim_example_grid_planning plans across a warehouse whose shelves and walls it knows
exactly. A real robot does not start with that: it has to measure the world first. This example
builds the map. A robot takes 360 degree range scans from points across the warehouse, folds every
beam into a *probabilistic occupancy grid*, and then plans A* across the map it built, to see how
close that comes to planning on the true map.

![The true warehouse, and the 88 points the robot scans from](occupancy_mapping_world.png)

![The map built from the scans: black occupied, light grey free, mid grey never seen](occupancy_mapping_map.png)

The true warehouse, with the points the robot scans from, and the map it builds. The scans recover
every wall and shelf face; the insides of the shelves and everything behind the walls are never
seen, and stay unknown.

## What you need

Nothing beyond bitsim itself. See \ref bitsim_install.

## Ways to represent a map

A map can be held in several ways, and bitsim has three of them:

- **Geometry** (\ref bitsim::worlds::BoxWorld "BoxWorld"): the obstacles as exact shapes. It is
  compact and exact, and good for working out what a sensor would measure, but a robot cannot
  easily build it from noisy readings. Here it is the *true* warehouse the robot scans.
- **A binary occupancy grid** (\ref bitsim::planning::OccupancyGrid "OccupancyGrid"): the floor
  cut into cells, each free or occupied. It is what the grid planners search.
- **A probabilistic occupancy grid** (\ref bitsim::planning::ProbabilityGrid "ProbabilityGrid"):
  each cell holds the probability that it is occupied. It is what a robot builds from its
  sensors, because it can say *unknown*, and can weigh readings that disagree.

Other common representations are distance fields, which hold each cell's distance to the nearest
obstacle; quadtrees, which merge large uniform regions; landmark maps of features, used with
SLAM; and graphs of places and the ways between them.

## The scans

The robot visits a grid of points 50 cm apart across the free space, 88 of them, and at each takes
a scan of 180 beams, one every 2 degrees, out to 6 m. A beam's true length is
\ref bitsim::worlds::BoxWorld::ray_cast "BoxWorld::ray_cast": the distance along it to the first
shelf or wall. The sensor reports that with 2 cm of noise.

## The probabilistic occupancy grid

Every beam says two things: the cells it passed through are probably free, and the cell it ended
on, if it struck something, is probably occupied. A cell's probability \f$p\f$ is kept as its
*log-odds*

\f[
l = \log\frac{p}{1 - p}
\f]

which is 0 for a cell nothing has seen, \f$p = 0.5\f$. Then folding in a beam is just an addition:
each cell the beam crosses adds \f$\log\frac{0.4}{0.6} \approx -0.41\f$, and the cell it ends on
adds \f$\log\frac{0.7}{0.3} \approx 0.85\f$. This is the *inverse sensor model*: how strongly one
reading moves a cell. The log-odds are clamped, here to probabilities between 0.12 and 0.97, so
that a cell can still change its mind when the world does.

A cell that many beams agree on ends near 0 or 1. A cell no beam has reached stays unknown:
the inside of a shelf, and everything behind the walls.

## From the map to a path

\ref bitsim::planning::ProbabilityGrid::to_occupancy_grid "to_occupancy_grid" thresholds the map
at \f$p = 0.5\f$ into an OccupancyGrid. Unknown cells are counted as occupied, so the robot does
not plan through space it has never seen. The obstacles it sensed are then grown by a disc of the
robot's radius, 25 cm, the exact clearance for a round robot, and A* searches the free cells.

To judge the map, the true warehouse is put on the same cells and grown the same way, and A*
searches it too.

## Running the example

@code{.sh}
./occupancy_mapping
@endcode

## Output

@code

1. The map built from the scans
  88 scans of 180 beams, reach 6 m

                                               
                                               
    #########################################  
    #................##.....................#  
    #................##.....................#  
   ##................##........#..#......G..#  
    #................##........#  #.........#  
    #......####......##........#  #.........#  
    #......#  #......##........# ##.........#  
   ##......#  #................#  #.........#  
    #......## #................## #.........#  
    #......#  #................#  #.........#  
    #......# ##......##........####.........#  
    #......# ##......##.....................#  
    #......#  #......##.....................#  
    #......## #......##.....................#  
    #......#  #......##.....................#  
    #......#  #......##......########.......#  
    #......# ##......##......#   #  #.......#  
    #......#  #......##......# #    #.......#  
    #......#  #......##......########.......#  
    #......#  #......##.....................#  
    #......####......##.....................#  
    #................##.....................#  
    #................##.....................#  
    #.S..............##.....................#  
    #................##.....................#  
    #########################################  
       # ##   #   #  #      #     #    #       
                                               

2. Planning on the built map
  :::::::::::::::::::::::::::::::::::::::::::::
  :::::::::::::::::::::::::::::::::::::::::::::
  ::#########################################::
  ::#::::::::::::::::##:::::::::::::::::::::#::
  ::#:              :##:      :::::        :#::
  :##:              :##:      :#::#:     G :#::
  ::#:     ::::     :##:      :#::#:     * :#::
  ::#:    :####:    :##:      :#::#:    *  :#::
  ::#:    :#::#:    :##:      :#:##:    *  :#::
  :##:    :#::#:    ::::      :#::#:   *   :#::
  ::#:    :##:#:              :##:#:  **   :#::
  ::#:    :#::#:    ********* :#::#: **    :#::
  ::#:    :#:##:    *##:    **:####:**     :#::
  ::#:    :#:##:    *##:     **::::**      :#::
  ::#:    :#::#:    *##:      ******       :#::
  ::#:    :##:#:    *##:                   :#::
  ::#:    :#::#:    *##:    ::::::::::     :#::
  ::#:    :#::#:    *##:    :########:     :#::
  ::#:    :#:##:    *##:    :#:::#::#:     :#::
  ::#:    :#::#:   **##:    :#:#::::#:     :#::
  ::#:    :#::#:  **:##:    :########:     :#::
  ::#:    :#::#: ** :##:     ::::::::      :#::
  ::#:    :####:**  :##:                   :#::
  ::#:    :::::**   :##:                   :#::
  ::#:      ****    :##:                   :#::
  ::#:S******       :##:                   :#::
  ::#::::::::::::::::##:::::::::::::::::::::#::
  ::#########################################::
  :::::#:##:::#:::#::#::::::#:::::#::::#:::::::
  :::::::::::::::::::::::::::::::::::::::::::::

3. The built map against the true map
  A* on the built map  10.33 m, 1270 cells expanded
  A* on the true map   10.33 m, 1270 cells expanded
  the two planning grids disagree on 11 of 5400 cells
@endcode

In the map, `#` is likely occupied, `.` likely free, `:` seen but unsure, and a blank never seen;
each character is 2 x 2 cells, showing the most occupied of them. The scans recover every wall and
shelf, one cell thick where the beams struck them. The shelves are hollow: their insides were
never seen, so they are unknown, and stay blocked when planning.

The path on the built map is the same as on the true map, 10.33 m, and the two planning grids
differ in 11 cells of 5400. It is shorter than the 10.76 m of \ref bitsim_example_grid_planning
because the obstacles here are grown by a disc, which rounds their corners, where
grid_planning grows them as rectangles.

A few `#` lie just outside the walls. Those are beams whose noise carried them more than half a
cell past a wall. A cell behind a wall is never crossed by a beam, so nothing corrects it; it lies
outside the free space, so the plan is not affected.

## Where the cells sit

The map's cells start half a cell off the warehouse's 10 cm layout, so the faces of the shelves
fall in the middle of cells. If the cells lined up with the layout, every face would sit on a cell
boundary, and the noise would split its hits between the cell of the shelf and the free cell in
front of it. That free cell would then be hit as often as it is crossed, and since a hit counts
for more than a miss, it would end up occupied: every obstacle would grow by a cell. Try
`MAP_OFFSET = 0.0`: the door narrows, the path grows to 10.21 m against 9.58 m on the true map,
and the grids differ in 348 cells. A robot's map has no reason to line up with the walls, but it
pays to know what a grid does to a reading that falls on its boundary.

## Things to try

1. Raise the noise to 10 cm. How thick do the walls get, and does the robot still fit through the
   door?
2. Scan from fewer points, 1 m apart. Which parts of the warehouse stay unknown, and what does the
   planner do about them?
3. Count unknown cells as free, `to_occupancy_grid(0.5, false)`. Where does the path go?
4. Make a hit count for no more than a miss, `p_hit = 0.6`. What happens to the walls?

## The code

The Python version, `occupancy_mapping.py`, uses bitsim's <a href="https://github.com/pockerman/bitsim/tree/master/python">Python package</a>; run it with `python occupancy_mapping.py`. It prints the same as the C++ version.

<div class="tabbed">

- <b class="tab-title">C++</b>
  \include occupancy_mapping.cpp
- <b class="tab-title">Python</b>
  \include occupancy_mapping.py

</div>
