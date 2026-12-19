\page bitsim_example_grid_planning Planning a path on a grid

A robot has to cross a warehouse, past shelves and through the door of a wall, without touching
anything. This example cuts the floor into cells, marks the ones the robot cannot be in, and
searches the free ones for a path. It runs several grid planners on the same warehouse, from
breadth-first search to any-angle Theta*, and compares the paths they find and the work they do.

## What you need

Nothing beyond bitsim itself. See \ref bitsim_install.

## The warehouse

\ref bitsim::worlds::BoxWorld "BoxWorld" holds the warehouse: its size, 8 x 5 m, the shelves and
the wall as boxes, the robot's radius, 25 cm, and the start and goal.
\ref bitsim::worlds::BoxWorld::warehouse "BoxWorld::warehouse" is the layout this example and
\ref bitsim_example_rrt both plan across, so the two share one map. It builds an OccupancyGrid for
a grid planner, or tests a single point for a sampling planner such as RRT.

## The occupancy grid

\ref bitsim::planning::OccupancyGrid "OccupancyGrid" cuts the floor into cells of 10 cm, each free
or occupied. A robot is not a point: its centre has to stay its radius away from every shelf and
wall. So the obstacles are grown by that radius before they go on the grid, and then the robot can
be planned as a point: any free cell is a place where its centre can be.

From a cell the robot can move to its eight neighbours, the four that share a side and the four
that share a corner, but not diagonally past the corner of an occupied cell.

## The searches

All of these search the same grid; they differ in the order they expand cells and in the paths
they allow.

- **Breadth-first** (\ref bitsim::planning::bfs_grid() "bfs_grid") expands cells in rings of equal
  move count from the start. It finds a path with the fewest moves, but every move counts the
  same, so the path is not the shortest in metres, and it fans out in every direction.
- **Dijkstra** is \ref bitsim::planning::a_star() "a_star" with a heuristic weight of zero: it
  expands cells in order of their distance from the start and finds a shortest path, after a lot
  of work.
- **A\*** (\ref bitsim::planning::a_star_grid() "a_star_grid") orders its open cells by
  \f$f(n) = g(n) + w\,h(n)\f$, the cost \f$g\f$ of the best path to \f$n\f$ so far plus the
  weighted *heuristic* \f$h\f$, here the straight-line distance to the goal, which never guesses
  too high. With \f$w = 1\f$ it finds a shortest path and expands far fewer cells than Dijkstra;
  with \f$w > 1\f$ it heads for the goal and expands fewer still, but the path may be longer.
- **Theta\*** (\ref bitsim::planning::theta_star_grid() "theta_star_grid") is A* that, each time it
  reaches a cell, checks whether the cell has a clear line of sight to the *parent* of the cell it
  came from. If it does, it links the cell straight to that grandparent. The path then takes
  straight shortcuts at any angle instead of following the grid and its 45° diagonals, so it is
  shorter.

## Watching them search

Each search coloured in blue as it expands cells, with the path it finds in red; the robot goes
from the green start to the orange goal.

![Breadth-first search](grid_planning_bfs.gif)

Breadth-first fans out in rings in every direction and finds a path with the fewest moves, 11.17 m.

![Dijkstra's algorithm](grid_planning_dijkstra.gif)

Dijkstra expands cells in order of distance from the start, again in every direction, and finds a
shortest path, 10.76 m.

![A*](grid_planning_astar.gif)

A* follows its heuristic towards the goal, so it expands a narrow band of cells and finds the same
10.76 m path for much less work.

![Theta*](grid_planning_theta_star.gif)

Theta* searches like A* but lets the path leave the grid, so it cuts straight across at any angle
for the shortest path of all, 10.26 m.

## Running the example

@code{.sh}
./grid_planning
@endcode

## Output

@code
1. The warehouse and the shortest path
  80 x 50 cells of 0.1 m, 1927 of them too close to an obstacle

  ::::::::::::::::::#:::::::::::::::::::::
  ::              ::#:      ::::::       :
  ::              ::#:      ::##::     G :
  ::    ::::::    ::#:      ::##::     * :
  ::    ::::::    ::#:      ::##::    *  :
  ::    ::##::    ::#:      ::##::    *  :
  ::    ::##::    ::::      ::##::   *   :
  ::    ::##::              ::##::   *   :
  ::    ::##::   ********   ::##::  **   :
  ::    ::##::   *::::   *  ::##:: **    :
  ::    ::##::   *::#:    * ::::::**     :
  ::    ::##::   *::#:     ********      :
  ::    ::##::   *::#:                   :
  ::    ::##::   *::#:    ::::::::::     :
  ::    ::##::   *::#:    ::::::::::     :
  ::    ::##::   *::#:    :########:     :
  ::    ::##::   *::#:    :########:     :
  ::    ::##::   *::#:    ::::::::::     :
  ::    ::##::  **::#:    ::::::::::     :
  ::    ::##:: ** ::#:                   :
  ::    ::::::**  ::#:                   :
  ::      *****   ::#:                   :
  ::S******       ::#:                   :
  ::::::::::::::::::#:::::::::::::::::::::
  ::::::::::::::::::#:::::::::::::::::::::

2. How the searches compare
  search                        length   expanded
  breadth-first                11.17 m      1998 cells expanded
  Dijkstra (weight 0)          10.76 m      2031 cells expanded
  A*                           10.76 m      1297 cells expanded
  weighted A* (weight 3)       12.67 m       807 cells expanded
  A*, moves along the axes     12.40 m      1520 cells expanded
  Theta* (any angle)           10.26 m      1106 cells expanded

3. Theta*: a path at any angle
  ::::::::::::::::::#:::::::::::::::::::::
  ::              ::#:      ::::::       :
  ::              ::#:      ::##::     G :
  ::    ::::::    ::#:      ::##::    ** :
  ::    ::::::    ::#:      ::##::    *  :
  ::    ::##::    ::#:      ::##::   **  :
  ::    ::##::    ::::      ::##::  **   :
  ::    ::##::              ::##::  *    :
  ::    ::##::   *******    ::##:: **    :
  ::    ::##::   *:::: ***  ::##::**     :
  ::    ::##::  **::#:   ** ::::::*      :
  ::    ::##::  * ::#:    *********      :
  ::    ::##::  * ::#:                   :
  ::    ::##::  * ::#:    ::::::::::     :
  ::    ::##:: ** ::#:    ::::::::::     :
  ::    ::##:: *  ::#:    :########:     :
  ::    ::##:: *  ::#:    :########:     :
  ::    ::##::**  ::#:    ::::::::::     :
  ::    ::##::*   ::#:    ::::::::::     :
  ::    ::##::*   ::#:                   :
  ::    :::::**   ::#:                   :
  ::     *****    ::#:                   :
  ::S*****        ::#:                   :
  ::::::::::::::::::#:::::::::::::::::::::
  ::::::::::::::::::#:::::::::::::::::::::

  A* along the grid  10.76 m, 97 cells
  Theta* any angle   10.26 m, 7 corners

4. A robot that is too wide for the door
  A*, robot radius 0.45 m   no path
@endcode

Each character is 2 x 2 cells: `#` a shelf or the wall, `:` where the robot's centre cannot be,
`*` the path. The path hugs the grown shelf and goes through the door, 80 cm wide.

The table tells the story. Breadth-first and Dijkstra expand almost the whole free space;
breadth-first's path is the longest because it counts moves, not metres. A* finds the same
shortest path as Dijkstra for a third fewer cells. Weighted A* expands fewer still but its path is
2 m longer; with moves along the axes only, the robot has to zigzag, and the path is 15 % longer.
Theta* is the shortest of all, 10.26 m: its path leaves the grid and cuts across at any angle,
through just 7 corners rather than 97 cells. A robot with a radius of 45 cm does not fit through
the door, and A* says there is no path.

## Things to try

1. Move the door down to the floor. Does the path change, and does Dijkstra still expand more cells?
2. Try weights between 1 and 3. When does the A* path start to get longer?
3. Compare the Theta* path with the shortened RRT path in \ref bitsim_example_rrt. Which is shorter?
4. Make the cells 5 cm. How do the number of cells expanded and the time grow?

## The code

The Python version, `grid_planning.py`, uses bitsim's <a href="https://github.com/pockerman/bitsim/tree/master/python">Python package</a>; run it with `python grid_planning.py`. It prints the same as the C++ version.

<div class="tabbed">

- <b class="tab-title">C++</b>
  \include grid_planning.cpp
- <b class="tab-title">Python</b>
  \include grid_planning.py

</div>
