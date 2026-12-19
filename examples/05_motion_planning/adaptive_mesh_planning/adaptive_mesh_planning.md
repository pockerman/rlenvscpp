\page bitsim_example_adaptive_mesh_planning Planning a path on an adaptive mesh

The robot of \ref bitsim_example_grid_planning has to cross the same warehouse, through the door
in the wall. A uniform grid has to use small cells everywhere to resolve that door, even across
the open floor where nothing is in the way. This example plans on a mesh that is fine only where it
has to be: it starts from 1 m elements and splits only those that the edge of an obstacle passes
through. It compares the two maps, and the searches on each.

## What you need

Nothing beyond bitsim itself. See \ref bitsim_install.

## The adaptive map

\ref bitsim::planning::AdaptiveOccupancyMap "AdaptiveOccupancyMap" lays the floor out as a
\ref bitsim::mesh::QuadMesh "QuadMesh" of 8 x 5 root elements, each 1 m square.
\ref bitsim::worlds::BoxWorld::adaptive_map "BoxWorld::adaptive_map" adds the shelves and the
walls, grown by the robot's radius as for the uniform grid, one at a time:

- an element the obstacle covers entirely is occupied;
- an element it covers only partly is split into four, and the four are looked at again, until
  they are 12.5 cm, the same as the cells of the uniform grid; one that is still partly covered
  then is occupied;
- an element the obstacle does not reach stays as it is.

So occupancy is conservative: every point of a free element is clear of every obstacle. The mesh
stays *2:1 balanced*: two elements that share a side differ by at most one level, so a side has
one element or two half-size ones across it. Where it has two, the node in the middle of the side
is a *hanging node*.

## The searches

A planner moves from an element to the free elements across its sides, and pays the distance
between their centres.

- **A\*** (\ref bitsim::planning::a_star_mesh() "a_star_mesh") is the A* of
  \ref bitsim_example_grid_planning on this graph. Across the open floor one move crosses a whole
  1 m element, so it takes far fewer moves than on the uniform grid.
- **Breadth-first** (\ref bitsim::planning::bfs_mesh() "bfs_mesh") finds the path with the fewest
  moves, whatever the size of the elements.
- **Theta\*** (\ref bitsim::planning::theta_star_mesh() "theta_star_mesh") links an element straight
  to the parent of the element it came from whenever
  \ref bitsim::planning::AdaptiveOccupancyMap::line_of_sight "line_of_sight" says the segment
  between their centres stays in free elements. That check walks the segment from element to
  element, whatever their sizes, and refuses a segment that slips through a corner between two
  occupied elements.

Every path starts at the start and ends at the goal, through the centres of the elements between.

## Watching the mesh and the searches

The mesh starts as 40 elements of 1 m. Each shelf, the wall and the outer walls, grown by the
robot's radius, refine only the elements their edges pass through, down to 12.5 cm, and leave the
open floor coarse: 556 elements in the end.

![The mesh refined as the obstacles are added](adaptive_mesh_planning_mesh.gif)

Each search coloured in blue as it expands elements, with the path it finds in red; the robot goes
from the green start to the orange goal. Across the open floor one element is a whole 50 cm or
1 m square, so the searches cover it in a few steps.

![Breadth-first search](adaptive_mesh_planning_bfs.gif)

Breadth-first fans out a move at a time, whatever the size of the elements, and expands 257 of them
for an 11.94 m path.

![A*](adaptive_mesh_planning_astar.gif)

A* heads for the goal and expands 188 elements for the same 11.94 m. Its path goes through the
centres of the elements across their sides, so it zigzags where the elements are large.

![Theta*](adaptive_mesh_planning_theta_star.gif)

Theta* links an element straight to the parent of the element it came from wherever the line
between their centres stays in free elements, and finds 10.37 m with 160 expanded.

The GIFs are made by `make_gifs.py`, next to this page, with bitsim's Python package and Pillow:
`python make_gifs.py`.

## Running the example

@code{.sh}
./adaptive_mesh_planning
@endcode

## Output

@code
1. Two maps of the warehouse
  uniform grid   2560 cells of 0.125 m, 1084 occupied
  adaptive mesh  556 elements from 1 m down to 0.125 m, 298 occupied
    level 0  1.0000 m     0 elements
    level 1  0.5000 m    49 elements
    level 2  0.2500 m   423 elements
    level 3  0.1250 m    84 elements
  150 hanging nodes, where a side meets two finer elements

  ################################################################
  ##222222222222222222222222######2222222222########22222222**G2##
  ##221111222222222222111122######2222111122########2211111****2##
  ##22111122########22111122######2222111122########2211111**122##
  ##22111122########22111122######2222111122########221******122##
  ##22111122########22111122######2222111122########221******122##
  ##22111122########221111***************122########221**1111122##
  ##22111122########221111**######22221*****########*****1111122##
  ##22111122########221111**######22221111**########**1111111122##
  ##22111122########221111**######22221111************1111111122##
  ##22111122########221111**######222222222222222222222222111122##
  ##22111122########221111**######222222################22111122##
  ##22111122########221111**######222222################22111122##
  ##22111122########221111**######222222################22111122##
  ##22111122########221*****######222222################22111122##
  ##22111122########*****122######222222222222222222222222111122##
  ##22111122########**111122######222211111111111111111111111122##
  ##2*S***************111122######222211111111111111111111111122##
  ##2*2222222222222222222222######222222222222222222222222222222##
  ################################################################

2. How the searches compare
  map       search                 length  expanded
  uniform   A*                      10.74 m       895
  uniform   Theta* (any angle)      10.22 m       726
  adaptive  breadth-first           11.94 m       257
  adaptive  A*                      11.94 m       188
  adaptive  Theta* (any angle)      10.37 m       160

3. Theta* on the adaptive mesh
  ################################################################
  ##222222222222222222222222######2222222222########222222222*G2##
  ##221111222222222222111122######2222111122########221111111*22##
  ##22111122########22111122######2222111122########22111111*122##
  ##22111122########22111122######2222111122########221111**1122##
  ##22111122########22111122######2222111122########22111*111122##
  ##22111122########221111***********2111122########2211*1111122##
  ##22111122########221111*2######22****1122########221*11111122##
  ##22111122########22111*22######222211****########22*111111122##
  ##22111122########22111*22######222211112***********1111111122##
  ##22111122########2211*122######222222222222222222222222111122##
  ##22111122########2211*122######222222################22111122##
  ##22111122########221*1122######222222################22111122##
  ##22111122########221*1122######222222################22111122##
  ##22111122########22*11122######222222################22111122##
  ##22111122########22*11122######222222222222222222222222111122##
  ##22111122########2*111122######222211111111111111111111111122##
  ##2*S***************111122######222211111111111111111111111122##
  ##2*2222222222222222222222######222222222222222222222222222222##
  ################################################################

  7 points: (0.500, 0.500) (2.375, 0.625) (3.125, 3.375) (4.125, 3.375) (5.375, 2.625) (6.375, 2.625) (7.500, 4.500)

4. A robot that is too wide for the door
  adaptive  A*, radius 0.45 m     no path
@endcode

Each character is 12.5 cm wide and 25 cm high: `#` where the robot's centre cannot be, the level
of the free element there, from `1` for a 50 cm element to `3` for a 12.5 cm one, and `*` the path.
Every root element is near a shelf or a wall here, so none stays whole at 1 m. The large elements
fill the open floor, and the small ones line the edges of the obstacles and the door.

The adaptive mesh has 556 elements to the uniform grid's 2,560 cells, and the searches on it
expand four to five times fewer. Its A* path is longer, 11.94 m to 10.74 m: it moves only across
sides, and through the centres of large elements, so it zigzags. Theta* straightens it out to
10.37 m, close to the 10.22 m of Theta* on the fine grid, and expands 160 elements to the grid's
726. A robot with a radius of 45 cm does not fit through the door on this map either.

## Things to try

1. Make the finest elements 6.25 cm. How do the number of elements and the expansions grow, on
   the mesh and on a uniform grid of the same cells?
2. Make the warehouse 32 x 20 m with the same shelves. Which map grows faster?
3. Add a round pillar with \ref bitsim::planning::AdaptiveOccupancyMap::add_circle "add_circle",
   and look at how the mesh follows its edge.

## The code

The Python version, `adaptive_mesh_planning.py`, uses bitsim's <a href="https://github.com/pockerman/bitsim/tree/master/python">Python package</a>; run it with `python adaptive_mesh_planning.py`. It prints the same as the C++ version.

<div class="tabbed">

- <b class="tab-title">C++</b>
  \include adaptive_mesh_planning.cpp
- <b class="tab-title">Python</b>
  \include adaptive_mesh_planning.py

</div>
