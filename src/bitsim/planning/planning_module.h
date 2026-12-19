#ifndef BITSIM_PLANNING_PLANNING_MODULE_H
#define BITSIM_PLANNING_PLANNING_MODULE_H

/**
 * @defgroup bitsim_planning bitsim::planning
 * @brief Motion planning: finding a path from a start to a goal that avoids obstacles.
 *
 * The worlds the planners plan in, such as worlds::BoxWorld, are in \ref bitsim_worlds.
 *
 * - OccupancyGrid: a map of the plane cut into square cells that are free or occupied;
 * - ProbabilityGrid: a map built from range scans, each cell the probability that it is
 *   occupied (log-odds), which thresholds into an OccupancyGrid;
 * - AdaptiveOccupancyMap: free and occupied space on a mesh::QuadMesh that is refined only near
 *   the obstacles, and a_star_mesh(), bfs_mesh() and theta_star_mesh() to search it;
 * - HarmonicPotential: a potential with no local minima, from Laplace's equation on an
 *   AdaptiveOccupancyMap, and a planner that rolls down it. It needs the finite elements,
 *   ENABLE_FEM;
 * - a_star(): A* search on any graph, and a_star_grid() on an OccupancyGrid. With a heuristic
 *   weight of zero it is Dijkstra's algorithm;
 * - bfs_grid(): breadth-first search, and theta_star_grid(): any-angle search, both on an
 *   OccupancyGrid;
 * - RRT: a rapidly exploring random tree, which samples the free space instead of cutting it
 *   into cells;
 * - PotentialField: an artificial potential field over a worlds::BoxWorld, the goal pulling and the
 *   obstacles pushing, and a planner that follows its force and walks out of local minima at
 *   random.
 */

#endif // BITSIM_PLANNING_PLANNING_MODULE_H
