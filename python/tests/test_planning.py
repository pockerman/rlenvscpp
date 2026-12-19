"""bitsim.planning: the planners find free paths."""

import math

import numpy as np
import pytest

from bitsim.planning import (RRT, GridCell, OccupancyGrid, PotentialField, ProbabilityGrid,
                             a_star_grid, bfs_grid, theta_star_grid)
from bitsim.worlds import BoxWorld


def wall_grid():
    g = OccupancyGrid(20, 10, 0.1)
    g.add_rectangle(0.95, 0.0, 1.05, 0.75)  # a wall with a gap at the top
    return g


def test_grid_cells_compare_and_hash():
    assert GridCell(2, 3) == GridCell(2, 3)
    assert len({GridCell(2, 3), GridCell(2, 3), GridCell(3, 2)}) == 2
    col, row = GridCell(4, 5)
    assert (col, row) == (4, 5)


def test_a_star_goes_round_the_wall():
    g = wall_grid()
    assert g.n_occupied > 0
    start, goal = GridCell(2, 2), GridCell(17, 2)
    a = a_star_grid(g, start, goal)
    assert a.found and a.path[0] == start and a.path[-1] == goal
    assert all(g.is_free(c) for c in a.path)
    assert any(c.row >= 8 for c in a.path)  # through the gap
    assert bfs_grid(g, start, goal).found
    t = theta_star_grid(g, start, goal)
    assert t.found and t.cost <= a.cost + 1.0e-9
    occupied = g.to_array()
    assert occupied.shape == (10, 20) and occupied[2, 10] and not occupied[2, 2]
    assert a_star_grid(g, (2, 2), (17, 2)).found  # tuples as cells


def test_rrt_with_a_python_collision_test():
    world = BoxWorld.warehouse()
    rrt = RRT((0.0, 0.0), (world.width, world.height), world.is_free, RRT.Parameters(), seed=1)
    assert rrt.plan(world.start, world.goal)
    path = rrt.path()
    assert path[0] == pytest.approx(list(world.start))
    assert math.dist(path[-1], world.goal) <= RRT.Parameters().goal_radius + 1.0e-9
    short = rrt.shortcut(path)
    assert RRT.length(short) <= RRT.length(path) + 1.0e-9
    assert all(rrt.is_segment_free(a, b) for a, b in zip(short, short[1:]))


def test_potential_field_descends_to_the_goal_in_open_space():
    world = BoxWorld(10.0, 10.0, [], 0.2, (1.0, 1.0), (8.0, 7.0))
    result = PotentialField(world).plan()
    assert result.status == PotentialField.Status.REACHED
    assert math.dist(result.path[-1], (8.0, 7.0)) <= 0.05 + 1.0e-9


def test_probability_grid_learns_a_wall_from_beams():
    g = ProbabilityGrid(40, 40, 0.1, -2.0, -2.0)
    bearings = np.linspace(-0.3, 0.3, 31)
    ranges = [1.5 / math.cos(b) for b in bearings]  # a wall at x = 1.5
    for _ in range(5):
        g.integrate_scan((0.0, 0.0, 0.0), bearings.tolist(), ranges, 3.0)
    assert g.probability(g.to_cell(1.55, 0.0)) > 0.9
    # the beams passed through: as free as the grid lets a cell be
    assert g.probability(g.to_cell(0.75, 0.0)) == pytest.approx(ProbabilityGrid.Parameters().p_min)
    assert not g.is_known(g.to_cell(-1.5, 1.5))
    assert not g.to_occupancy_grid().is_free(g.to_cell(1.55, 0.0))


def test_adaptive_map_refines_near_obstacles():
    from bitsim.planning import AdaptiveOccupancyMap
    adaptive = AdaptiveOccupancyMap(4, 4, 1.0, 0.125)
    adaptive.add_rectangle(1.3, 1.3, 1.7, 2.7)
    mesh = adaptive.mesh
    assert mesh.max_level == 3
    assert mesh.element(adaptive.find_element((3.5, 3.5))).level == 0
    assert not adaptive.is_free((1.5, 2.0))
    assert adaptive.is_free((0.5, 0.5))
    assert adaptive.find_element((9.0, 9.0)) is None
    assert adaptive.line_of_sight((0.5, 0.5), (3.5, 0.5))
    assert not adaptive.line_of_sight((0.5, 2.0), (3.5, 2.0))
    with pytest.raises(ValueError):
        AdaptiveOccupancyMap(1, 1, 1.0, 2.0)


def test_mesh_searches_cross_the_warehouse():
    from bitsim.planning import a_star_mesh, bfs_mesh, theta_star_mesh
    world = BoxWorld.warehouse()
    adaptive = world.adaptive_map(1.0, 0.125)
    a_star = a_star_mesh(adaptive, world.start, world.goal)
    theta = theta_star_mesh(adaptive, world.start, world.goal)
    assert a_star.found and theta.found and bfs_mesh(adaptive, world.start, world.goal).found
    assert theta.length < a_star.length
    assert tuple(theta.points[0]) == tuple(world.start)
    assert tuple(theta.points[-1]) == tuple(world.goal)
    for a, b in zip(theta.points, theta.points[1:]):
        assert adaptive.line_of_sight(a, b)
    assert not a_star_mesh(world.adaptive_map(1.0, 0.125, 0.45), world.start, world.goal).found
