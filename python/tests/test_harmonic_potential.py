"""bitsim.planning.HarmonicPotential: planning on Laplace's equation, with the finite elements."""

import pytest

import bitsim.planning as planning

if not hasattr(planning, "HarmonicPotential"):
    pytest.skip("bitsim was built without the finite elements", allow_module_level=True)

from bitsim.planning import HarmonicPotential  # noqa: E402
from bitsim.worlds import BoxWorld  # noqa: E402

Status = HarmonicPotential.Status


def test_reaches_the_goal_across_the_warehouse():
    world = BoxWorld.warehouse()
    adaptive = world.adaptive_map(1.0, 0.125)
    potential = HarmonicPotential(adaptive, world.start, world.goal)
    assert potential.obstacles == HarmonicPotential.Obstacles.INSULATED
    result = potential.plan()
    assert result.status == Status.REACHED
    assert tuple(result.path[0]) == tuple(world.start)
    assert tuple(result.path[-1]) == tuple(world.goal)
    assert 7.3 < result.length < 14.0
    for a, b in zip(result.path, result.path[1:]):
        assert adaptive.line_of_sight(a, b)
    assert potential.value(world.goal) == pytest.approx(0.0, abs=1e-12)
    assert len(potential.values) == adaptive.mesh.n_nodes


def test_held_obstacles_go_flat_behind_the_door():
    world = BoxWorld.warehouse()
    adaptive = world.adaptive_map(1.0, 0.125)
    held = HarmonicPotential(adaptive, world.start, world.goal, HarmonicPotential.Obstacles.HELD)
    assert held.value(world.start) == pytest.approx(1.0, abs=1e-14)
    assert held.plan().status == Status.STUCK
    parameters = HarmonicPotential.Parameters()
    parameters.max_steps = 2
    assert HarmonicPotential(adaptive, world.start, world.goal).plan(parameters).status == \
        Status.MAX_STEPS
    with pytest.raises(ValueError):
        HarmonicPotential(adaptive, world.start, (1.75, 2.5))  # the goal in a shelf
