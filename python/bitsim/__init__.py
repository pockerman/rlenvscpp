"""bitsim: Python bindings of the C++ simulation library bitsim.

The core of bitsim, without Chrono, OpenCV or MQTT: the motion models of robots and aircraft,
their controllers and estimators, path planning, trajectories and motors, the C++ random
generators, and the printing of the C++ examples; and, in Python alone, the Gantt chart of a
software-stack simulation's trace, bitsim.stack_trace. Vectors and matrices are NumPy arrays.

    import bitsim
    from bitsim.dynamics import FixedWingDynamics, FixedWingParameters, trim_level_flight
"""

from . import _bitsim
from . import (actuators, control, dynamics, estimation, geometry, mesh, planning, printing,
               random, sensors, stack_trace, trajectory, worlds)

__version__ = _bitsim.__version__
__all__ = ["actuators", "control", "dynamics", "estimation", "geometry", "mesh", "planning",
           "printing", "random", "sensors", "stack_trace", "trajectory", "worlds"]

# the finite elements are only there if bitsim was built with them, ENABLE_FEM=ON, the default
if hasattr(_bitsim, "fem"):
    from . import fem  # noqa: E402
    __all__.append("fem")
