"""bitsim.stack_trace: a trace CSV read back, the threads' states and the Gantt chart."""

import pytest

from bitsim import stack_trace

# Two FIFO tasks on one core: "fast" every 5 ms for 1 ms at the higher priority, "slow" released
# at 0 for 3 ms, which "fast" preempts at 5 ms; slow misses its 4 ms deadline and publishes /out
TRACE = """time,event,task,job,process,core,topic
0.000000000,release,fast,0,rt,core0,
0.000000000,release,slow,0,rt,core0,
0.000000000,start,fast,0,rt,core0,
0.001000000,finish,fast,0,rt,core0,
0.001000000,start,slow,0,rt,core0,
0.004000000,deadline_miss,slow,0,rt,core0,
0.005000000,release,fast,1,rt,core0,
0.005000000,preempt,slow,0,rt,core0,
0.005000000,start,fast,1,rt,core0,
0.006000000,finish,fast,1,rt,core0,
0.006000000,resume,slow,0,rt,core0,
0.007000000,finish,slow,0,rt,core0,
0.007000000,publish,slow,0,rt,core0,/out
"""


@pytest.fixture
def events(tmp_path):
    path = tmp_path / "trace.csv"
    path.write_text(TRACE)
    return stack_trace.read_trace(path)


def test_the_trace_is_read_back(events):
    assert len(events) == 13
    assert events[0] == stack_trace.TraceEvent(0.0, "release", "fast", 0, "rt", "core0", "")
    assert events[-1].topic == "/out"
    assert stack_trace.task_names(events) == ["fast", "slow"]


def test_a_preempted_thread_goes_back_to_ready(events):
    # slow: ready at 0, runs from 1 ms, preempted at 5 ms, runs again from 6 ms, done at 7 ms
    assert stack_trace.timeline(events, "slow") == [
        (0.0, "ready"), (0.001, "running"), (0.005, "ready"), (0.006, "running"),
        (0.007, "sleeping")]
    running = stack_trace.intervals(events, "slow", "running")
    assert running == pytest.approx([(0.001, 0.004), (0.006, 0.001)])
    assert stack_trace.intervals(events, "slow", "ready") == pytest.approx(
        [(0.0, 0.001), (0.005, 0.001)])


def test_a_state_still_open_closes_at_the_end(events):
    # fast is sleeping from 6 ms to the end of the trace, 7 ms, or to the end given
    assert stack_trace.intervals(events, "fast", "sleeping")[-1] == pytest.approx((0.006, 0.001))
    assert stack_trace.intervals(events, "fast", "sleeping", end=0.01)[-1] == pytest.approx(
        (0.006, 0.004))


def test_the_chart_has_a_lane_per_task(events):
    matplotlib = pytest.importorskip("matplotlib")
    matplotlib.use("Agg")
    ax = stack_trace.plot_gantt(events, start=0.0, end=0.008)
    labels = [label.get_text() for label in ax.get_yticklabels()]
    assert labels == ["slow (core0)", "fast (core0)"]
    # in milliseconds
    assert ax.get_xlim() == pytest.approx((0.0, 8.0))


def test_the_command_line_writes_an_image(events, tmp_path):
    pytest.importorskip("matplotlib")
    trace = tmp_path / "trace.csv"
    output = tmp_path / "gantt.png"
    stack_trace.main([str(trace), "--output", str(output), "--tasks", "slow", "fast"])
    assert output.stat().st_size > 0
