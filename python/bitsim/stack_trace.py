"""The trace of a software-stack simulation, as a Gantt chart.

bitsim's C++ StackSimulation keeps a trace of every job and message, and StackReport.write_trace()
writes it to a CSV file: time [s], event, task, job, process, core, topic. This module reads that
file, gives each task's thread its states over time, as StackReport.timeline() does in C++, and
draws them: a lane per task, its running time in the colour of its core, its waits for the core in
grey, missed deadlines in red and publications as ticks, on an axis in milliseconds.

    from bitsim.stack_trace import read_trace, plot_gantt
    events = read_trace("trace.csv")
    ax = plot_gantt(events, start=0.0, end=0.1)
    ax.figure.savefig("gantt.png")

or, from the command line:

    python -m bitsim.stack_trace trace.csv --output gantt.png --from 0 --to 0.1

The plot needs matplotlib; reading the trace does not.
"""

import argparse
import csv
from collections import namedtuple

__all__ = ["TraceEvent", "read_trace", "task_names", "timeline", "intervals", "plot_gantt",
           "main"]

TraceEvent = namedtuple("TraceEvent", ["time", "event", "task", "job", "process", "core", "topic"])

# The states of a task's thread, as the C++ TaskState names them
SLEEPING, READY, RUNNING = "sleeping", "ready", "running"

# The chart's time axis is in milliseconds
MS = 1000.0

# The colours: a task's waits, its missed deadlines, its publications
READY_COLOUR = "#c8c8c8"
MISS_COLOUR = "#d62728"
PUBLISH_COLOUR = "#202020"


def read_trace(path):
    """The events of a trace CSV file, in order, as TraceEvent"""
    with open(path, newline="") as f:
        return [TraceEvent(float(row["time"]), row["event"], row["task"], int(row["job"]),
                           row["process"], row["core"], row["topic"])
                for row in csv.DictReader(f)]


def task_names(events):
    """The tasks of the trace, in the order they first appear"""
    names = []
    for event in events:
        if event.task not in names:
            names.append(event.task)
    return names


def timeline(events, task):
    """The states of a task's thread, [(time, state)]: sleeping from 0, then every change.

    As StackReport::timeline() in C++: a release makes a sleeping thread ready, a start or a
    resumption makes it run, a preemption makes it ready, and a finish makes it ready if another
    job is released, else sleeping.
    """
    changes = [(0.0, SLEEPING)]
    pending = 0

    def change(time, state):
        if changes[-1][1] == state:
            return
        if changes[-1][0] == time:
            changes[-1] = (time, state)
        else:
            changes.append((time, state))

    for event in events:
        if event.task != task:
            continue
        if event.event == "release":
            pending += 1
            if pending == 1:
                change(event.time, READY)
        elif event.event in ("start", "resume"):
            change(event.time, RUNNING)
        elif event.event == "preempt":
            change(event.time, READY)
        elif event.event == "finish":
            pending -= 1
            change(event.time, READY if pending > 0 else SLEEPING)
    return changes


def intervals(events, task, state, end=None):
    """The intervals a task's thread was in a state, [(start, duration)].

    One still open at the end of the trace closes at end, by default the time of the last event.
    """
    if end is None:
        end = events[-1].time if events else 0.0
    changes = timeline(events, task)
    found = []
    for (time, current), (next_time, _) in zip(changes, changes[1:] + [(end, None)]):
        if current == state and next_time > time:
            found.append((time, next_time - time))
    return found


def _core_of(events, task):
    return next((e.core for e in events if e.task == task and e.core), "")


def plot_gantt(events, tasks=None, start=None, end=None, ax=None, show_messages=True):
    """Draw the tasks' states as a Gantt chart, a lane per task, and return the axes.

    The time axis is in milliseconds.
    tasks: the tasks to draw, top to bottom; all, in the order they first appear, by default.
    start, end: the interval to draw [s]; the whole trace by default.
    ax: the matplotlib axes to draw on; a new figure by default.
    show_messages: whether to tick the times a task published.
    """
    import matplotlib.pyplot as plt
    from matplotlib.lines import Line2D
    from matplotlib.patches import Patch

    tasks = task_names(events) if tasks is None else list(tasks)
    trace_end = events[-1].time if events else 0.0
    start = 0.0 if start is None else start
    end = trace_end if end is None else end
    if ax is None:
        _, ax = plt.subplots(figsize=(10, 0.5 * len(tasks) + 1.5))

    cores = []
    for task in tasks:
        core = _core_of(events, task)
        if core not in cores:
            cores.append(core)
    colours = {core: plt.get_cmap("tab10")(i % 10) for i, core in enumerate(cores)}

    height = 0.6
    for lane, task in enumerate(reversed(tasks)):
        y = lane - 0.5 * height
        core = _core_of(events, task)
        for state, colour in ((READY, READY_COLOUR), (RUNNING, colours[core])):
            bars = [(MS * time, MS * duration)
                    for time, duration in intervals(events, task, state, trace_end)]
            ax.broken_barh(bars, (y, height), facecolors=colour)
        misses = [MS * e.time for e in events if e.task == task and e.event == "deadline_miss"]
        if misses:
            ax.plot(misses, [lane] * len(misses), "x", color=MISS_COLOUR, markersize=8,
                    markeredgewidth=2)
        if show_messages:
            published = [MS * e.time for e in events if e.task == task and e.event == "publish"]
            if published:
                ax.plot(published, [lane + 0.5 * height] * len(published), "|",
                        color=PUBLISH_COLOUR, markersize=6)

    ax.set_yticks(range(len(tasks)))
    ax.set_yticklabels([f"{task} ({_core_of(events, task)})" for task in reversed(tasks)])
    ax.set_xlim(MS * start, MS * end)
    ax.set_ylim(-0.75, len(tasks) - 0.25)
    ax.set_xlabel("time [ms]")
    ax.grid(axis="x", alpha=0.3)
    legend = [Patch(facecolor=colours[core], label=f"running on {core}") for core in cores]
    legend.append(Patch(facecolor=READY_COLOUR, label="ready, waiting for the core"))
    if show_messages:
        legend.append(Line2D([], [], color=PUBLISH_COLOUR, marker="|", linestyle="",
                             label="published"))
    ax.legend(handles=legend, loc="upper center", bbox_to_anchor=(0.5, -0.25),
              ncol=len(legend), fontsize=8, frameon=False)
    return ax


def main(argv=None):
    """The command line: draw a trace CSV file, to a file or a window"""
    parser = argparse.ArgumentParser(prog="python -m bitsim.stack_trace",
                                     description="Draw a StackSimulation trace as a Gantt chart")
    parser.add_argument("trace", help="the CSV file StackReport.write_trace() wrote")
    parser.add_argument("--output", help="the image to write; a window by default")
    parser.add_argument("--from", dest="start", type=float, help="the start of the chart [s]")
    parser.add_argument("--to", dest="end", type=float, help="the end of the chart [s]")
    parser.add_argument("--tasks", nargs="+", help="the tasks to draw, top to bottom")
    parser.add_argument("--title", help="the chart's title")
    args = parser.parse_args(argv)

    import matplotlib
    if args.output:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    ax = plot_gantt(read_trace(args.trace), args.tasks, args.start, args.end)
    if args.title:
        ax.set_title(args.title)
    ax.figure.tight_layout()
    if args.output:
        ax.figure.savefig(args.output, dpi=110)
    else:
        plt.show()


if __name__ == "__main__":
    main()
