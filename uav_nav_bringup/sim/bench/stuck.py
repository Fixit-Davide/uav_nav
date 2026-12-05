#!/usr/bin/env python3
"""Whether a run's stack is stuck: in a state no outcome can come from, so the run is ended
at once instead of flying out every leg's timeout (run_one.sh).

usage: stuck.py STACK_LOG            prints the reason and exits 0 if stuck now, else exits 1
       stuck.py --replay STACK_LOG   when the run would have been found stuck (for checking
                                     the rules on old logs), exit 0 if it would have

Stuck means either:
- the planner has not answered a plan request for PLANNER_S: the navigator logged
  "Planning ..." and the planner server logged nothing since (a plan takes at most
  solve_time 2 s plus the route). A planner thread that hung (AIT* looping on NaN samples
  before e09611b) left the navigator retrying and recovering for 7-10 minutes;
- the stack logged nothing at all for SILENT_S (the map server alone logs every few seconds).

The log's stamps are wall-clock time ([1796...]); "now" is the wall clock.
"""
import re
import sys
import time

PLANNER_S = 30.0
SILENT_S = 60.0
STAMP = re.compile(r'\] \[(\d{9,}\.\d+)\] \[([A-Za-z0-9_.]+)\]: (.*)')


def events(lines):
    for line in lines:
        m = STAMP.search(line)
        if m:
            yield float(m.group(1)), m.group(2), m.group(3)


class Watch:
    def __init__(self):
        self.last = None            # stamp of the last line
        self.pending = None         # first plan request the planner has not answered yet

    def add(self, t, node, msg):
        self.last = t
        if node.startswith('planner_server'):
            self.pending = None
        elif node == 'navigator' and msg.startswith('Planning') and self.pending is None:
            self.pending = t

    def stuck(self, now):
        if self.pending is not None and now - self.pending > PLANNER_S:
            return 'the planner has not answered a plan request for %.0f s' % (now - self.pending)
        if self.last is not None and now - self.last > SILENT_S:
            return 'the stack has logged nothing for %.0f s' % (now - self.last)
        return None


def main(argv):
    replay = argv[:1] == ['--replay']
    path = argv[-1]
    with open(path, errors='replace') as f:
        lines = f.readlines()
    w = Watch()
    if not replay:
        for e in events(lines):
            w.add(*e)
        why = w.stuck(time.time())
        if why:
            print(why)
            return 0
        return 1
    # Replay: check before each line, as if the watchdog had looked then.
    start = None
    for t, node, msg in events(lines):
        start = t if start is None else start
        why = w.stuck(t)
        if why:
            print('stuck %.0f s into the log: %s' % (t - start, why))
            return 0
        w.add(t, node, msg)
    return 1


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
