"""Keeps a copy of everything the robot prints, so it can be read back after a run.

Each module that should be logged does:
    from print_log import log_print as print
so its existing print(...) calls go through log_print without being changed: they still
print as normal, and the text is also stored (with the time it was printed) in `lines`.
main.py calls dump() when the file is stopped with Ctrl-C, to print the whole log again.

No hardware imports, so state_machine.py (which uses this) still runs on a laptop.
"""

try:
    from utime import ticks_ms          # on the Pico
except ImportError:                     # on a laptop (tests/route_test.py)
    from time import monotonic

    def ticks_ms():
        return int(monotonic() * 1000)

# Most lines kept. When full, the oldest line is dropped for each new one. The Pico has
# only ~190 KB of RAM, so an unlimited log could run out of memory on a long session.
# Raise it to keep more history; lower it if MemoryError appears.
LOG_MAX_LINES = 400

lines = []   # stored text, oldest first, each starting with "[<ms since power-on> ms]"

_builtin_print = print   # the real print, saved before any module shadows it


def log_print(*args, sep=" ", end="\n"):
    """Print exactly like print(), and also store the line with a timestamp. The
    timestamp only goes into the log, so the live output looks the same as before."""
    text = sep.join(str(a) for a in args)
    _builtin_print(text, end=end)
    lines.append("[%d ms] %s" % (ticks_ms(), text))
    if len(lines) > LOG_MAX_LINES:
        lines.pop(0)


def dump():
    """Print every stored line, oldest first."""
    _builtin_print("===== print log (%d lines) =====" % len(lines))
    for line in lines:
        _builtin_print(line)
    _builtin_print("===== end of print log =====")
