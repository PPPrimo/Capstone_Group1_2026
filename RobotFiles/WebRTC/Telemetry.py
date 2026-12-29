import time

import psutil

_cpu_load = psutil.cpu_percent(interval=None)
_cpu_time = time.monotonic()


def cpu_load():
    """System-wide utilization across all cores, in percent."""
    global _cpu_load, _cpu_time
    now = time.monotonic()
    if now - _cpu_time >= 0.5:
        _cpu_load = psutil.cpu_percent(interval=None)
        _cpu_time = now
    return _cpu_load
