#!/usr/bin/env python3
"""按进程采样 CPU 与内存：cpu 以单个逻辑核为 100%，内存为 RSS（不与 PSS 混用）。

只统计当前用户下命令行匹配的进程；直到收到 SIGINT/SIGTERM 或到达 --duration 后写出 JSON。
"""
import argparse
import json
import signal
import time
from pathlib import Path

import numpy as np
import psutil

GROUPS = {
    'pointlio_frontend': 'pointlio_mapping',
    'rm27_backend': 'rm27_backend_node',
    'planner': 'planner_server_mt',
    'controller': 'controller_server',
    'gazebo': 'gz sim',
}


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--output', type=Path, required=True)
    p.add_argument('--period', type=float, default=1.)
    p.add_argument('--duration', type=float, default=3600.)
    args = p.parse_args()
    stop = {'flag': False}
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stop.__setitem__('flag', True))
    tracked, rows = {}, []
    start = time.monotonic()
    while not stop['flag'] and time.monotonic() - start < args.duration:
        for proc in psutil.process_iter(['pid', 'cmdline', 'username']):
            if proc.pid in tracked or proc.info['username'] != psutil.Process().username():
                continue
            cmd = ' '.join(proc.info['cmdline'] or [])
            for group, needle in GROUPS.items():
                if needle in cmd and 'sample_process_cpu' not in cmd and not cmd.startswith('/bin/sh'):
                    tracked[proc.pid] = (group, proc); proc.cpu_percent(None)
        time.sleep(args.period)
        row = {'t': round(time.monotonic() - start, 2)}
        for pid, (group, proc) in list(tracked.items()):
            try:
                row[group + '_cpu'] = row.get(group + '_cpu', 0.) + proc.cpu_percent(None)
                row[group + '_rss_mb'] = row.get(group + '_rss_mb', 0.) + proc.memory_info().rss / 2**20
            except psutil.NoSuchProcess:
                tracked.pop(pid)
        rows.append(row)
    summary = {}
    for group in GROUPS:
        cpu = np.array([r[group + '_cpu'] for r in rows if group + '_cpu' in r])
        rss = np.array([r[group + '_rss_mb'] for r in rows if group + '_rss_mb' in r])
        if len(cpu):
            third = max(1, len(cpu) // 3)
            summary[group] = dict(samples=int(len(cpu)), cpu_mean=float(cpu.mean()), cpu_p95=float(np.percentile(cpu, 95)),
                                  cpu_max=float(cpu.max()), cpu_mean_first_third=float(cpu[:third].mean()),
                                  cpu_mean_last_third=float(cpu[-third:].mean()), rss_mb_last=float(rss[-1]),
                                  rss_mb_max=float(rss.max()))
    args.output.write_text(json.dumps(dict(cpu_unit='percent of one logical core', logical_cores=psutil.cpu_count(),
                                           summary=summary, rows=rows), indent=1))
    print(json.dumps(summary, indent=2))


if __name__ == '__main__':
    main()
