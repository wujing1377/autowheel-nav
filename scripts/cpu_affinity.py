"""Topology-aware CPU core affinity and BLAS/OpenMP thread governance.

Detects hybrid P-core / E-core systems (e.g. Intel 12th-gen i7-12650H: P-cores
0-11 @ 4.6-4.7 GHz, E-cores 12-15 @ 3.5 GHz) via sysfs cpufreq max frequencies
and assigns non-overlapping CPU sets across three runtime tiers:

- realtime:   ESP32 base + Xbox gamepad (dedicated P-core, 1 thread)
- compute:    NDT 3D scan matching, EKF, perception, Nav2 MPPI, sensors
              (remaining P-cores, OMP_NUM_THREADS capped to prevent E-core
              barrier stragglers and oversubscription)
- background: web_server, rosbridge, rosbag, Gazebo GUI, helper nodes
              (dedicated E-cores on hybrid CPUs, or tail cores on >=8-core
              homogeneous CPUs; 1 thread)

Falls back gracefully without pinning on small (<8 CPU) systems while still
capping OpenMP/BLAS thread pools.
"""

from functools import lru_cache
import os
from pathlib import Path


def _parse_cpu_list(text):
    cpus = []
    for part in text.strip().split(','):
        if not part:
            continue
        if '-' in part:
            lo, hi = part.split('-', 1)
            cpus.extend(range(int(lo), int(hi) + 1))
        else:
            cpus.append(int(part))
    return sorted(set(cpus))


def _online_cpus():
    online_path = Path('/sys/devices/system/cpu/online')
    try:
        if online_path.is_file():
            cpus = _parse_cpu_list(online_path.read_text())
            if cpus:
                return cpus
    except OSError:
        pass
    try:
        return sorted(os.sched_getaffinity(0))
    except (AttributeError, OSError):
        count = os.cpu_count() or 1
        return list(range(count))


def _cpu_max_freqs(cpus):
    freqs = {}
    for cpu in cpus:
        path = Path(f'/sys/devices/system/cpu/cpu{cpu}/cpufreq/cpuinfo_max_freq')
        try:
            freqs[cpu] = int(path.read_text().strip())
        except (OSError, ValueError):
            pass
    return freqs


@lru_cache(maxsize=1)
def detect_topology():
    cpus = _online_cpus()
    freqs = _cpu_max_freqs(cpus)
    if len(freqs) == len(cpus) and freqs:
        peak = max(freqs.values())
        low = min(freqs.values())
        # Hybrid P+E core system when max frequency spread exceeds 15%.
        if peak > 0 and (peak - low) / peak >= 0.15:
            threshold = low + (peak - low) * 0.5
            p_cpus = sorted(c for c, f in freqs.items() if f >= threshold)
            e_cpus = sorted(c for c, f in freqs.items() if f < threshold)
            if len(p_cpus) >= 4 and len(e_cpus) >= 2:
                return {
                    'hybrid': True,
                    'all': tuple(cpus),
                    'realtime': tuple(p_cpus[:2]),
                    'compute': tuple(p_cpus[2:]),
                    'background': tuple(e_cpus),
                }
    if len(cpus) >= 8:
        return {
            'hybrid': False,
            'all': tuple(cpus),
            'realtime': tuple(cpus[:2]),
            'compute': tuple(cpus[:-2]),
            'background': tuple(cpus[-2:]),
        }
    return {
        'hybrid': False,
        'all': tuple(cpus),
        'realtime': None,
        'compute': None,
        'background': None,
    }


def role_affinity(role):
    topo = detect_topology()
    cpus = topo.get(role)
    return set(cpus) if cpus else None


def role_omp_threads(role):
    if role in ('realtime', 'background'):
        return 1
    topo = detect_topology()
    pool = topo.get('compute') or topo['all']
    return min(4, max(2, len(pool) // 2)) if len(pool) >= 4 else max(1, len(pool))


def role_env(base_env, role):
    env = dict(base_env)
    env['OMP_WAIT_POLICY'] = 'PASSIVE'
    env['OMP_NUM_THREADS'] = str(role_omp_threads(role))
    env['OPENBLAS_NUM_THREADS'] = '1'
    env['MKL_NUM_THREADS'] = '1'
    env['NUMEXPR_NUM_THREADS'] = '1'
    return env
