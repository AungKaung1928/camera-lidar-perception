"""Second implementation of both LiDAR edge masks, to check clp/edges.py. Shares no code with it.

Works in 64 bit, compares every pair of points on neighbouring rings, and finds the ring starts from the
geometry: one laser sweeps a cone, so its points lie on a line z = a * rho + b. The script named on the
command line then runs unchanged on these masks:

    PYTHONPATH=. python scripts/second_edges.py scripts/score_optimum.py --calib ... --out ...

It checks the edge code only; scoring, search and decision rules are the same scripts.
"""
import runpy
import sys

import numpy as np


def ring_starts(points, first=500, run=40):
    """Index of the first point of every ring: walk along the scan until the points leave the line of the ring so far."""
    x = points[:, :3].astype(np.float64)
    rho, z, n = np.hypot(x[:, 0], x[:, 1]), x[:, 2], len(x)
    w = 1 / np.maximum(rho, 1)
    starts, s = [0], 0
    while True:
        e = min(s + first, n)
        for _ in range(12):
            part, ok = slice(s, e), np.ones(e - s, bool)
            for _ in range(4):                                       # weighted line fit without outliers
                a = np.c_[rho[part][ok], np.ones(ok.sum())] * w[part][ok, None]
                c = np.linalg.lstsq(a, z[part][ok] * w[part][ok], rcond=None)[0]
                ok = np.abs(z[part] - c[0] * rho[part] - c[1]) * w[part] < 0.004
                if ok.sum() < 50:
                    ok[:] = True
                    break
            end = min(s + 2600, n)
            off = np.abs(z[s:end] - c[0] * rho[s:end] - c[1]) * w[s:end] > 0.0025
            total = np.r_[0, np.cumsum(off)]
            k = np.flatnonzero(total[run:] - total[:-run] >= 0.95 * run)
            k = k[k > 200]
            new = s + (int(k[0]) if len(k) else end - s)
            if new == e:
                break
            e = new
        if e >= n:
            break
        while e < n and not off[e - s]:
            e += 1
        starts.append(e)
        s = e
        if n - s < 60:
            break
    return starts


def laser_order(points, starts):
    """Ring numbers sorted by the slope of their cone. Needs the raw scan: deskewed points are not on a cone."""
    x = points.astype(np.float64)
    rho, b = np.hypot(x[:, 0], x[:, 1]), np.r_[starts, len(x)]
    k = [i for i in range(len(starts)) if b[i + 1] - b[i] > 50]
    return [k[i] for i in np.argsort([np.polyfit(rho[b[i]:b[i + 1]], x[b[i]:b[i + 1], 2], 1)[0] for i in k])]


def scan_order_mask(points, starts, jump=0.5):
    """A point is an edge if the point before or after it on the same ring is more than `jump` farther away."""
    x = points[:, :3].astype(np.float64)
    r, out = np.sqrt((x ** 2).sum(1)), np.zeros(len(x), bool)
    for a, b in zip(starts, [*starts[1:], len(x)]):
        ring = np.r_[-np.inf, r[a:b], -np.inf]                       # no neighbour beyond either end
        out[a:b] = np.maximum(ring[:-2], ring[2:]) - r[a:b] > jump
    return out


def object_top_mask(points, starts, order, jump=0.5, daz=0.5, ground=-1.4):
    """A point above `ground` is an edge if the nearest-azimuth point on the ring above or below is more than `jump` farther away."""
    x = points.astype(np.float64)
    rho, r = np.hypot(x[:, 0], x[:, 1]), np.sqrt((x[:, :3] ** 2).sum(1))
    u, b = x[:, :2] / np.maximum(rho, 1e-9)[:, None], np.r_[starts, len(x)]
    rings = [np.arange(b[i], b[i + 1]) for i in order]
    out, limit = np.zeros(len(x), bool), 2 * np.sin(np.deg2rad(daz) / 2)
    for i, a in enumerate(rings):
        for j in (i - 1, i + 1):
            if 0 <= j < len(rings):
                near = rings[j][(u[a] @ u[rings[j]].T).argmax(1)]
                out[a] |= (np.linalg.norm(u[a] - u[near], axis=1) < limit) & (r[near] - r[a] > jump)
    return out & (x[:, 2] > ground)


if __name__ == "__main__":
    import clp.edges
    import clp.kitti
    known, read = {}, clp.kitti.read_velodyne

    def read_and_split(path):
        p = read(path)
        s = ring_starts(p)
        known[p[:, 2].tobytes()] = s, laser_order(p, s)              # z is the key: deskewing does not change it
        return p
    clp.kitti.read_velodyne = read_and_split
    clp.edges.depth_edge_mask = lambda p: scan_order_mask(p, known[p[:, 2].tobytes()][0])
    clp.edges.cross_ring_edge_mask = lambda p: object_top_mask(p, *known[p[:, 2].tobytes()])
    sys.argv = sys.argv[1:]
    sys.path.insert(0, "scripts")
    runpy.run_path(sys.argv[0], run_name="__main__")
