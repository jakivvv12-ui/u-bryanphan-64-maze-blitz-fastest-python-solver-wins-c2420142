"""64-Maze Blitz: fastest exact shortest-path solver.

Reads a batch of mazes from $MAKEFUN_INPUT_DIR/<id>.in (default /input,
the only file in that directory) and writes one answer line per maze to
$MAKEFUN_OUTPUT_DIR/<id>.out (default /output). Falls back to
stdin/stdout when the input directory holds no file (the listing's
sample check).

Method: bidirectional BFS on a flat grid padded with walls, so every
neighbour index is valid and no bounds check is needed. Both frontiers
expand one layer at a time (smaller frontier first); the search stops
as soon as the next layers' depths sum past the best path found, which
is provably safe: any undiscovered path is longer than that sum.
Distance arrays are plain int lists; the grid is a bytearray where
1 = open, 0 = wall.
"""

import os
import sys

_TRANS = bytes(1 if c in b".SE" else 0 for c in range(256))


def _expand(g, w, front, nd, d_mine, d_other):
    """Expand one BFS layer of `front` (nodes at depth nd-1).

    The grid doubles as the unvisited flag: a cell is claimed (set to
    0) by the first search that reaches it, so `g[v]` alone means
    "open and unvisited by either side". A claimed neighbour that the
    other search already reached still yields a meeting candidate.
    Returns (next_frontier, best_meeting) where best_meeting is the
    shortest S-E path found through a node touched by both searches,
    or a large sentinel.
    """
    nxt = []
    ap = nxt.append
    best = 1 << 30
    for u in front:
        v = u - 1
        if g[v]:
            g[v] = 0
            d_mine[v] = nd
            ap(v)
            dv = d_other[v]
            if dv >= 0:
                c = nd + dv
                if c < best:
                    best = c
        elif d_other[v] >= 0:
            c = nd + d_other[v]
            if c < best:
                best = c
        v = u + 1
        if g[v]:
            g[v] = 0
            d_mine[v] = nd
            ap(v)
            dv = d_other[v]
            if dv >= 0:
                c = nd + dv
                if c < best:
                    best = c
        elif d_other[v] >= 0:
            c = nd + d_other[v]
            if c < best:
                best = c
        v = u - w
        if g[v]:
            g[v] = 0
            d_mine[v] = nd
            ap(v)
            dv = d_other[v]
            if dv >= 0:
                c = nd + dv
                if c < best:
                    best = c
        elif d_other[v] >= 0:
            c = nd + d_other[v]
            if c < best:
                best = c
        v = u + w
        if g[v]:
            g[v] = 0
            d_mine[v] = nd
            ap(v)
            dv = d_other[v]
            if dv >= 0:
                c = nd + dv
                if c < best:
                    best = c
        elif d_other[v] >= 0:
            c = nd + d_other[v]
            if c < best:
                best = c
    return nxt, best


def _solve_maze(rows, r_count, c_count):
    w = c_count + 2
    n = (r_count + 2) * w
    g = bytearray(n)
    s = -1
    e = -1
    for r in range(r_count):
        row = rows[r]
        base = (r + 1) * w + 1
        g[base:base + c_count] = row.translate(_TRANS)
        j = row.find(b"S")
        if j >= 0:
            s = base + j
        j = row.find(b"E")
        if j >= 0:
            e = base + j
    d_s = [-1] * n
    d_e = [-1] * n
    d_s[s] = 0
    d_e[e] = 0
    g[s] = 0
    g[e] = 0
    f_s = [s]
    f_e = [e]
    ds = 0
    de = 0
    best = 1 << 30
    while f_s and f_e:
        if len(f_s) <= len(f_e):
            f_s, found = _expand(g, w, f_s, ds + 1, d_s, d_e)
            ds += 1
        else:
            f_e, found = _expand(g, w, f_e, de + 1, d_e, d_s)
            de += 1
        if found < best:
            best = found
        if ds + de > best:
            break
    return -1 if best == (1 << 30) else best


def solve(data):
    toks = data.split()
    t = int(toks[0])
    i = 1
    out = []
    for _ in range(t):
        r_count = int(toks[i])
        c_count = int(toks[i + 1])
        i += 2
        rows = toks[i:i + r_count]
        i += r_count
        out.append(str(_solve_maze(rows, r_count, c_count)))
    return ("\n".join(out) + "\n").encode()


def main():
    in_dir = os.environ.get("MAKEFUN_INPUT_DIR", "/input")
    out_dir = os.environ.get("MAKEFUN_OUTPUT_DIR", "/output")
    if os.path.isdir(in_dir):
        names = sorted(os.listdir(in_dir))
        if names:
            name = names[0]
            with open(os.path.join(in_dir, name), "rb") as f:
                data = f.read()
            out_name = name[:-3] + ".out" if name.endswith(".in") else name + ".out"
            os.makedirs(out_dir, exist_ok=True)
            with open(os.path.join(out_dir, out_name), "wb") as f:
                f.write(solve(data))
            return
    sys.stdout.buffer.write(solve(sys.stdin.buffer.read()))


if __name__ == "__main__":
    main()
