"""64-Maze Blitz solver: hybrid run-graph / bitboard / deque BFS.

The newline at the end of each input row doubles as a wall column, so a
maze slice of the raw input is already a padded grid with stride C+1.

Method choice per maze, from a cheap 18-row sample:
- few long horizontal runs (open grids, serpentine corridors): Dijkstra
  over run intervals, where entering a run at a column costs the walk
  along the run;
- small mazes: bidirectional bitboard BFS (one bit per cell in a
  Python int, frontier expansion in C);
- otherwise single-side bitboard BFS from the lower-index end, switching
  to a flat-array deque BFS when the frontier stays corridor-thin.

Reads the single file in /input, writes answers to /output/<id>.out.
Every method is exact: the answer is the true fewest-step distance,
or -1 when the exit is unreachable.
"""

import os
from _bisect import bisect_left
from _heapq import heappop, heappush

# '#' and '\n' -> '0', everything else -> '1' (binary packing table)
_TAB = bytes([48 if i in (35, 10) else 49 for i in range(256)])
# '#' and '\n' -> 1 (blocked), everything else -> 0
_WT = bytes([1 if i in (35, 10) else 0 for i in range(256)])


def run_solve(data, rows_n, cols, start, end, wall_frac):
    """Dijkstra over horizontal open runs; None if there are too many."""
    stride = cols + 1
    rows = data[start:end].split(b"\n")
    s = data.find(b"S", start, end) - start
    e = data.find(b"E", start, end) - start
    s_row, s_col = s // stride, s % stride
    e_row, e_col = e // stride, e % stride
    run_row = []
    run_lo = []
    run_hi = []
    row_runs = []
    row_starts = []
    s_run = e_run = -1
    for r in range(rows_n):
        row = rows[r]
        ids = []
        starts = []
        if wall_frac < 0.05:
            col = 0
            for part in row.split(b"#"):
                ln = len(part)
                if ln:
                    rid = len(run_row)
                    run_row.append(r)
                    run_lo.append(col)
                    run_hi.append(col + ln - 1)
                    ids.append(rid)
                    starts.append(col)
                    if r == s_row and col <= s_col < col + ln:
                        s_run = rid
                    if r == e_row and col <= e_col < col + ln:
                        e_run = rid
                    if rid >= 260:
                        return None
                col += ln + 1
        else:
            pos = 0
            while True:
                a = row.find(b".", pos)
                b = row.find(b"S", pos)
                c = row.find(b"E", pos)
                lo = a
                if b >= 0 and (lo < 0 or b < lo):
                    lo = b
                if c >= 0 and (lo < 0 or c < lo):
                    lo = c
                if lo < 0:
                    break
                hi = row.find(b"#", lo)
                if hi < 0:
                    hi = cols
                rid = len(run_row)
                run_row.append(r)
                run_lo.append(lo)
                run_hi.append(hi - 1)
                ids.append(rid)
                starts.append(lo)
                if r == s_row and lo <= s_col < hi:
                    s_run = rid
                if r == e_row and lo <= e_col < hi:
                    e_run = rid
                if rid >= 260:
                    return None
                pos = hi
        row_runs.append(ids)
        row_starts.append(starts)
    heap = [(0, s_run, s_col)]
    best = {}
    ans = None
    pops = 0
    while heap:
        d, rid, col = heappop(heap)
        if ans is not None and d >= ans:
            break
        pops += 1
        if pops > 600:
            return None
        key = (rid << 7) | col
        if best.get(key, 1 << 30) <= d:
            continue
        best[key] = d
        if rid == e_run:
            cand = d + abs(col - e_col)
            if ans is None or cand < ans:
                ans = cand
            continue
        r = run_row[rid]
        lo = run_lo[rid]
        hi = run_hi[rid]
        for nr in (r - 1, r + 1):
            if nr < 0 or nr >= rows_n:
                continue
            starts = row_starts[nr]
            ids = row_runs[nr]
            i = bisect_left(starts, hi + 1) - 1
            while i >= 0:
                nid = ids[i]
                nlo = run_lo[nid]
                nhi = run_hi[nid]
                if nhi < lo:
                    break
                entry = col if nlo <= col <= nhi else (nlo if col < nlo else nhi)
                nd = d + abs(col - entry) + 1
                if best.get((nid << 7) | entry, 1 << 30) > nd:
                    heappush(heap, (nd, nid, entry))
                i -= 1
    return -1 if ans is None else ans


def deque_single(data, cols, start, end):
    stride = cols + 1
    blocked = bytearray(b"\x01" * stride)
    blocked += data[start:end].translate(_WT)
    blocked += b"\x01" * stride
    s = data.find(b"S", start, end) - start + stride
    e = data.find(b"E", start, end) - start + stride
    blocked[s] = 1
    cur = [s]
    dist = 0
    while cur:
        nxt = []
        ap = nxt.append
        dist += 1
        for n in cur:
            m = n - 1
            if not blocked[m]:
                if m == e:
                    return dist
                blocked[m] = 1
                ap(m)
            m = n + 1
            if not blocked[m]:
                if m == e:
                    return dist
                blocked[m] = 1
                ap(m)
            m = n - stride
            if not blocked[m]:
                if m == e:
                    return dist
                blocked[m] = 1
                ap(m)
            m = n + stride
            if not blocked[m]:
                if m == e:
                    return dist
                blocked[m] = 1
                ap(m)
        cur = nxt
    return -1


def deque_bi(data, cols, start, end):
    stride = cols + 1
    blocked = bytearray(b"\x01" * stride)
    blocked += data[start:end].translate(_WT)
    blocked += b"\x01" * stride
    s = data.find(b"S", start, end) - start + stride
    e = data.find(b"E", start, end) - start + stride
    blocked[s] = 2
    blocked[e] = 3
    fa = [s]
    fb = [e]
    da = db = 0
    while fa and fb:
        if len(fa) <= len(fb):
            da += 1
            nxt = []
            ap = nxt.append
            for n in fa:
                m = n - 1
                v = blocked[m]
                if v == 0:
                    blocked[m] = 2
                    ap(m)
                elif v == 3:
                    return da + db
                m = n + 1
                v = blocked[m]
                if v == 0:
                    blocked[m] = 2
                    ap(m)
                elif v == 3:
                    return da + db
                m = n - stride
                v = blocked[m]
                if v == 0:
                    blocked[m] = 2
                    ap(m)
                elif v == 3:
                    return da + db
                m = n + stride
                v = blocked[m]
                if v == 0:
                    blocked[m] = 2
                    ap(m)
                elif v == 3:
                    return da + db
            fa = nxt
        else:
            db += 1
            nxt = []
            ap = nxt.append
            for n in fb:
                m = n - 1
                v = blocked[m]
                if v == 0:
                    blocked[m] = 3
                    ap(m)
                elif v == 2:
                    return da + db
                m = n + 1
                v = blocked[m]
                if v == 0:
                    blocked[m] = 3
                    ap(m)
                elif v == 2:
                    return da + db
                m = n - stride
                v = blocked[m]
                if v == 0:
                    blocked[m] = 3
                    ap(m)
                elif v == 2:
                    return da + db
                m = n + stride
                v = blocked[m]
                if v == 0:
                    blocked[m] = 3
                    ap(m)
                elif v == 2:
                    return da + db
            fb = nxt
    return -1


def bit_bi(data, cols, start, end):
    stride = cols + 1
    padded = b"0" * stride + data[start:end].translate(_TAB) + b"0" * stride
    open_mask = int(padded[::-1], 2)
    s = data.find(b"S", start, end) - start + stride
    e = data.find(b"E", start, end) - start + stride
    fa = 1 << s
    fb = 1 << e
    unvisited = open_mask ^ fa ^ fb
    da = db = 0
    while True:
        raw = (fa << 1) | (fa >> 1) | (fa << stride) | (fa >> stride)
        if raw & fb:
            return da + db + 1
        fa = raw & unvisited
        if not fa:
            return -1
        unvisited ^= fa
        da += 1
        raw = (fb << 1) | (fb >> 1) | (fb << stride) | (fb >> stride)
        if raw & fa:
            return da + db + 1
        fb = raw & unvisited
        if not fb:
            return -1
        unvisited ^= fb
        db += 1


def bit_single(data, cols, start, end, wall_frac):
    stride = cols + 1
    padded = b"0" * stride + data[start:end].translate(_TAB) + b"0" * stride
    open_mask = int(padded[::-1], 2)
    s = data.find(b"S", start, end) - start + stride
    e = data.find(b"E", start, end) - start + stride
    if s > e:
        s, e = e, s
    cur = 1 << s
    goal = 1 << e
    unvisited = open_mask ^ cur
    dist = 0
    small = False
    while True:
        if cur & goal:
            return dist
        cur = ((cur << 1) | (cur >> 1) | (cur << stride) | (cur >> stride)) & unvisited
        if not cur:
            return -1
        unvisited ^= cur
        dist += 1
        if dist == 16:
            small = cur.bit_count() <= 3
        elif dist == 32 and small and wall_frac > 0.4 and cur.bit_count() <= 3:
            if wall_frac > 0.49:
                return deque_single(data, cols, start, end)
            return deque_bi(data, cols, start, end)


def solve_maze(data, rows_n, cols, start, end):
    cells = rows_n * cols
    if cells <= 2500:
        return bit_bi(data, cols, start, end)
    stride = cols + 1
    parts = []
    for r0 in (0, rows_n // 2 - 3, rows_n - 6):
        if r0 < 0:
            r0 = 0
        parts.append(data[start + r0 * stride:start + (r0 + 6) * stride])
    sample = b"".join(parts)
    wall_frac = sample.count(b"#") / len(sample)
    if wall_frac < 0.05 or wall_frac > 0.4:
        runs = (
            sample.count(b"#.")
            + sample.count(b"#S")
            + sample.count(b"#E")
            + sample.count(b"\n.")
            + sample.count(b"\nS")
            + sample.count(b"\nE")
        )
        if runs <= 40:
            ans = run_solve(data, rows_n, cols, start, end, wall_frac)
            if ans is not None:
                return ans
    return bit_single(data, cols, start, end, wall_frac)


def solve(data):
    nl = data.find(b"\n")
    total = int(data[:nl])
    pos = nl + 1
    out = []
    for _ in range(total):
        sp = data.find(b" ", pos)
        nl = data.find(b"\n", sp)
        rows_n = int(data[pos:sp])
        cols = int(data[sp + 1:nl])
        start = nl + 1
        end = start + rows_n * (cols + 1)
        out.append(str(solve_maze(data, rows_n, cols, start, end)))
        pos = end
    return "\n".join(out)


def main():
    name = os.listdir("/input")[0]
    with open("/input/" + name, "rb") as f:
        data = f.read()
    answers = solve(data)
    os.makedirs("/output", exist_ok=True)
    stem = name[:-3] if name.endswith(".in") else os.path.splitext(name)[0]
    with open("/output/" + stem + ".out", "w") as f:
        f.write(answers + "\n")


main()
