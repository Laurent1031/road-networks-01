"""32 Road Networks: multi-source Dijkstra over up to 32 directed maps.

For each map, prints the number of nodes reachable from any hub and the
sum of their shortest distances from the nearest hub.

Speed notes:
- The whole input is parsed in one C-level pass: separators are
  translated to commas and the result is read as a JSON array by the
  _json C scanner (measured ~40% faster than map(int, bytes.split())
  on the practice input, import included). Any scanner failure falls
  back to map(int, bytes.split()).
- Roads are packed into single ints (target << 20 | weight; weight is at
  most 1,000,000 < 2**20) in per-node adjacency lists, so building and
  scanning them avoids tuple allocation/unpacking.
- Heap entries are packed ints too (distance << 13 | node; node < 5000
  < 2**13), so heap comparisons are plain int comparisons.
- _heapq (the C module) is imported directly instead of heapq, whose
  Python source would be recompiled on every run in the read-only
  sandbox.
- Stale heap entries are skipped by comparing against the distance
  array; the scan stops as soon as every node has settled.
"""

from os import environ, listdir
from _heapq import heappop, heappush, heapify
from _json import make_scanner

INF = 1 << 62
WMASK = (1 << 20) - 1
_SEPARATORS = bytes.maketrans(b" \n", b",,")


class _ScanContext:
    """The attributes _json.make_scanner reads from its context."""

    object_hook = None
    object_pairs_hook = None
    parse_int = int
    parse_float = float
    parse_constant = float
    strict = True
    memo = {}


def parse(raw):
    """Parse every integer in the input into one flat list."""
    try:
        body = raw.translate(_SEPARATORS)
        if body.endswith(b","):
            body = body[:-1]
        context = _ScanContext()
        return make_scanner(context)((b"[" + body + b"]").decode(), 0)[0]
    except Exception:
        return list(map(int, raw.split()))


def solve(data):
    """data: flat list of ints. Returns the output text."""
    out = []
    append = out.append
    push = heappush
    pop = heappop
    pos = 1
    for _ in range(data[0]):
        n = data[pos]
        m = data[pos + 1]
        s = data[pos + 2]
        pos += 3
        hubs = data[pos:pos + s]
        pos += s

        end = pos + 3 * m
        us = data[pos:end:3]
        vs = data[pos + 1:end:3]
        ws = data[pos + 2:end:3]
        pos = end
        if m > 2 * n * n:
            # Very dense map: most roads run beside another road between
            # the same two nodes. Keep only the shortest per pair in a
            # matrix, then expand it; Dijkstra then scans at most n*n
            # roads instead of m. (Measured: wins when m > 2*n*n.)
            mat = [[INF] * n for _ in range(n)]
            for u, v, w in zip(us, vs, ws):
                row = mat[u]
                if w < row[v]:
                    row[v] = w
            for u in range(n):
                mat[u][u] = INF  # self-loops can never improve a distance
            adj = [[(v << 20) | w for v, w in enumerate(row) if w != INF]
                   for row in mat]
        else:
            adj = [[] for _ in range(n)]
            for u, v, w in zip(us, vs, ws):
                adj[u].append((v << 20) | w)

        dist = [INF] * n
        heap = []
        for h in hubs:
            dist[h] = 0
            heap.append(h)  # packed entry: distance 0 << 13 | hub
        heapify(heap)

        count = 0
        total = 0
        while heap:
            entry = pop(heap)
            d = entry >> 13
            u = entry & 8191
            if d != dist[u]:
                continue
            count += 1
            total += d
            if count == n:
                break
            for code in adj[u]:
                v = code >> 20
                nd = d + (code & WMASK)
                if nd < dist[v]:
                    dist[v] = nd
                    push(heap, (nd << 13) | v)
        append(f"{count} {total}")
    return "\n".join(out) + "\n"


def main():
    in_dir = environ.get("MAKEFUN_INPUT_DIR") or "/input"
    out_dir = environ.get("MAKEFUN_OUTPUT_DIR") or "/output"
    name = listdir(in_dir)[0]
    with open(in_dir + "/" + name, "rb") as f:
        raw = f.read()
    data = parse(raw)
    result = solve(data)
    if name.endswith(".in"):
        name = name[:-3] + ".out"
    else:
        name = name + ".out"
    with open(out_dir + "/" + name, "w", encoding="utf-8", newline="\n") as f:
        f.write(result)


if __name__ == "__main__":
    main()
