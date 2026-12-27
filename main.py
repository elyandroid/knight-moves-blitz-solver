import os
import sys

# Translation table for board rows: '.' / 'S' / 'G' -> 0 (open), else 1 (blocked).
_TABLE = bytes(0 if c in b".SG" else 1 for c in range(256))
# Same idea for the bitboard: open -> '1', blocked -> '0'.
_BITS = bytes(49 if c in b".SG" else 48 for c in range(256))


def _bitboard_board(rows, h, w, sr, sc, gr, gc):
    # One bit per cell in a Python int, with a two-cell blocked border so
    # knight shifts that leave the board land on border bits, which the
    # open mask then removes. Each BFS level is a handful of big-int
    # shifts and ORs, done in C.
    for r, c in ((sr, sc), (gr, gc)):
        degree = 0
        for dr, dc in ((1, 2), (2, 1), (-1, 2), (-2, 1),
                       (1, -2), (2, -1), (-1, -2), (-2, -1)):
            nr, nc = r + dr, c + dc
            if 0 <= nr < h and 0 <= nc < w and rows[nr][nc] != 35:
                degree += 1
        if not degree:
            return -1
    w2 = w + 4
    border = b"0" * w2
    parts = [border, border]
    for row in rows:
        parts.append(b"00" + row.translate(_BITS) + b"00")
    parts.append(border)
    parts.append(border)
    bits = b"".join(parts)
    total = len(bits)
    allowed = int(bits, 2)
    frontier = 1 << (total - 1 - ((sr + 2) * w2 + sc + 2))
    goal_bit = 1 << (total - 1 - ((gr + 2) * w2 + gc + 2))
    allowed ^= frontier
    dist = 0
    while frontier:
        if frontier & goal_bit:
            return dist
        # (±1 row, ±2 cols) and (±2 rows, ±1 col), factored by columns.
        u = (frontier << 2) | (frontier >> 2)
        v = (frontier << 1) | (frontier >> 1)
        reach = ((u << w2) | (u >> w2)
                 | (v << (2 * w2)) | (v >> (2 * w2)))
        frontier = reach & allowed
        allowed ^= frontier
        dist += 1
    return -1


def solve_board(rows, h, w):
    # The bitboard wins on large, fairly open boards where S and G are far
    # apart. The scalar bidirectional search wins on sparse corridor
    # boards (few open cells, very long routes), small boards, and short
    # routes, where it only touches the cells near the route.
    if h * w >= 1500:
        flat = b"".join(rows)
        sr, sc = divmod(flat.find(83), w)
        gr, gc = divmod(flat.find(71), w)
        dx = abs(sr - gr)
        dy = abs(sc - gc)
        lower = max((max(dx, dy) + 1) // 2, (dx + dy + 2) // 3)
        if lower >= 7:
            blocked = (rows[0].count(35) + rows[h // 2].count(35)
                       + rows[-1].count(35))
            if blocked <= 0.7 * 3 * w:
                return _bitboard_board(rows, h, w, sr, sc, gr, gc)
    return _scalar_board(rows, h, w)


def _scalar_board(rows, h, w):
    w2 = w + 4
    grid = bytearray(b"\x01" * (w2 * (h + 4)))
    start = goal = -1
    pos = 2 * w2 + 2
    for row in rows:
        grid[pos:pos + w] = row.translate(_TABLE)
        c = row.find(83)  # 'S'
        if c >= 0:
            start = pos + c
        c = row.find(71)  # 'G'
        if c >= 0:
            goal = pos + c
        pos += w2

    o1 = -2 * w2 - 1
    o2 = -2 * w2 + 1
    o3 = -w2 - 2
    o4 = -w2 + 2
    o5 = w2 - 2
    o6 = w2 + 2
    o7 = 2 * w2 - 1
    o8 = 2 * w2 + 1

    # A walled-in start or goal can never be part of a route.
    if (grid[start + o1] & grid[start + o2] & grid[start + o3] & grid[start + o4]
            & grid[start + o5] & grid[start + o6] & grid[start + o7] & grid[start + o8]):
        return -1
    if (grid[goal + o1] & grid[goal + o2] & grid[goal + o3] & grid[goal + o4]
            & grid[goal + o5] & grid[goal + o6] & grid[goal + o7] & grid[goal + o8]):
        return -1

    # Bidirectional BFS, one whole level at a time, always expanding the
    # smaller frontier. grid holds 0=open, 1=blocked, 2=seen from S,
    # 3=seen from G; dist holds the distance from whichever side saw a cell.
    # The first edge that touches the other side's visited cells completes
    # a shortest route: any route not yet found is at least as long as the
    # two frontier depths plus one, and this edge gives at most that.
    grid[start] = 2
    grid[goal] = 3
    dist = [0] * len(grid)
    front_s = [start]
    front_g = [goal]
    depth_s = 0
    depth_g = 0

    while front_s and front_g:
        if len(front_s) <= len(front_g):
            nxt = []
            append = nxt.append
            nd = depth_s + 1
            for p in front_s:
                n = p + o1
                v = grid[n]
                if not v:
                    grid[n] = 2
                    dist[n] = nd
                    append(n)
                elif v == 3:
                    return nd + dist[n]
                n = p + o2
                v = grid[n]
                if not v:
                    grid[n] = 2
                    dist[n] = nd
                    append(n)
                elif v == 3:
                    return nd + dist[n]
                n = p + o3
                v = grid[n]
                if not v:
                    grid[n] = 2
                    dist[n] = nd
                    append(n)
                elif v == 3:
                    return nd + dist[n]
                n = p + o4
                v = grid[n]
                if not v:
                    grid[n] = 2
                    dist[n] = nd
                    append(n)
                elif v == 3:
                    return nd + dist[n]
                n = p + o5
                v = grid[n]
                if not v:
                    grid[n] = 2
                    dist[n] = nd
                    append(n)
                elif v == 3:
                    return nd + dist[n]
                n = p + o6
                v = grid[n]
                if not v:
                    grid[n] = 2
                    dist[n] = nd
                    append(n)
                elif v == 3:
                    return nd + dist[n]
                n = p + o7
                v = grid[n]
                if not v:
                    grid[n] = 2
                    dist[n] = nd
                    append(n)
                elif v == 3:
                    return nd + dist[n]
                n = p + o8
                v = grid[n]
                if not v:
                    grid[n] = 2
                    dist[n] = nd
                    append(n)
                elif v == 3:
                    return nd + dist[n]
            front_s = nxt
            depth_s = nd
        else:
            nxt = []
            append = nxt.append
            nd = depth_g + 1
            for p in front_g:
                n = p + o1
                v = grid[n]
                if not v:
                    grid[n] = 3
                    dist[n] = nd
                    append(n)
                elif v == 2:
                    return nd + dist[n]
                n = p + o2
                v = grid[n]
                if not v:
                    grid[n] = 3
                    dist[n] = nd
                    append(n)
                elif v == 2:
                    return nd + dist[n]
                n = p + o3
                v = grid[n]
                if not v:
                    grid[n] = 3
                    dist[n] = nd
                    append(n)
                elif v == 2:
                    return nd + dist[n]
                n = p + o4
                v = grid[n]
                if not v:
                    grid[n] = 3
                    dist[n] = nd
                    append(n)
                elif v == 2:
                    return nd + dist[n]
                n = p + o5
                v = grid[n]
                if not v:
                    grid[n] = 3
                    dist[n] = nd
                    append(n)
                elif v == 2:
                    return nd + dist[n]
                n = p + o6
                v = grid[n]
                if not v:
                    grid[n] = 3
                    dist[n] = nd
                    append(n)
                elif v == 2:
                    return nd + dist[n]
                n = p + o7
                v = grid[n]
                if not v:
                    grid[n] = 3
                    dist[n] = nd
                    append(n)
                elif v == 2:
                    return nd + dist[n]
                n = p + o8
                v = grid[n]
                if not v:
                    grid[n] = 3
                    dist[n] = nd
                    append(n)
                elif v == 2:
                    return nd + dist[n]
            front_g = nxt
            depth_g = nd
    return -1


def solve(data):
    tokens = data.split()
    if not tokens:
        return b""
    t = int(tokens[0])
    idx = 1
    out = []
    append = out.append
    for _ in range(t):
        h = int(tokens[idx])
        w = int(tokens[idx + 1])
        idx += 2
        append(str(solve_board(tokens[idx:idx + h], h, w)))
        idx += h
    return ("\n".join(out) + "\n").encode()


def main():
    in_dir = os.environ.get("MAKEFUN_INPUT_DIR", "/input")
    out_dir = os.environ.get("MAKEFUN_OUTPUT_DIR", "/output")
    name = None
    try:
        for entry in os.listdir(in_dir):
            if entry.endswith(".in"):
                name = entry
                break
    except OSError:
        name = None
    if name is None:
        sys.stdout.buffer.write(solve(sys.stdin.buffer.read()))
        return
    with open(os.path.join(in_dir, name), "rb") as f:
        answer = solve(f.read())
    os.makedirs(out_dir, exist_ok=True)
    with open(os.path.join(out_dir, name[:-3] + ".out"), "wb") as f:
        f.write(answer)


if __name__ == "__main__":
    main()
