"""Fastest maze shortest-path solver.

Reads the only file in $MAKEFUN_INPUT_DIR (default /input), which holds one
or more mazes separated by exactly one empty line, and writes one answer
line per maze to $MAKEFUN_OUTPUT_DIR/<id>.out (default /output): the fewest
4-directional moves from S to E, or -1 when E is unreachable.

Method: the file is read once as bytes and split into mazes in C.  For each
maze the raw bytes are translated in C into a state bytearray where walls
and the row-separating newlines are pre-marked blocked and open cells are
0; one padding row of blocked cells above and below makes every neighbour
index (pos-1, pos+1, pos-stride, pos+stride) land inside the array, and the
blocked newline cells stop left/right moves wrapping onto the next row, so
searches need no bounds or column checks, just one bytearray lookup per
neighbour.

Three solvers share that layout, chosen per maze:

* no walls at all: the answer is the Manhattan distance;
* open-ish mazes (wall density under 43%): A* with the Manhattan heuristic.
  A move changes the heuristic by exactly one, so every push lands in the
  current f bucket or the f+2 bucket: two lists used as stacks (LIFO
  tie-breaking plunges toward E through equal-f plateaus) replace a heap.
  Expansions are capped; a maze that needs more (a winding corridor, a
  sealed E in a large open area) falls through to the next solver, so the
  wasted work is bounded;
* everything else, and A* fall-throughs: bidirectional breadth-first
  search expanding the smaller frontier a level at a time, each side with
  its own state array.  The first time an expansion touches a cell the
  other side has reached, the answer is exactly da+db+1 (any shorter path
  would already have been detected), so no distance array is needed.  If a
  frontier empties, E is unreachable.
"""

import os

# bytes.translate table: '#' (35) and '\n' (10) -> 1 (blocked), else 0.
_TABLE = bytes(1 if i in (10, 35) else 0 for i in range(256))


def _state(chunk, stride):
    pad = b"\x01" * stride
    state = bytearray(pad)
    state += chunk.translate(_TABLE)
    state += pad
    return state


def _astar(chunk, stride, start, goal, cap):
    """A* from start to goal; None if the expansion cap is exceeded."""
    state = _state(chunk, stride)
    gr, gc = divmod(goal, stride)
    sr, sc = divmod(start, stride)
    ht = 1 if gc >= sc else -1            # horizontal step toward goal
    vt = stride if gr >= sr else -stride  # vertical step toward goal
    gscore = [1073741824] * len(state)
    gscore[start] = 0
    cur = [start]  # stack of cells with f == current f
    nxt = []       # stack of cells with f == current f + 2
    expanded = 0
    while cur or nxt:
        if not cur:
            cur, nxt = nxt, cur
        pos = cur.pop()
        if state[pos] == 2:
            continue
        state[pos] = 2
        if pos == goal:
            return gscore[pos]
        expanded += 1
        if expanded > cap:
            return None
        g = gscore[pos] + 1
        r, c = divmod(pos, stride)
        # Push away moves first so the LIFO stack pops toward moves first.
        # A push goes to cur when the move reduces the Manhattan distance
        # (f unchanged), else to nxt (f grows by 2).
        nb = pos - ht
        if not state[nb] and g < gscore[nb]:
            gscore[nb] = g
            (cur if (c > gc if ht == 1 else c < gc) else nxt).append(nb)
        nb = pos - vt
        if not state[nb] and g < gscore[nb]:
            gscore[nb] = g
            (cur if (r > gr if vt == stride else r < gr) else nxt).append(nb)
        nb = pos + vt
        if not state[nb] and g < gscore[nb]:
            gscore[nb] = g
            (cur if (r < gr if vt == stride else r > gr) else nxt).append(nb)
        nb = pos + ht
        if not state[nb] and g < gscore[nb]:
            gscore[nb] = g
            (cur if (c < gc if ht == 1 else c > gc) else nxt).append(nb)
    return -1


def _bidir(chunk, stride, start, goal):
    """Bidirectional BFS expanding the smaller frontier a level at a time."""
    own_a = _state(chunk, stride)
    own_b = bytearray(own_a)
    own_a[start] = 1
    own_b[goal] = 1
    fa = [start]
    fb = [goal]
    da = db = 0
    while fa and fb:
        if len(fa) <= len(fb):
            own, other, frontier = own_a, own_b, fa
            da += 1
            nxt = []
            append = nxt.append
            for pos in frontier:
                n = pos - 1
                if not own[n]:
                    if other[n]:
                        return da + db
                    own[n] = 1
                    append(n)
                n = pos + 1
                if not own[n]:
                    if other[n]:
                        return da + db
                    own[n] = 1
                    append(n)
                n = pos - stride
                if not own[n]:
                    if other[n]:
                        return da + db
                    own[n] = 1
                    append(n)
                n = pos + stride
                if not own[n]:
                    if other[n]:
                        return da + db
                    own[n] = 1
                    append(n)
            fa = nxt
        else:
            own, other, frontier = own_b, own_a, fb
            db += 1
            nxt = []
            append = nxt.append
            for pos in frontier:
                n = pos - 1
                if not own[n]:
                    if other[n]:
                        return da + db
                    own[n] = 1
                    append(n)
                n = pos + 1
                if not own[n]:
                    if other[n]:
                        return da + db
                    own[n] = 1
                    append(n)
                n = pos - stride
                if not own[n]:
                    if other[n]:
                        return da + db
                    own[n] = 1
                    append(n)
                n = pos + stride
                if not own[n]:
                    if other[n]:
                        return da + db
                    own[n] = 1
                    append(n)
            fb = nxt
    return -1


def solve_maze(chunk):
    """Shortest S->E distance in one maze given as raw bytes (rows joined
    by single newlines, no trailing newline), or -1."""
    nl = chunk.find(b"\n")
    stride = (nl if nl >= 0 else len(chunk)) + 1  # row width + newline
    s = chunk.find(b"S")
    e = chunk.find(b"E")
    walls = chunk.count(b"#")
    if not walls:
        sr, sc = divmod(s, stride)
        gr, gc = divmod(e, stride)
        return abs(sr - gr) + abs(sc - gc)
    if len(chunk) >= 2000 and walls * 100 < 43 * len(chunk):
        sr, sc = divmod(s, stride)
        gr, gc = divmod(e, stride)
        cap = 20 * (abs(sr - gr) + abs(sc - gc)) + 4000
        if cap > 32000:
            cap = 32000
        ans = _astar(chunk, stride, s + stride, e + stride, cap)
        if ans is not None:
            return ans
    return _bidir(chunk, stride, s + stride, e + stride)


def solve(data):
    """Answers for every maze in the file's bytes, as a list of ints."""
    if data.endswith(b"\n"):
        data = data[:-1]
    return [solve_maze(chunk) for chunk in data.split(b"\n\n")]


def main():
    in_dir = os.environ.get("MAKEFUN_INPUT_DIR", "/input")
    out_dir = os.environ.get("MAKEFUN_OUTPUT_DIR", "/output")
    name = os.listdir(in_dir)[0]
    with open(os.path.join(in_dir, name), "rb") as f:
        data = f.read()
    answers = solve(data)
    out_name = name[:-3] + ".out" if name.endswith(".in") else name + ".out"
    with open(os.path.join(out_dir, out_name), "wb") as f:
        f.write(("\n".join(map(str, answers)) + "\n").encode())


if __name__ == "__main__":
    main()
