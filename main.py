"""Fastest maze shortest-path solver.

Reads the single file in /input, which holds one or more rectangular
mazes separated by one empty line, and writes one answer per maze to
the matching file in /output: the fewest 4-direction moves from S to
E, or -1 when E cannot be reached.

Every search shares one flat byte layout: each row keeps its trailing
newline as a wall sentinel and one wall row pads the top and bottom,
so neighbour offsets are +-1 and +-stride with no bounds checks and
a move can never wrap a row or the grid edge.  Which exact search
runs depends on cheap byte statistics of the maze (wall share and
wall/open adjacency, counted in C):

* sparse mazes: bucket A* guided by the Manhattan distance, which
  walks almost straight to E through open grids, lattices and
  lightly walled mazes.  A short probe from E first proves E is not
  shut in a small pocket, and an expansion cap falls back to a
  breadth-first search when the heuristic misleads (a wall line
  with a far gap, a vertical serpentine, a sealed-off exit);
* corridor mazes (long wall runs, or a dense perfect maze):
  plain level-by-level breadth-first search, visited cells
  overwritten in place in a bytearray;
* everything else: bidirectional breadth-first search expanding
  one level from each end in turn.  The first level that touches
  the other side's marks closes a shortest path, and a side whose
  frontier dies proves there is no path without exploring the
  other side's whole region.
"""

import os



def _plain(grid, start, stride):
    """Unidirectional level BFS; grid is a padded bytearray."""
    grid[start] = 35
    frontier = [start]
    depth = 0
    while frontier:
        nxt = []
        append = nxt.append
        for cell in frontier:
            near = cell - 1
            mark = grid[near]
            if mark == 46:
                grid[near] = 35
                append(near)
            elif mark == 69:
                return depth + 1
            near = cell + 1
            mark = grid[near]
            if mark == 46:
                grid[near] = 35
                append(near)
            elif mark == 69:
                return depth + 1
            near = cell - stride
            mark = grid[near]
            if mark == 46:
                grid[near] = 35
                append(near)
            elif mark == 69:
                return depth + 1
            near = cell + stride
            mark = grid[near]
            if mark == 46:
                grid[near] = 35
                append(near)
            elif mark == 69:
                return depth + 1
        frontier = nxt
        depth += 1
    return -1


def _lockstep(grid, start, goal, stride):
    """Bidirectional level BFS, one level from each end in turn.

    Cells reached from S are marked 1 and from E are marked 2.
    Levels alternate, so the first touch of the other side's mark
    while expanding a level closes a shortest path of
    deep_a + deep_b + 1 moves; a frontier that empties first means
    its whole region was explored without meeting the other end.
    """
    grid[start] = 1
    grid[goal] = 2
    front_a = [start]
    front_b = [goal]
    deep_a = 0
    deep_b = 0
    while front_a and front_b:
        nxt = []
        append = nxt.append
        for cell in front_a:
            near = cell - 1
            mark = grid[near]
            if mark == 46:
                grid[near] = 1
                append(near)
            elif mark == 2:
                return deep_a + deep_b + 1
            near = cell + 1
            mark = grid[near]
            if mark == 46:
                grid[near] = 1
                append(near)
            elif mark == 2:
                return deep_a + deep_b + 1
            near = cell - stride
            mark = grid[near]
            if mark == 46:
                grid[near] = 1
                append(near)
            elif mark == 2:
                return deep_a + deep_b + 1
            near = cell + stride
            mark = grid[near]
            if mark == 46:
                grid[near] = 1
                append(near)
            elif mark == 2:
                return deep_a + deep_b + 1
        front_a = nxt
        deep_a += 1
        if not front_a:
            break
        nxt = []
        append = nxt.append
        for cell in front_b:
            near = cell - 1
            mark = grid[near]
            if mark == 46:
                grid[near] = 2
                append(near)
            elif mark == 1:
                return deep_a + deep_b + 1
            near = cell + 1
            mark = grid[near]
            if mark == 46:
                grid[near] = 2
                append(near)
            elif mark == 1:
                return deep_a + deep_b + 1
            near = cell - stride
            mark = grid[near]
            if mark == 46:
                grid[near] = 2
                append(near)
            elif mark == 1:
                return deep_a + deep_b + 1
            near = cell + stride
            mark = grid[near]
            if mark == 46:
                grid[near] = 2
                append(near)
            elif mark == 1:
                return deep_a + deep_b + 1
        front_b = nxt
        deep_b += 1
    return -1


def _probe(chunk, goal, stride):
    """Breadth-first probe from E, at most 40 levels, on raw bytes.

    Returns the answer when the probe settles the maze (S reached,
    or E's whole region explored without reaching S), else None.
    This keeps a shut-in E from sending A* across the whole grid.
    """
    seen = {goal}
    frontier = [goal]
    depth = 0
    size = len(chunk)
    while frontier and depth < 40:
        nxt = []
        append = nxt.append
        for cell in frontier:
            near = cell - 1
            if near not in seen:
                mark = chunk[near]
                if mark == 46:
                    seen.add(near)
                    append(near)
                elif mark == 83:
                    return depth + 1
            near = cell + 1
            if near not in seen:
                mark = chunk[near]
                if mark == 46:
                    seen.add(near)
                    append(near)
                elif mark == 83:
                    return depth + 1
            near = cell - stride
            if near >= 0 and near not in seen:
                mark = chunk[near]
                if mark == 46:
                    seen.add(near)
                    append(near)
                elif mark == 83:
                    return depth + 1
            near = cell + stride
            if near < size and near not in seen:
                mark = chunk[near]
                if mark == 46:
                    seen.add(near)
                    append(near)
                elif mark == 83:
                    return depth + 1
        frontier = nxt
        depth += 1
    return -1 if not frontier else None


def _astar(grid, start, goal, stride, cap):
    """Bucket A* with the Manhattan heuristic; None if cap trips.

    f = g + h only ever grows by 0 or 2 along a move, so buckets
    indexed by (f - manhattan) // 2 replace a heap, and the stack
    inside a bucket dives depth-first along equal-f cells toward
    E.  Cells are marked when popped; a duplicate entry for an
    already-marked cell is skipped.  Generating E from a popped
    cell is optimal: every other frontier cell has f at least as
    large, and E's path through this cell has length f.
    """
    goal_row, goal_col = divmod(goal, stride)
    start_row, start_col = divmod(start, stride)
    manhattan = abs(start_row - goal_row) + abs(start_col - goal_col)
    buckets = [[] for _ in range(64)]
    # Packed entry: cell, g, row, col in one int (row/col < 2048).
    buckets[0].append((start << 40) | (start_row << 11) | start_col)
    index = 0
    expanded = 0
    while index < len(buckets):
        if index > 600:
            # f has drifted far past the Manhattan distance: the
            # heuristic is misleading here, fall back to BFS.
            return None
        stack = buckets[index]
        while stack:
            packed = stack.pop()
            cell = packed >> 40
            if grid[cell] == 35:
                continue
            grid[cell] = 35
            expanded += 1
            if expanded > cap:
                return None
            g = (packed >> 22) & 0x3FFFF
            row = (packed >> 11) & 0x7FF
            col = packed & 0x7FF
            ng = g + 1
            h = abs(row - goal_row) + abs(col - goal_col)
            base = ng + h - manhattan
            slot_toward = (base - 1) >> 1
            slot_away = (base + 1) >> 1
            ng_pack = ng << 22
            row_pack = row << 11
            near = cell - 1
            mark = grid[near]
            if mark == 69:
                return ng
            if mark == 46:
                slot = slot_toward if col > goal_col else slot_away
                try:
                    buckets[slot].append((near << 40) | ng_pack
                                         | row_pack | (col - 1))
                except IndexError:
                    buckets.extend(
                        [] for _ in range(slot - len(buckets) + 1))
                    buckets[slot].append((near << 40) | ng_pack
                                         | row_pack | (col - 1))
            near = cell - stride
            mark = grid[near]
            if mark == 69:
                return ng
            if mark == 46:
                slot = slot_toward if row > goal_row else slot_away
                try:
                    buckets[slot].append((near << 40) | ng_pack
                                         | ((row - 1) << 11) | col)
                except IndexError:
                    buckets.extend(
                        [] for _ in range(slot - len(buckets) + 1))
                    buckets[slot].append((near << 40) | ng_pack
                                         | ((row - 1) << 11) | col)
            near = cell + 1
            mark = grid[near]
            if mark == 69:
                return ng
            if mark == 46:
                slot = slot_toward if col < goal_col else slot_away
                try:
                    buckets[slot].append((near << 40) | ng_pack
                                         | row_pack | (col + 1))
                except IndexError:
                    buckets.extend(
                        [] for _ in range(slot - len(buckets) + 1))
                    buckets[slot].append((near << 40) | ng_pack
                                         | row_pack | (col + 1))
            near = cell + stride
            mark = grid[near]
            if mark == 69:
                return ng
            if mark == 46:
                slot = slot_toward if row < goal_row else slot_away
                try:
                    buckets[slot].append((near << 40) | ng_pack
                                         | ((row + 1) << 11) | col)
                except IndexError:
                    buckets.extend(
                        [] for _ in range(slot - len(buckets) + 1))
                    buckets[slot].append((near << 40) | ng_pack
                                         | ((row + 1) << 11) | col)
        index += 1
    return -1


def _separating_wall(chunk, stride, s_row, s_col, g_row, g_col):
    """True when a full wall row/column lies between S and E.

    A full line must be wall in three sampled rows (or columns),
    which leaves only a handful of candidates in a sparse maze;
    each candidate is verified with one strided slice compare.
    A full line between S and E proves there is no path at all.
    """
    cols = stride - 1
    rows = len(chunk) // stride
    low_row, high_row = min(s_row, g_row), max(s_row, g_row)
    low_col, high_col = min(s_col, g_col), max(s_col, g_col)
    wall_col = b"#" * rows
    for col in range(low_col + 1, high_col):
        if (chunk[col] == 35 and chunk[(rows // 2) * stride + col] == 35
                and chunk[(rows - 1) * stride + col] == 35
                and chunk[col::stride] == wall_col):
            return True
    wall_row = b"#" * cols
    for row in range(low_row + 1, high_row):
        base = row * stride
        if (chunk[base] == 35 and chunk[base + cols // 2] == 35
                and chunk[base + cols - 1] == 35
                and chunk[base:base + cols] == wall_row):
            return True
    return False


def solve(chunk):
    """Shortest S-to-E move count for one maze chunk, or -1."""
    if not chunk.endswith(b"\n"):
        chunk += b"\n"
    stride = chunk.find(10) + 1
    start = chunk.find(83)
    goal = chunk.find(69)
    size = len(chunk)
    pad = b"#" * stride
    if size >= 8000:
        # Cheap statistics: wall share from a strided sample, wall
        # adjacency from four blocks.  Full counts cost ~1 ms each
        # on a large maze, more than some whole searches.
        sample = chunk[::max(1, size // 16384) | 1]
        wall_share = sample.count(35) * 100 / len(sample)
        block = 4096
        blocks = (chunk[:block] + chunk[size // 3:size // 3 + block]
                  + chunk[2 * size // 3:2 * size // 3 + block]
                  + chunk[-block:])
        pair_share = blocks.count(b"##") * 100 / len(blocks)
        s_row, s_col = divmod(start, stride)
        g_row, g_col = divmod(goal, stride)
        manhattan = abs(s_row - g_row) + abs(s_col - g_col)
        rows = size // stride
        cols = stride - 1
        if (wall_share <= 40 and pair_share <= 10.5
                and manhattan >= 40 and rows >= 8 and cols >= 8
                and (pair_share <= 1.0
                     or (rows <= cols * 4 and cols <= rows * 4))):
            if wall_share <= 12 and _separating_wall(
                    chunk, stride, s_row, s_col, g_row, g_col):
                return -1
            if wall_share >= 3:
                settled = _probe(chunk, goal, stride)
                if settled is not None:
                    return settled
            grid = bytearray(pad + chunk + pad)
            if wall_share < 10:
                cap = manhattan * 6 + 3000
            elif wall_share <= 28.5:
                cap = manhattan * 14 + 4000
            else:
                cap = manhattan * 8 + 3000
            answer = _astar(grid, start + stride, goal + stride,
                            stride, cap)
            if answer is not None:
                return answer
            grid = bytearray(pad + chunk + pad)
            if wall_share < 10:
                return _plain(grid, start + stride, stride)
            return _lockstep(grid, start + stride, goal + stride,
                             stride)
        grid = bytearray(pad + chunk + pad)
        if pair_share > 15.5:
            return _plain(grid, start + stride, stride)
        return _lockstep(grid, start + stride, goal + stride, stride)
    grid = bytearray(pad + chunk + pad)
    return _lockstep(grid, start + stride, goal + stride, stride)


def main():
    name = os.listdir("/input")[0]
    with open("/input/" + name, "rb") as handle:
        data = handle.read()
    answers = [str(solve(chunk)) for chunk in data.split(b"\n\n")]
    out_name = name[:-3] + ".out" if name.endswith(".in") else name + ".out"
    with open("/output/" + out_name, "w") as handle:
        handle.write("\n".join(answers) + "\n")


if __name__ == "__main__":
    main()
