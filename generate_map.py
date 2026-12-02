import random
from collections import deque


def generate_map(rows=20, cols=20, obstacle_probability=0.25):
    while True:
        # 0 = free
        # 1 = obstacle
        grid = []

        for _ in range(rows):
            row = []
            for _ in range(cols):
                if random.random() < obstacle_probability:
                    row.append(1)
                else:
                    row.append(0)
            grid.append(row)

        # случайные start/end
        while True:
            start = (random.randint(0, rows - 1),
                     random.randint(0, cols - 1))

            end = (random.randint(0, rows - 1),
                   random.randint(0, cols - 1))

            if start != end:
                break

        # start/end всегда свободны
        grid[start[0]][start[1]] = 0
        grid[end[0]][end[1]] = 0

        # проверяем существование пути
        if path_exists(grid, start, end):
            return grid, start, end


def path_exists(grid, start, end):
    rows = len(grid)
    cols = len(grid[0])

    queue = deque([start])
    visited = set()

    directions = [
        (-1, 0),  # up
        (1, 0),   # down
        (0, -1),  # left
        (0, 1)    # right
    ]

    while queue:
        current = queue.popleft()

        if current == end:
            return True

        if current in visited:
            continue

        visited.add(current)

        for dr, dc in directions:
            nr = current[0] + dr
            nc = current[1] + dc

            neighbor = (nr, nc)

            # проверка границ
            if 0 <= nr < rows and 0 <= nc < cols:

                # не obstacle
                if grid[nr][nc] == 0:

                    if neighbor not in visited:
                        queue.append(neighbor)

    return False
