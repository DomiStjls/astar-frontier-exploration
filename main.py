import pygame
from heapq import heappush, heappop
from generate_map import generate_map

# =========================
# CONFIG
# =========================

CELL_SIZE = 25

ROWS = 30
COLS = 30

SIDE_PANEL = 240

WHITE = (255, 255, 255)
BLACK = (30, 30, 30)
GRAY = (180, 180, 180)

GREEN = (0, 200, 0)
RED = (220, 50, 50)

PURPLE = (180, 0, 255)

BUTTON_COLOR = (210, 210, 210)
BUTTON_HOVER = (180, 180, 180)

DARK_GRAY = (90, 90, 90)

BLUE = (50, 120, 255)
# =========================
# UTILS
# =========================


def manhattan_distance(pos1, pos2):
    return abs(pos1[0] - pos2[0]) + abs(pos1[1] - pos2[1])


# =========================
# BUTTON
# =========================


class Button:

    def __init__(self, x, y, w, h, text):

        self.rect = pygame.Rect(x, y, w, h)

        self.text = text

    def draw(self, screen, font):

        mouse_pos = pygame.mouse.get_pos()

        color = BUTTON_COLOR

        if self.rect.collidepoint(mouse_pos):
            color = BUTTON_HOVER

        pygame.draw.rect(screen, color, self.rect, border_radius=8)

        pygame.draw.rect(screen, BLACK, self.rect, 2, border_radius=8)

        label = font.render(self.text, True, BLACK)

        text_rect = label.get_rect(center=self.rect.center)

        screen.blit(label, text_rect)

    def clicked(self, event):

        return (
            event.type == pygame.MOUSEBUTTONDOWN
            and event.button == 1
            and self.rect.collidepoint(event.pos)
        )


# =========================
# LEGEND
# =========================


def draw_legend(screen, font, offset_x):

    legend = [
        ("Start", GREEN),
        ("End", RED),
        ("Obstacle", BLACK),
        ("Path", PURPLE),
    ]

    y = 180

    for text, color in legend:

        pygame.draw.rect(screen, color, (offset_x + 20, y, 20, 20))

        label = font.render(text, True, BLACK)

        screen.blit(label, (offset_x + 55, y))

        y += 45


# =========================
# DRAW
# =========================
def draw_grid(
    screen,
    grid,
    start,
    end,
    buttons,
    final_path=None,
    explored_path=None,
    frontiers=None,
    current_frontier=None,
    robot_pos=None,
):

    screen.fill(WHITE)

    rows = len(grid)
    cols = len(grid[0])

    if final_path is None:
        final_path = []

    if explored_path is None:
        explored_path = []

    if frontiers is None:
        frontiers = []

    for i in range(rows):
        for j in range(cols):

            x = j * CELL_SIZE
            y = i * CELL_SIZE

            rect = pygame.Rect(x, y, CELL_SIZE, CELL_SIZE)

            pos = (i, j)

            color = WHITE

            # =====================
            # UNKNOWN
            # =====================

            if grid[i][j] == -1:
                color = DARK_GRAY

            # =====================
            # OBSTACLE
            # =====================

            elif grid[i][j] == 1:
                color = BLACK

            # =====================
            # FRONTIERS
            # =====================

            if pos in frontiers:
                color = (255, 230, 0)

            # =====================
            # CURRENT FRONTIER TARGET
            # =====================

            if pos == current_frontier:
                color = (255, 140, 0)

            # =====================
            # EXPLORED TRAJECTORY
            # =====================

            if pos in explored_path:
                color = BLUE

            # =====================
            # OPTIMAL FINAL PATH
            # =====================

            if pos in final_path:
                color = PURPLE

            # =====================
            # START
            # =====================

            if pos == start and grid[i][j] != -1:
                color = GREEN

            # =====================
            # END
            # =====================

            if pos == end:
                color = RED

            # =====================
            # ROBOT
            # =====================

            if pos == robot_pos:
                color = (0, 255, 255)

            pygame.draw.rect(screen, color, rect)

            pygame.draw.rect(screen, GRAY, rect, 1)

    font = pygame.font.SysFont(None, 28)

    draw_legend(screen, font, cols * CELL_SIZE)

    for button in buttons:
        button.draw(screen, font)

    pygame.display.update()


# =========================
# PATH
# =========================


def reconstruct_path(parents, start, end):

    path = []

    current = end

    while current != start:

        if current not in parents:
            return []

        path.append(current)

        current = parents[current]

    path.append(start)

    path.reverse()

    return path


# =========================
# A*
# =========================


def a_star(grid, start, end):

    rows = len(grid)
    cols = len(grid[0])

    h_all = [
        [manhattan_distance((i, j), end) for j in range(cols)] for i in range(rows)
    ]

    g_all = [[float("inf") for _ in range(cols)] for _ in range(rows)]

    g_all[start[0]][start[1]] = 0

    parents = {}

    directions = [(-1, 0), (1, 0), (0, -1), (0, 1)]

    open_set = []

    closed_set = set()

    heappush(open_set, (h_all[start[0]][start[1]], start))

    while open_set:

        f, pos = heappop(open_set)

        if pos in closed_set:
            continue

        closed_set.add(pos)

        if pos == end:
            return g_all, parents

        x, y = pos

        for dx, dy in directions:

            nx = x + dx
            ny = y + dy

            if 0 <= nx < rows and 0 <= ny < cols and grid[nx][ny] == 0:

                new_g = g_all[x][y] + 1

                if new_g < g_all[nx][ny]:

                    g_all[nx][ny] = new_g

                    f_score = new_g + h_all[nx][ny]

                    heappush(open_set, (f_score, (nx, ny)))

                    parents[(nx, ny)] = pos

    return g_all, parents


def find_frontiers(known_grid):
    frontiers = []
    for x in range(len(known_grid)):
        for y in range(len(known_grid[0])):
            if known_grid[x][y] == 0:
                directions = [(-1, 0), (1, 0), (0, -1), (0, 1)]
                for dx, dy in directions:
                    nx = x + dx
                    ny = y + dy
                    if 0 <= nx < len(known_grid) and 0 <= ny < len(known_grid[0]):
                        if known_grid[nx][ny] == -1:
                            frontiers.append((x, y))
                            break
    return frontiers


# на самом деле есть ощуение что сейчас стало хуже чем в версии до этого
# он стал намного реже угадывать путь самый оптимальный в целом и при этом дольше блуждать
# то есть окей давайте он будет блуждать но хотя бы путь найдет лучше
# как сделать чтобы он все чаще возвращался если "понимал" что уже запетлял а там в начале есть необсле


def choose_frontier(frontiers, robot_pos, end, known_grid, start):

    best_score = float("inf")

    result = None

    for frontier in frontiers:

        cost_from_robot = a_star(known_grid, robot_pos, frontier)[0][frontier[0]][
            frontier[1]
        ]

        if cost_from_robot == float("inf"):
            continue

        cost_from_start = a_star(known_grid, start, frontier)[0][frontier[0]][
            frontier[1]
        ]

        heuristic_to_goal = manhattan_distance(frontier, end)

        score = cost_from_robot * 0.9 + heuristic_to_goal * 0.9 + cost_from_start * 0.1

        if score < best_score:

            best_score = score

            result = frontier

    return result


def path_to_frontier(known_grid, robot_pos, end, start):
    return exploration_step(
        known_grid,
        robot_pos,
        choose_frontier(find_frontiers(known_grid), robot_pos, end, known_grid, start),
    )


def exploration_step(known_grid, robot_pos, goal):

    if goal is None:
        return robot_pos
    _, parents = a_star(known_grid, robot_pos, goal)

    path = reconstruct_path(parents, robot_pos, goal)

    if len(path) < 2:
        return robot_pos

    return path[1]


# =========================
# MAP GENERATION
# =========================


def new_map():

    return generate_map(ROWS, COLS, 0.35)


# =========================
# MAIN
# =========================


def main():

    pygame.init()

    screen = pygame.display.set_mode(
        (
            COLS * CELL_SIZE + SIDE_PANEL,
            ROWS * CELL_SIZE
        )
    )

    pygame.display.set_caption(
        "Exploration Robot"
    )

    start_button = Button(
        COLS * CELL_SIZE + 20,
        40,
        180,
        50,
        "Start Exploration"
    )

    restart_button = Button(
        COLS * CELL_SIZE + 20,
        105,
        180,
        50,
        "Restart Map"
    )

    buttons = [
        start_button,
        restart_button
    ]

    # =========================
    # WORLD INIT
    # =========================

    grid, start, end = new_map()

    known_grid = create_unknown_map(
        ROWS,
        COLS
    )

    robot_pos = start

    observe(
        grid,
        known_grid,
        robot_pos
    )

    # =========================
    # VISUALIZATION DATA
    # =========================

    final_path_real = []
    final_path_known = []

    current_frontier = None

    frontiers = []

    exploration_finished = False

    running = True

    while running:

        # =========================
        # DRAW
        # =========================

        draw_grid(
            screen,
            known_grid,
            start,
            end,
            buttons,
            final_path=final_path_real,
            explored_path=final_path_known,
            frontiers=frontiers,
            current_frontier=current_frontier,
            robot_pos=robot_pos,
        )

        # =========================
        # EVENTS
        # =========================

        for event in pygame.event.get():

            if event.type == pygame.QUIT:
                running = False

            # =========================
            # START EXPLORATION
            # =========================

            if (
                start_button.clicked(event)
                and not exploration_finished
            ):

                steps = 0

                while robot_pos != end:

                    steps += 1

                    if steps > 4000:
                        break

                    # =====================
                    # WINDOW EVENTS
                    # =====================

                    for inner_event in pygame.event.get():

                        if inner_event.type == pygame.QUIT:
                            pygame.quit()
                            return

                    # =====================
                    # OBSERVE
                    # =====================

                    observe(
                        grid,
                        known_grid,
                        robot_pos
                    )

                    # =====================
                    # FRONTIERS
                    # =====================

                    frontiers = find_frontiers(
                        known_grid
                    )

                    # =====================
                    # FRONTIER MODE
                    # =====================

                    goal_step = (
                        exploration_step(known_grid, robot_pos, end)
                        if known_grid[end[0]][end[1]] == 0 else robot_pos
                    )
                    if goal_step == robot_pos:

                        if (
                            current_frontier is None
                            or robot_pos == current_frontier
                            or current_frontier not in frontiers
                        ):

                            current_frontier = choose_frontier(
                                frontiers,
                                robot_pos,
                                end,
                                known_grid,
                                start
                            )

                        new_robot_pos = exploration_step(
                            known_grid,
                            robot_pos,
                            current_frontier
                        )

                    # =====================
                    # GOAL MODE
                    # =====================

                    else:

                        current_frontier = None

                        new_robot_pos = goal_step

                    # =====================
                    # STUCK CHECK
                    # =====================

                    if new_robot_pos == robot_pos:
                        break

                    robot_pos = new_robot_pos

                    # =====================
                    # DRAW STEP
                    # =====================

                    draw_grid(
                        screen,
                        known_grid,
                        start,
                        end,
                        buttons,
                        final_path=[],
                        explored_path=[],
                        frontiers=frontiers,
                        current_frontier=current_frontier,
                        robot_pos=robot_pos,
                    )

                    pygame.time.wait(40)

                # =========================
                # FINAL OBSERVE
                # =========================

                observe(
                    grid,
                    known_grid,
                    robot_pos
                )

                # =========================
                # PATH ON KNOWN MAP
                # =========================

                _, parents_known = a_star(
                    known_grid,
                    start,
                    end
                )

                final_path_known = reconstruct_path(
                    parents_known,
                    start,
                    end
                )

                # =========================
                # PATH ON REAL MAP
                # =========================

                _, parents_real = a_star(
                    grid,
                    start,
                    end
                )

                final_path_real = reconstruct_path(
                    parents_real,
                    start,
                    end
                )

                # =========================
                # REMOVE FRONTIERS
                # =========================

                frontiers = []

                current_frontier = None

                exploration_finished = True

            # =========================
            # RESTART
            # =========================

            if restart_button.clicked(event):

                grid, start, end = new_map()

                known_grid = create_unknown_map(
                    ROWS,
                    COLS
                )

                robot_pos = start

                observe(
                    grid,
                    known_grid,
                    robot_pos
                )

                final_path_real = []

                final_path_known = []

                current_frontier = None

                frontiers = []

                exploration_finished = False

    pygame.quit()




def create_unknown_map(rows, cols):

    return [[-1 for _ in range(cols)] for _ in range(rows)]


def observe(real_grid, known_grid, robot_pos, radius=1):

    rows = len(real_grid)
    cols = len(real_grid[0])

    x, y = robot_pos

    for dx in range(-radius, radius + 1):
        for dy in range(-radius, radius + 1):

            nx = x + dx
            ny = y + dy

            if 0 <= nx < rows and 0 <= ny < cols:

                known_grid[nx][ny] = real_grid[nx][ny]


if __name__ == "__main__":
    main()
