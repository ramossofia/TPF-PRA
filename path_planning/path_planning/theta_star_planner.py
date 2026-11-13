import numpy as np


def get_neighborhood(cell, occ_map_shape):
    x, y = cell[0], cell[1]
    max_x, max_y = occ_map_shape[0], occ_map_shape[1]
    neighbors = []
    for dx in [-1, 0, 1]:
        for dy in [-1, 0, 1]:
            if dx == 0 and dy == 0:
                continue
            nx, ny = x + dx, y + dy
            if 0 <= nx < max_x and 0 <= ny < max_y:
                neighbors.append([nx, ny])
    return neighbors


def get_edge_cost(parent, child, occ_map, occ_threshold=0.4, occ_weight=5.0):
    x_c, y_c = child[0], child[1]
    occupancy = occ_map[x_c, y_c]

    if occupancy >= occ_threshold:
        return np.inf

    dx = abs(child[0] - parent[0])
    dy = abs(child[1] - parent[1])
    base_cost = np.sqrt(dx ** 2 + dy ** 2)

    occupancy_penalty = occupancy * occ_weight
    return base_cost + occupancy_penalty


def bresenham_line_of_sight(p1, p2, occ_map, occ_threshold=0.4):
    y1, x1 = int(p1[0]), int(p1[1])
    y2, x2 = int(p2[0]), int(p2[1])
    dy = abs(y2 - y1)
    dx = abs(x2 - x1)
    sy = 1 if y1 < y2 else -1
    sx = 1 if x1 < x2 else -1
    err = dx - dy
    while True:
        if y1 < 0 or y1 >= occ_map.shape[0] or x1 < 0 or x1 >= occ_map.shape[1]:
            return False
        if occ_map[y1, x1] >= occ_threshold:
            return False
        if y1 == y2 and x1 == x2:
            break
        e2 = 2 * err
        if e2 > -dy:
            err -= dy
            x1 += sx
        if e2 < dx:
            err += dx
            y1 += sy
    return True


def get_heuristic(cell, goal):
    dx = goal[0] - cell[0]
    dy = goal[1] - cell[1]
    return np.sqrt(dx ** 2 + dy ** 2)


def update_costs_and_predecessors(parent, occ_map, costs, predecessors, closed_flags):
    for neighbor in get_neighborhood(parent, occ_map.shape):
        x, y = neighbor
        if closed_flags[x, y] == 1:
            continue

        # Caso normal
        cost_via_parent = costs[parent[0], parent[1]] + get_edge_cost(parent, neighbor, occ_map)
        if cost_via_parent < costs[x, y]:
            costs[x, y] = cost_via_parent
            predecessors[x, y] = parent

        # Caso Theta*
        grandparent = predecessors[parent[0], parent[1]]
        if grandparent[0] != -1:
            if bresenham_line_of_sight(grandparent, neighbor, occ_map):
                cost_via_grandparent = (
                    costs[grandparent[0], grandparent[1]]
                    + get_edge_cost(grandparent, neighbor, occ_map)
                )
                if cost_via_grandparent < costs[x, y]:
                    costs[x, y] = cost_via_grandparent
                    predecessors[x, y] = grandparent


def run_theta_star(occ_map, start, goal):
    """
    Corre Theta* sobre occ_map (array 2D, indexado occ_map[x, y], con valores
    de ocupacion en [0, 1]) desde start hasta goal (tuplas/arrays de 2 enteros).
    """
    start = np.array(start)
    goal = np.array(goal)

    costs = np.ones(occ_map.shape) * np.inf
    closed_flags = np.zeros(occ_map.shape)
    predecessors = -np.ones(occ_map.shape + (2,), dtype=np.int32)

    heuristic = np.zeros(occ_map.shape)
    for x in range(occ_map.shape[0]):
        for y in range(occ_map.shape[1]):
            heuristic[x, y] = get_heuristic([x, y], goal)

    costs[start[0], start[1]] = 0
    parent = start

    while not np.array_equal(parent, goal):
        open_costs = np.where(closed_flags == 1, np.inf, costs) + heuristic
        x, y = np.unravel_index(open_costs.argmin(), open_costs.shape)

        if open_costs[x, y] == np.inf:
            return None 

        parent = np.array([x, y])
        closed_flags[x, y] = 1
        update_costs_and_predecessors(parent, occ_map, costs, predecessors, closed_flags)

    path = []
    current = np.array(goal)
    while not np.array_equal(current, start):
        path.append((int(current[0]), int(current[1])))
        current = predecessors[current[0], current[1]]
    path.append((int(start[0]), int(start[1])))
    path.reverse()

    return path