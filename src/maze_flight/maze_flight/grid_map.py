import math

import numpy as np

FREE = 0
OCCUPIED = 100
UNKNOWN = -1


class GridMap:

    def __init__(self, data, resolution, origin_x, origin_y, occupied_threshold=65):
        self.data = np.array(data, dtype=np.int16)
        self.resolution = float(resolution)
        self.origin_x = float(origin_x)
        self.origin_y = float(origin_y)
        self.occupied_threshold = occupied_threshold

    @classmethod
    def from_msg(cls, msg, occupied_threshold=65):
        data = np.array(msg.data, dtype=np.int16).reshape(msg.info.height, msg.info.width)
        return cls(
            data,
            msg.info.resolution,
            msg.info.origin.position.x,
            msg.info.origin.position.y,
            occupied_threshold,
        )

    @property
    def width(self):
        return self.data.shape[1]

    @property
    def height(self):
        return self.data.shape[0]

    def world_to_cell(self, x, y):
        col = math.floor((x - self.origin_x) / self.resolution)
        row = math.floor((y - self.origin_y) / self.resolution)
        return row, col

    def cell_to_world(self, row, col):
        x = self.origin_x + (col + 0.5) * self.resolution
        y = self.origin_y + (row + 0.5) * self.resolution
        return x, y

    def in_bounds(self, row, col):
        return 0 <= row < self.height and 0 <= col < self.width

    def is_occupied(self, row, col):
        if not self.in_bounds(row, col):
            return True
        return self.data[row, col] >= self.occupied_threshold

    def is_unknown(self, row, col):
        return self.in_bounds(row, col) and self.data[row, col] < 0

    def is_free(self, row, col):
        return not self.is_occupied(row, col)

    def inflate(self, radius):
        cells = int(math.ceil(radius / self.resolution))
        occupied = self.data >= self.occupied_threshold
        inflated = occupied.copy()
        h, w = occupied.shape

        for dr in range(-cells, cells + 1):
            for dc in range(-cells, cells + 1):
                if dr == 0 and dc == 0:
                    continue
                if math.hypot(dr, dc) * self.resolution > radius + 1e-6:
                    continue
                src_r0, src_r1 = max(0, -dr), min(h, h - dr)
                src_c0, src_c1 = max(0, -dc), min(w, w - dc)
                if src_r0 >= src_r1 or src_c0 >= src_c1:
                    continue
                inflated[src_r0 + dr:src_r1 + dr, src_c0 + dc:src_c1 + dc] |= \
                    occupied[src_r0:src_r1, src_c0:src_c1]

        new_data = self.data.copy()
        new_data[inflated] = OCCUPIED
        return GridMap(new_data, self.resolution, self.origin_x, self.origin_y,
                       self.occupied_threshold)

    def clear_around(self, row, col, radius_cells):
        for dr in range(-radius_cells, radius_cells + 1):
            for dc in range(-radius_cells, radius_cells + 1):
                r, c = row + dr, col + dc
                if self.in_bounds(r, c) and self.data[r, c] >= self.occupied_threshold:
                    self.data[r, c] = FREE
