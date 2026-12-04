from __future__ import annotations

from typing import Optional, Tuple

from shape import Shape
from vector2d import Vector2D

Point = Tuple[float, float]


class Triangle(Shape):

    def __init__(self, a: Point, b: Point, c: Point):
        self.a: Point = a
        self.b: Point = b
        self.c: Point = c

    # ------------------------------------------------------------------
    # Shape interface – to be implemented
    # ------------------------------------------------------------------
    def get_min_surrounding_point(self) -> Point:
        x_min = min(self.a[0], self.b[0], self.c[0])
        y_min = min(self.a[1], self.b[1], self.c[1])
        return (x_min, y_min)

    def get_max_surrounding_point(self) -> Point:
        x_max = max(self.a[0], self.b[0], self.c[0])
        y_max = max(self.a[1], self.b[1], self.c[1])
        return (x_max, y_max)

    def get_center(self) -> Point:
        x_center = (self.a[0] + self.b[0] + self.c[0]) / 3
        y_center = (self.a[1] + self.b[1] + self.c[1]) / 3
        return (x_center, y_center)

    def find_intersection(self, origin: Point, direction: Vector2D) -> Optional[Point]:
        t1 = self.edge_hit_time_helper(origin, direction, self.a, self.b)
        t2 = self.edge_hit_time_helper(origin, direction, self.b, self.c)
        t3 = self.edge_hit_time_helper(origin, direction, self.c, self.a)

        t_values = [t for t in [t1, t2, t3] if t is not None]
        if not t_values:
            return None

        min_t = min(t_values)
        intersection_point = (origin[0] + min_t * direction.x, origin[1] + min_t * direction.y)
        return intersection_point
       
    def contains_point(self, point: Point) -> bool:

        def cross_product(p1: Point, p2: Point, p3: Point) -> float:
            return (p2[0] - p1[0]) * (p3[1] - p1[1]) - (p2[1] - p1[1]) * (p3[0] - p1[0])

        cross1 = cross_product(self.a, self.b, point)
        cross2 = cross_product(self.b, self.c, point)
        cross3 = cross_product(self.c, self.a, point)
        same_sign = (cross1 >= 0 and cross2 >= 0 and cross3 >= 0) or (cross1 <= 0 and cross2 <= 0 and cross3 <= 0)
        return same_sign

    # ------------------------------------------------------------------
    # Dunder helpers
    # ------------------------------------------------------------------
    def __repr__(self) -> str:
        return f"Triangle({self.a}, {self.b}, {self.c})"

    def __eq__(self, other):
        if not isinstance(other, Triangle):
            return False
        return self.a == other.a and self.b == other.b and self.c == other.c

    def __hash__(self):
        return hash((self.a, self.b, self.c)) 

    def edge_hit_time_helper(self, origin: Point, direction: Vector2D, edge_start: Point, edge_end: Point) -> Optional[float]:
        edge_vector = Vector2D(edge_end[0] - edge_start[0], edge_end[1] - edge_start[1])
        offset = Vector2D(edge_start[0] - origin[0], edge_start[1] - origin[1])
        denominator = direction.x * edge_vector.y - direction.y * edge_vector.x
        numerator1 = offset.x * edge_vector.y - offset.y * edge_vector.x
        numerator2 = offset.x * direction.y - offset.y * direction.x

        if denominator != 0:
            t = numerator1 / denominator
            u = numerator2 / denominator
            if 0 <= t and 0 <= u <= 1:
                return t
        elif numerator2 == 0:
            if direction.x ** 2 + direction.y ** 2 == 0:
                return None
            start_time = ((edge_start[0] - origin[0]) * direction.x + (edge_start[1] - origin[1]) * direction.y) / (direction.x ** 2 + direction.y ** 2)
            end_time = ((edge_end[0] - origin[0]) * direction.x + (edge_end[1] - origin[1]) * direction.y) / (direction.x ** 2 + direction.y ** 2)
            if start_time > end_time:
                start_time, end_time = end_time, start_time
            if end_time >= 0:
                return max(0, start_time)
        return None