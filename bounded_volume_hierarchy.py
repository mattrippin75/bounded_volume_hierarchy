from __future__ import annotations

from typing import List, Set, Tuple, Optional

from bvh import BVH, SplitMethod
from shape import Shape
from vector2d import Vector2D
import random

Point = Tuple[float, float]

class Node():
    def __init__(self, shape, min_corner: Point, max_corner: Point):
        self.shape = shape
        self.min_corner = min_corner
        self.max_corner = max_corner
        self.left = None
        self.right = None
        self.height = 0


class BoundedVolumeHierarchy(BVH):

    def __init__(self):
        self._split_method: SplitMethod = SplitMethod.SPLIT_MEDIAN
        self.root: Optional[Node] = None

    # ------------------------------------------------------------------
    # Configuration
    # ------------------------------------------------------------------
    def set_split_method(self, split_method: SplitMethod) -> None:
        self._split_method = split_method

    # ------------------------------------------------------------------
    # Construction & mutation
    # ------------------------------------------------------------------
    def build_bvh(self, shape_list: List[Shape]) -> None:
        self.root = self.build_subtree(shape_list, 0)

    def insert(self, shape: Shape) -> None:
        self.root = self.insert_helper(self.root, shape)

    def remove(self, shape: Shape) -> None:
        self.root = self.remove_helper(self.root, shape)

    # ------------------------------------------------------------------
    # Queries
    # ------------------------------------------------------------------
    def find_collision(self, point: Point) -> Set[Shape]:
        result = set()
        self.collision_helper(self.root, point, result)
        return result

    def intersect_ray(self, origin: Point, direction: Vector2D) -> Optional[Shape]:
        result = self.intersect_ray_helper(self.root, origin, direction)
        if result is not None:
            return result[0]
        return None

    # ------------------------------------------------------------------
    # Diagnostics
    # ------------------------------------------------------------------
    def __str__(self) -> str:  # noqa: Dunder missing
        return self.helper(self.root, 0)

    def build_subtree(self, shape_list: List[Shape], axis: int) -> Optional[Node]:
        if shape_list is None or len(shape_list) == 0:
            return None

        elif len(shape_list) == 1:
            return Node(shape_list[0], shape_list[0].get_min_surrounding_point(), 
                                shape_list[0].get_max_surrounding_point())

        sorted_shapes = sorted(shape_list, key = lambda shape: shape.get_center()[axis])
        middle_index = len(sorted_shapes) // 2
        left_shapes = sorted_shapes[:middle_index]
        right_shapes = sorted_shapes[middle_index:]

        build_left = self.build_subtree(left_shapes, (axis + 1) % 2)
        build_right = self.build_subtree(right_shapes, (axis + 1) % 2)

        min_corner = (min(build_left.min_corner[0], build_right.min_corner[0]),
                      min(build_left.min_corner[1], build_right.min_corner[1]))
        max_corner = (max(build_left.max_corner[0], build_right.max_corner[0]),
                      max(build_left.max_corner[1], build_right.max_corner[1]))

        parent_node = Node(None, min_corner, max_corner)
        parent_node.left = build_left
        parent_node.right = build_right
        parent_node.height = 1 + max(build_left.height, build_right.height)

        return parent_node

    def helper(self, node: Node, depth: int) -> str:
        if node is None:
            return ""
            
        indent = "\t" * depth

        if node.shape is None:
                result = f"{indent}[{node.min_corner}, {node.max_corner}]\n"
        else:
            result = f"{indent}{node.shape.a} {node.shape.b} {node.shape.c}\n"
        result += self.helper(node.left, depth + 1)
        result += self.helper(node.right, depth + 1)
        return result

    def collision_helper(self, node: Node, point: Point, result: Set[Shape]) -> None:
        if node is None:
            return
            
        if (node.min_corner[0] <= point[0] <= node.max_corner[0] and
            node.min_corner[1] <= point[1] <= node.max_corner[1]):
            if node.shape is not None and node.shape.contains_point(point):
                result.add(node.shape)
            self.collision_helper(node.left, point, result)                
            self.collision_helper(node.right, point, result)

    def ray_box_helper(self, origin: Point, direction: Vector2D, min_corner: Point, max_corner: Point) -> bool:
        entry_time = 0.0
        exit_time = float("inf")

        for axis, component in enumerate((direction.x, direction.y)):
            lower = min_corner[axis]
            upper = max_corner[axis]                
            start = origin[axis]

            if component == 0:
                if start < lower or start > upper:
                    return False
                continue

            lower_time = (lower - start) / component
            upper_time = (upper - start) / component

            entry_time = max(entry_time, min(lower_time, upper_time))
            exit_time = min(exit_time, max(lower_time, upper_time))

            if entry_time > exit_time:
                return False

        return True

    def intersect_ray_helper(self, node: Node, origin: Point, direction: Vector2D) -> Optional[Tuple[Shape, float]]:
        if node is None:
            return None

        if not self.ray_box_helper(origin, direction, node.min_corner, node.max_corner):
            return None

        if node.shape is not None:
            intersection_point = node.shape.find_intersection(origin, direction)
            if intersection_point is not None:
                x = intersection_point[0] - origin[0]
                y = intersection_point[1] - origin[1]
                distance = (x ** 2 + y ** 2)
                return (node.shape, distance)
            else:                    
                return None

        left_result = self.intersect_ray_helper(node.left, origin, direction)
        right_result = self.intersect_ray_helper(node.right, origin, direction)

        if left_result is None:
            return right_result
        elif right_result is None:
            return left_result
        else:
            if left_result[1] < right_result[1]:
                return left_result
            else:
                return right_result

    def insert_helper(self, node: Node, shape: Shape) -> Node:
        if node is None:
            return Node(shape, shape.get_min_surrounding_point(), shape.get_max_surrounding_point())

        if node.shape is not None:
            existing_shape = node.shape
            node.shape = None
            node.left = self.insert_helper(node.left, existing_shape)
            node.right = self.insert_helper(node.right, shape)
        else:
            if node.left.shape is None and node.right.shape is not None:
                node.right = self.insert_helper(node.right, shape)
                
            elif node.right.shape is None and node.left.shape is not None:
                node.left = self.insert_helper(node.left, shape)
            else:
                perimeter_left = self.perimeter_increase_helper(node.left, shape)
                perimeter_right = self.perimeter_increase_helper(node.right, shape)
                if perimeter_left < perimeter_right:
                    node.left = self.insert_helper(node.left, shape)
                elif perimeter_right < perimeter_left:
                    node.right = self.insert_helper(node.right, shape)
                else:
                    if node.left.height < node.right.height:
                        node.left = self.insert_helper(node.left, shape)
                    elif node.right.height < node.left.height:
                        node.right = self.insert_helper(node.right, shape)
                    else:
                        random_choice = random.choice([True, False])
                        if random_choice:
                            node.left = self.insert_helper(node.left, shape)
                        else:
                            node.right = self.insert_helper(node.right, shape)

        self.update_node(node)
        return self.rebalance(node)

    def perimeter_increase_helper(self, node: Node, shape: Shape) -> float:
        if node is None:
            return 0.0

        new_min_corner = (min(node.min_corner[0], shape.get_min_surrounding_point()[0]),
                            min(node.min_corner[1], shape.get_min_surrounding_point()[1]))
        new_max_corner = (max(node.max_corner[0], shape.get_max_surrounding_point()[0]),
                            max(node.max_corner[1], shape.get_max_surrounding_point()[1]))

        old_perimeter = (node.max_corner[0] - node.min_corner[0]) + (node.max_corner[1] - node.min_corner[1])
        new_perimeter = (new_max_corner[0] - new_min_corner[0]) + (new_max_corner[1] - new_min_corner[1])

        return (new_perimeter - old_perimeter) * 2

    def rotate_right(self, node: Node) -> Node:
        new_root = node.left
        node.left = new_root.right
        new_root.right = node

        self.update_node(node)
        self.update_node(new_root)

        return new_root


    def update_node(self, node: Node) -> None:
        left = node.left
        right = node.right

        node.min_corner = (
            min(left.min_corner[0], right.min_corner[0]),
            min(left.min_corner[1], right.min_corner[1]),
        )
        node.max_corner = (
            max(left.max_corner[0], right.max_corner[0]),
            max(left.max_corner[1], right.max_corner[1]),
        )
        node.height = 1 + max(left.height, right.height)

    def rotate_left(self, node: Node) -> Node:
        new_root = node.right
        node.right = new_root.left
        new_root.left = node

        self.update_node(node)
        self.update_node(new_root)

        return new_root

    def balance_factor(self, node: Node) -> int:
        left_height = node.left.height if node.left else -1
        right_height = node.right.height if node.right else -1
        return left_height - right_height

    def rebalance(self, node: Node) -> Node:
        balance = self.balance_factor(node)

        if balance > 1:
            if self.balance_factor(node.left) < 0:
                node.left = self.rotate_left(node.left)
            return self.rotate_right(node)

        if balance < -1:
            if self.balance_factor(node.right) > 0:
                node.right = self.rotate_right(node.right)
            return self.rotate_left(node)

        return node

    def remove_helper(self, node: Node, shape: Shape) -> Optional[Node]:
        if node is None:
            return None

        if node.shape is not None:
            if node.shape == shape:
                return None
            else:
                return node

        node.left = self.remove_helper(node.left, shape)
        node.right = self.remove_helper(node.right, shape)

        if node.left is None and node.right is None:
            return None

        if node.left is None:
            return node.right
        elif node.right is None:
            return node.left

        self.update_node(node)
        return self.rebalance(node)