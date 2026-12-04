from bounded_volume_hierarchy import BoundedVolumeHierarchy
from triangle import Triangle


def test_insert_and_remove_two_triangles():
    left = Triangle((0, 2), (2, 2), (0, 5))
    right = Triangle((5, 1), (7, 1), (5, 4))
    tree = BoundedVolumeHierarchy()

    tree.insert(left)
    assert tree.root.shape is left
    assert tree.root.height == 0

    tree.insert(right)
    assert tree.root.shape is None
    assert tree.root.height == 1
    assert tree.root.min_corner == (0, 1)
    assert tree.root.max_corner == (7, 5)

    tree.remove(right)
    assert tree.root.shape is left
    assert tree.root.height == 0
    assert tree.root.min_corner == (0, 2)
    assert tree.root.max_corner == (2, 5)

    tree.remove(left)
    assert tree.root is None


def assert_avl_heights(node):
    if node is None:
        return -1

    left_height = assert_avl_heights(node.left)
    right_height = assert_avl_heights(node.right)

    assert abs(left_height - right_height) <= 1
    assert node.height == 1 + max(left_height, right_height)
    return node.height


def test_remove_rebalances_tree():
    triangles = [
        Triangle((x, 0), (x + 2, 0), (x, 2))
        for x in range(0, 20, 4)
    ]
    tree = BoundedVolumeHierarchy()
    tree.build_bvh(triangles)
    original_root = tree.root

    tree.remove(triangles[0])

    assert tree.root is not original_root
    assert_avl_heights(tree.root)
    assert tree.root.min_corner == (4, 0)
    assert tree.root.max_corner == (18, 2)
    assert tree.find_collision((0.5, 0.5)) == set()

    for index, triangle in enumerate(triangles[1:], start=1):
        assert tree.find_collision((4 * index + 0.5, 0.5)) == {triangle}

