import unittest

from search_target_tracking import (
    choose_locked_candidate,
    filter_acquisition_candidates,
)


def candidate(box, overlap, score=0.8, class_id=0, name="ordinary_green_cube"):
    return {
        "box": box,
        "overlap": overlap,
        "score": score,
        "class_id": class_id,
        "name": name,
    }


class LockMatchingTests(unittest.TestCase):
    def test_iou_match_remains_primary(self):
        found, reason = choose_locked_candidate(
            [candidate((12, 10, 112, 110), 0.70)],
            (10, 10, 110, 110), 0.15)
        self.assertIsNotNone(found)
        self.assertEqual(reason, "iou")

    def test_bounded_center_motion_survives_non_overlapping_box_jump(self):
        moving = candidate((110, 10, 210, 110), 0.0)
        found, reason = choose_locked_candidate(
            [moving], (10, 10, 110, 110), 0.15)
        self.assertIs(found, moving)
        self.assertEqual(reason, "center_motion")

    def test_far_same_class_object_cannot_inherit_lock(self):
        found, reason = choose_locked_candidate(
            [candidate((500, 500, 600, 600), 0.0)],
            (10, 10, 110, 110), 0.15)
        self.assertIsNone(found)
        self.assertEqual(reason, "out_of_bounds")

    def test_large_apparent_size_jump_cannot_inherit_lock(self):
        found, reason = choose_locked_candidate(
            [candidate((35, 35, 75, 75), 0.10)],
            (10, 10, 110, 110), 0.15)
        self.assertIsNone(found)
        self.assertEqual(reason, "out_of_bounds")

    def test_nearest_bounded_candidate_wins(self):
        near = candidate((95, 10, 195, 110), 0.05, 0.70)
        farther = candidate((110, 10, 210, 110), 0.10, 0.95)
        found, reason = choose_locked_candidate(
            [farther, near], (10, 10, 110, 110), 0.15)
        self.assertIs(found, near)
        self.assertEqual(reason, "center_motion")


class AcquisitionPolicyTests(unittest.TestCase):
    def test_ordinary_prefix_excludes_orange_and_black(self):
        candidates = [
            candidate((0, 0, 10, 10), 0.0),
            candidate((0, 0, 10, 10), 0.0, class_id=3,
                      name="casualty_orange_cuboid"),
            candidate((0, 0, 10, 10), 0.0, class_id=1,
                      name="core_black_triangular_pyramid"),
        ]
        eligible = filter_acquisition_candidates(candidates, "ordinary_")
        self.assertEqual([item["name"] for item in eligible],
                         ["ordinary_green_cube"])

    def test_blue_hazard_is_rejected_even_without_prefix(self):
        candidates = [candidate(
            (0, 0, 10, 10), 0.0, class_id=2,
            name="hazard_lightblue_cube")]
        self.assertEqual(filter_acquisition_candidates(candidates, ""), [])


if __name__ == "__main__":
    unittest.main()
