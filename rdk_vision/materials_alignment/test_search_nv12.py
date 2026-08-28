import unittest

import cv2
import numpy as np

from search_nv12 import (
    letterbox_nv12,
    nv12_to_bgr,
    pack_nv12,
    prepare_search_frame,
    resize_nv12,
    select_vertical_eye,
    split_nv12,
)


class SearchNv12Tests(unittest.TestCase):
    def setUp(self):
        self.y = np.arange(8 * 6, dtype=np.uint8).reshape(6, 8)
        self.uv = np.zeros((3, 4, 2), dtype=np.uint8)
        self.uv[..., 0] = 90
        self.uv[..., 1] = 160

    def test_split_round_trip_with_stride(self):
        rows = np.zeros((9, 12), dtype=np.uint8)
        rows[:6, :8] = self.y
        rows[6:, :8] = self.uv.reshape(3, 8)
        y, uv = split_nv12(rows.tobytes(), 8, 6, 12)
        np.testing.assert_array_equal(y, self.y)
        np.testing.assert_array_equal(uv, self.uv)

    def test_rotate_preserves_uv_channel_order(self):
        uv = np.arange(3 * 4 * 2, dtype=np.uint8).reshape(3, 4, 2)
        y, rotated_uv = resize_nv12(self.y, uv, 8, 6, rotate_180=True)
        np.testing.assert_array_equal(y, self.y[::-1, ::-1])
        np.testing.assert_array_equal(rotated_uv, uv[::-1, ::-1, :])

    def test_select_left_eye_from_vertical_combined_nv12(self):
        combined_y = np.vstack((self.y, self.y + 50))
        combined_uv = np.vstack((self.uv, self.uv + 20))
        left_y, left_uv = select_vertical_eye(combined_y, combined_uv, "left")
        right_y, right_uv = select_vertical_eye(combined_y, combined_uv, "right")
        np.testing.assert_array_equal(left_y, self.y)
        np.testing.assert_array_equal(left_uv, self.uv)
        np.testing.assert_array_equal(right_y, self.y + 50)
        np.testing.assert_array_equal(right_uv, self.uv + 20)

    def test_letterbox_shape_and_neutral_padding(self):
        packed, ratio, (left, top) = letterbox_nv12(
            self.y, self.uv, 10, 10
        )
        self.assertEqual(packed.size, 10 * 10 * 3 // 2)
        self.assertGreater(ratio, 0.0)
        self.assertEqual(left % 2, 0)
        self.assertEqual(top % 2, 0)

    def test_prepare_search_frame_shapes(self):
        packed = pack_nv12(self.y, self.uv)
        frame, model_input, ratio, padding, frame_shape = prepare_search_frame(
            packed,
            8,
            6,
            8,
            4,
            8,
            8,
            True,
        )
        self.assertEqual(frame.shape, (2, 4, 3))
        self.assertEqual(model_input.shape, (8 * 8 * 3 // 2,))
        self.assertEqual(frame_shape, (2, 4))
        self.assertGreater(ratio, 0.0)
        self.assertEqual(len(padding), 2)

    def test_prepare_can_skip_bgr_for_inference_only_frame(self):
        packed = pack_nv12(self.y, self.uv)
        frame, model_input, _ratio, _padding, frame_shape = prepare_search_frame(
            packed, 8, 6, 8, 4, 8, 8, False, make_bgr=False
        )
        self.assertIsNone(frame)
        self.assertEqual(frame_shape, (2, 4))
        self.assertEqual(model_input.size, 8 * 8 * 3 // 2)

    def test_prepare_can_skip_model_input_for_live_pause_preview(self):
        packed = pack_nv12(self.y, self.uv)
        frame, model_input, _ratio, _padding, frame_shape = prepare_search_frame(
            packed,
            8,
            6,
            8,
            4,
            8,
            8,
            False,
            make_bgr=True,
            make_model_input=False,
        )
        self.assertEqual(frame.shape, (2, 4, 3))
        self.assertIsNone(model_input)
        self.assertEqual(frame_shape, (2, 4))

    def test_bgr_conversion_matches_opencv(self):
        packed = pack_nv12(self.y, self.uv).reshape(9, 8)
        expected = cv2.cvtColor(packed, cv2.COLOR_YUV2BGR_NV12)
        np.testing.assert_array_equal(nv12_to_bgr(self.y, self.uv), expected)


if __name__ == "__main__":
    unittest.main()
