"""Check height correction against independent synthetic 3D projections."""
import unittest
import cv2
import numpy as np
from piece_height import plane_at_height


class HeightProjectionTests(unittest.TestCase):
    def setUp(self):
        self.square_mm = 31.75
        self.K = np.array([[608.3, 0, 327.4], [0, 608.0, 257.8], [0, 0, 1.]])
        self.R = cv2.Rodrigues(np.array([0.18, -0.12, 0.07]))[0]
        self.t = np.array([-120., -110., 550.])
        self.C = -self.R.T @ self.t
        xy = np.array([(c, r) for r in range(1, 8) for c in range(1, 8)], dtype=float)
        H = self.K @ np.column_stack((self.R[:, 0], self.R[:, 1], self.t))
        H = H @ np.diag([self.square_mm, self.square_mm, 1.])
        H /= H[2, 2]
        self.board = {"homography": H, "corners": self.image_at_height(xy, 0), "rmse": 0.}

    def image_at_height(self, xy, height):
        z = np.copysign(height, self.C[2])
        points = np.column_stack((xy * self.square_mm, np.full(len(xy), z)))
        camera = points @ self.R.T + self.t
        pixels = camera @ self.K.T
        return pixels[:, :2] / pixels[:, 2:]

    def test_each_height_maps_all_64_markers_to_their_own_square_centers(self):
        xy = np.array([(c + .5, r + .5) for r in range(8) for c in range(8)], dtype=float)
        for height in (6., 30., 60., 63., 66., 90.):
            plane = plane_at_height(self.board, self.K, self.square_mm, height)
            pixels = self.image_at_height(xy, height)
            homogeneous = np.column_stack((pixels, np.ones(len(pixels))))
            recovered = homogeneous @ np.linalg.inv(plane["homography"]).T
            recovered = recovered[:, :2] / recovered[:, 2:]
            np.testing.assert_allclose(recovered, xy, atol=1e-5)

    def test_zero_height_matches_measured_board_mapping(self):
        plane = plane_at_height(self.board, self.K, self.square_mm, 0.)
        np.testing.assert_allclose(plane["homography"], self.board["homography"], atol=1e-8)

    def test_60mm_needs_more_correction_than_6mm(self):
        small = plane_at_height(self.board, self.K, self.square_mm, 6.)
        large = plane_at_height(self.board, self.K, self.square_mm, 60.)
        self.assertGreater(large["max_center_shift_px"], small["max_center_shift_px"] * 9)

    def test_invalid_heights_and_square_size_are_rejected(self):
        for square, height in ((0., 60.), (31.75, -1.), (31.75, 1000.)):
            with self.assertRaises(RuntimeError):
                plane_at_height(self.board, self.K, square, height)


if __name__ == "__main__":
    unittest.main()
