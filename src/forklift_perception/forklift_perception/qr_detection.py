"""
QR detection and decoding from camera pixels only (OpenCV, no ROS).

This module has no data about the simulator. The input is an image. The output is the
decoded text and the four symbol corners in pixel coordinates.
"""

from dataclasses import dataclass

import cv2
import numpy as np


@dataclass
class QrCandidate:
    payload: str                 # '' if a symbol was found but the decode was not possible
    corners: np.ndarray          # (4, 2) float32 px: top-left, top-right, bottom-right,
    #                              bottom-left of the symbol, in its own orientation

    @property
    def side_length_px(self):
        c = self.corners
        return float(np.mean([np.linalg.norm(c[i] - c[(i + 1) % 4]) for i in range(4)]))

    @property
    def centre_px(self):
        return self.corners.mean(axis=0)


class QrDetector:
    """
    Find and decode all QR codes in a grayscale image.

    Procedure: find each symbol with the multi-code *detector* of OpenCV. Then decode each
    symbol separately on its own crop (scaled up if it is small). In Gazebo, the combined
    multi-code decoder of OpenCV 4.6 gave the payload of one code for two different symbols
    and did not report other symbols. Thus, it attached a payload to the wrong corners. When
    each crop is decoded separately, each payload comes from the symbol that the module read.
    """

    def __init__(self, min_side_px=12.0, crop_margin=0.35, upscale_below_px=90.0):
        self.detector = cv2.QRCodeDetector()
        self.min_side_px = min_side_px
        self.crop_margin = crop_margin
        self.upscale_below_px = upscale_below_px
        self._calls = 0                 # frames without a symbol in the full image
        self._hot = 0                   # frames in which the part search runs on every frame

    def detect(self, gray):
        if gray.ndim != 2:
            raise ValueError('expected a single-channel image')
        quads = self._locate(gray)
        result = []
        for quad in quads:
            cand = QrCandidate('', quad)
            if cand.side_length_px < self.min_side_px or not _is_convex_quad(quad):
                continue
            if any(np.linalg.norm(cand.centre_px - r.centre_px) < 0.5 * cand.side_length_px
                   for r in result):
                continue                      # duplicate location of an accepted symbol
            result.append(self._decode_crop(gray, cand))
        return result

    def _locate(self, gray):
        try:
            ok, points = self.detector.detectMulti(gray)
        except cv2.error:
            ok, points = False, None
        if ok and points is not None and len(points):
            return [p.reshape(4, 2).astype(np.float32) for p in points]
        try:
            ok, points = self.detector.detect(gray)
        except cv2.error:               # OpenCV raises it for some images (convexHull): not fatal
            ok, points = False, None
        if ok and points is not None:
            return [points.reshape(4, 2).astype(np.float32)]
        return self._locate_in_tiles(gray)

    def _locate_in_tiles(self, gray):
        """
        Search four overlapping parts of the image: upper, lower, left and right.

        The OpenCV locator often finds nothing if two symbols are in the image: one above the
        other (the loads on two levels of a rack) or side by side (two loads in a row). Each
        symbol is found alone in a part. The corners are in image coordinates.
        """
        # The part search costs about 20 ms. When nothing was found in the last frames, it runs
        # on every third frame (a load is in the view for seconds). After a find, on every frame.
        self._calls += 1
        if self._hot <= 0 and (self._calls - 1) % 3:
            return []
        h, w = gray.shape
        tiles = ((0, int(0.62 * h), 0, w), (int(0.38 * h), h, 0, w),
                 (0, h, 0, int(0.62 * w)), (0, h, int(0.38 * w), w))
        found = []
        for y0, y1, x0, x1 in tiles:
            try:
                ok, points = self.detector.detect(gray[y0:y1, x0:x1])
            except cv2.error:
                continue
            if ok and points is not None:
                found.append(points.reshape(4, 2).astype(np.float32) + np.float32([x0, y0]))
        self._hot = 10 if found else self._hot - 1
        return found

    def _decode_crop(self, gray, cand):
        """Decode one symbol from a crop around it. Correct the corners from the crop result."""
        side = cand.side_length_px
        lo = np.floor(cand.corners.min(axis=0) - self.crop_margin * side).astype(int)
        hi = np.ceil(cand.corners.max(axis=0) + self.crop_margin * side).astype(int)
        lo = np.maximum(lo, 0)
        hi = np.minimum(hi, [gray.shape[1], gray.shape[0]])
        crop = gray[lo[1]:hi[1], lo[0]:hi[0]]
        if crop.size == 0:
            return cand
        scale = 2.0 if side < self.upscale_below_px else 1.0
        if scale != 1.0:
            crop = cv2.resize(crop, None, fx=scale, fy=scale, interpolation=cv2.INTER_CUBIC)
        try:
            text, points, _ = self.detector.detectAndDecode(crop)
        except cv2.error:
            text, points = '', None
        if text and points is not None:
            corners = points.reshape(4, 2).astype(np.float32) / scale + lo.astype(np.float32)
            # The crop can contain part of an adjacent symbol. Accept the decode only if
            # it comes from the symbol that the module found.
            if np.linalg.norm(corners.mean(axis=0) - cand.centre_px) <= 0.25 * side:
                return QrCandidate(text, corners)
        return self._decode_rectified(gray, cand)

    def _decode_rectified(self, gray, cand, size=300, margin=0.2):
        """
        Decode after the located quad is warped to a fronto-parallel square.

        If the perspective makes a symbol very short (the camera looks down at approximately
        45-60 deg at short range), the decode is frequently not successful. If the module
        removes the perspective first, the decode is successful. The corners of the result
        are the initially located corners (already in image space).
        """
        pad = size * margin
        dst = np.float32([[pad, pad], [pad + size, pad], [pad + size, pad + size],
                          [pad, pad + size]])
        h = cv2.getPerspectiveTransform(cand.corners.astype(np.float32), dst)
        full = int(round(size + 2 * pad))
        flat = cv2.warpPerspective(gray, h, (full, full), flags=cv2.INTER_LINEAR,
                                   borderValue=255)
        try:
            text, points, _ = self.detector.detectAndDecode(flat)
        except cv2.error:
            return cand
        if not text or points is None:
            return cand                       # found, but the decode is not possible
        return QrCandidate(text, cand.corners)


def _is_convex_quad(corners):
    """Reject corner sets that are not valid (sometimes, OpenCV gives twisted quads)."""
    c = corners.astype(np.float64)
    cross = [np.cross(c[(i + 1) % 4] - c[i], c[(i + 2) % 4] - c[(i + 1) % 4]) for i in range(4)]
    return all(x > 0 for x in cross) or all(x < 0 for x in cross)
