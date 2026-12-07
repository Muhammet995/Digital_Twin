

from dataclasses import dataclass
from typing import List, Optional, Tuple

import cv2
import numpy as np
from omni.isaac.sensor import Camera


@dataclass
class BoxDetection:
    x: float
    y: float
    z: float
    pixel_x: float
    pixel_y: float
    depth: float


class VisionSystem:
    

    def __init__(
        self,
        camera_prim_path: str,
        resolution: Tuple[int, int] = (640, 480),
        roi: Tuple[int, int, int, int] = (140, 42, 580, 438),  # x1, y1, x2, y2
        empty_belt_depth: float = 2.0358,
        focal_length_px: float = 514.7,
        principal_point: Tuple[float, float] = (320.0, 240.0),
        presence_min_area: float = 500.0,
        capture_min_area: float = 7000.0,
    ):
        self._camera_prim_path = camera_prim_path
        self._resolution = resolution
        self._roi_x1, self._roi_y1, self._roi_x2, self._roi_y2 = roi
        self._empty_belt_depth = empty_belt_depth
        self._focal_length_px = focal_length_px
        self._cx, self._cy = principal_point
        self._presence_min_area = presence_min_area
        self._capture_min_area = capture_min_area

        self._camera: Optional[Camera] = None
        self._shadow_clean_kernel = np.ones((5, 5), np.uint8)

    def initialize(self) -> None:
        
        self._camera = Camera(prim_path=self._camera_prim_path, resolution=self._resolution)
        self._camera.initialize()
        self._camera.add_distance_to_image_plane_to_frame()

        # Fix stale non square pixel aperture, correcting vertical aperture to match the
        # resolution's aspect ratio makes get_intrinsics_matrix() derived math consistent
        width, height = self._camera.get_resolution()
        self._camera.set_vertical_aperture(
            self._camera.get_horizontal_aperture() * (height / width),
            maintain_square_pixels=False,
        )

    def _roi_depth(self) -> Optional[np.ndarray]:
        if self._camera is None:
            return None
        current_frame = self._camera.get_current_frame()
        if current_frame is None or "distance_to_image_plane" not in current_frame:
            return None
        depth_image = current_frame["distance_to_image_plane"]
        if depth_image is None:
            return None
        return depth_image[self._roi_y1:self._roi_y2, self._roi_x1:self._roi_x2]

    def _binary_mask(self, roi_depth: np.ndarray) -> np.ndarray:
        threshold = self._empty_belt_depth - 0.03
        mask = ((roi_depth < threshold) & (roi_depth > 0.1)).astype(np.uint8) * 255
        # Anti shadow filter
        return cv2.morphologyEx(mask, cv2.MORPH_OPEN, self._shadow_clean_kernel)

    def is_object_present(self) -> bool:
        """Cheap per-frame presence check - counts a box even if only partially inside the ROI."""
        roi_depth = self._roi_depth()
        if roi_depth is None:
            return False
        mask = self._binary_mask(roi_depth)
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        return any(cv2.contourArea(c) > self._presence_min_area for c in contours)

    def _unproject(self, px: float, py: float, depth: float) -> np.ndarray:
        camera_point = np.array([
            (px - self._cx) * depth / self._focal_length_px,
            (py - self._cy) * depth / self._focal_length_px,
            depth,
            1.0,
        ], dtype=np.float64)
        view_matrix_ros = np.array(self._camera.get_view_matrix_ros())
        world_point = np.linalg.inv(view_matrix_ros) @ camera_point
        return world_point[:3]

    def capture(self, debug_image_path: Optional[str] = None) -> List[BoxDetection]:
        
        roi_depth = self._roi_depth()
        if roi_depth is None:
            if debug_image_path is not None:
                print("[VISION] capture(): no depth frame available yet")
            return []

        mask = self._binary_mask(roi_depth)
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        roi_height, roi_width = mask.shape[:2]

        detections: List[BoxDetection] = []
        debug_contours = []  # (contour, accepted, reason) for debugging

        for contour in contours:
            area = cv2.contourArea(contour)
            if area <= self._capture_min_area:
                debug_contours.append((contour, False, f"area {area:.0f} <= {self._capture_min_area:.0f}"))
                continue

            
            clip_x, clip_y, clip_w, clip_h = cv2.boundingRect(contour)
            if clip_x <= 0 or clip_y <= 0 or clip_x + clip_w >= roi_width or clip_y + clip_h >= roi_height:
                debug_contours.append((contour, False, "touches ROI edge"))
                continue

            moments = cv2.moments(contour)
            if moments["m00"] != 0:
                pixel_cx = moments["m10"] / moments["m00"]
                pixel_cy = moments["m01"] / moments["m00"]
            else:
                bx, by, bw, bh = cv2.boundingRect(contour)
                pixel_cx = bx + bw / 2.0
                pixel_cy = by + bh / 2.0

            
            single_mask = np.zeros_like(mask)
            cv2.drawContours(single_mask, [contour], -1, 255, -1)
            core_mask = cv2.erode(single_mask, self._shadow_clean_kernel, iterations=2)
            if np.count_nonzero(core_mask) == 0:
                core_mask = single_mask
            centroid_depth = float(np.median(roi_depth[core_mask == 255]))

            full_px = self._roi_x1 + pixel_cx
            full_py = self._roi_y1 + pixel_cy
            world_point = self._unproject(full_px, full_py, centroid_depth)

            detections.append(BoxDetection(
                x=float(world_point[0]),
                y=float(world_point[1]),
                z=float(world_point[2]),
                pixel_x=full_px,
                pixel_y=full_py,
                depth=centroid_depth,
            ))
            debug_contours.append((contour, True, "accepted"))

        if debug_image_path is not None:
            self._save_debug_frame(debug_image_path, debug_contours)

        return detections

    def _save_debug_frame(self, path: str, debug_contours: List[tuple]) -> None:
        rgba = self._camera.get_rgba()
        if rgba is None:
            print("[VISION] capture(): no RGBA frame available for debug image")
            return
        bgr = cv2.cvtColor(rgba, cv2.COLOR_RGBA2BGR)
        cv2.rectangle(bgr, (self._roi_x1, self._roi_y1), (self._roi_x2, self._roi_y2), (255, 0, 0), 2)
        for contour, accepted, reason in debug_contours:
            full_frame_contour = contour + np.array([[self._roi_x1, self._roi_y1]])
            color = (0, 255, 0) if accepted else (0, 0, 255)
            cv2.drawContours(bgr, [full_frame_contour], -1, color, 2)
            x, y, w, h = cv2.boundingRect(full_frame_contour)
            cv2.putText(bgr, reason, (x, max(0, y - 5)), cv2.FONT_HERSHEY_SIMPLEX, 0.4, color, 1)
        cv2.imwrite(path, bgr)
        print(f"[VISION] debug frame saved: {path} ({len(debug_contours)} raw contours in ROI)")
