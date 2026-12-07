from isaacsim import SimulationApp
simulation_app = SimulationApp({"headless": False})
from omni.isaac.core.utils.extensions import enable_extension

enable_extension("isaacsim.asset.gen.conveyor")

simulation_app.update()

import numpy as np

from omni.isaac.core import World
from omni.isaac.core.utils.stage import open_stage
from omni.isaac.core.utils.prims import get_prim_at_path
from omni.isaac.core.prims import XFormPrim

import cv2
import time
from omni.isaac.sensor import Camera

import carb
import carb.input
import omni.appwindow

USD_PATH = r"C:\isaac-sim-projects\scenes\camera_test.usd"


def main():
    print(f"Loading Digital Twin from: {USD_PATH}")
    open_stage(usd_path=USD_PATH)

    world = World()
    world.reset()
    world.play()

    for _ in range(5):
        world.step(render=True)

    print("Booting Vision System...")

    try:
        vision_camera = Camera(
           prim_path="/World/Camera",
           resolution=(640, 480)
        )

        vision_camera.initialize()
        vision_camera.add_distance_to_image_plane_to_frame()

        
        width, height = vision_camera.get_resolution()
        vision_camera.set_vertical_aperture(
            vision_camera.get_horizontal_aperture() * (height / width),
            maintain_square_pixels=False
        )

        
        cam_pos, cam_quat = vision_camera.get_world_pose()
        intrinsics = vision_camera.get_intrinsics_matrix()
        print(f"[CAMERA DIAGNOSTIC] world_pos={cam_pos} world_quat(wxyz)={cam_quat}")
        print(f"[CAMERA DIAGNOSTIC] fx={float(intrinsics[0][0]):.4f} fy={float(intrinsics[1][1]):.4f} "
              f"cx={float(intrinsics[0][2]):.4f} cy={float(intrinsics[1][2]):.4f}")
    except Exception as e:
        print(f"CAMERA ERROR: {e}")

    
    BOX_PATHS = ["/World/Box_1", "/World/Box_2"]
    ground_truth_boxes = {}
    for box_path in BOX_PATHS:
        try:
            ground_truth_boxes[box_path] = XFormPrim(box_path)
        except Exception as e:
            print(f"BOX PRIM ERROR ({box_path}): {e}")

    
    g_key_pressed = False
    h_key_pressed = False

    def _on_keyboard_event(event):
        nonlocal g_key_pressed, h_key_pressed
        if event.type == carb.input.KeyboardEventType.KEY_PRESS:
            if event.input == carb.input.KeyboardInput.G:
                g_key_pressed = True
            elif event.input == carb.input.KeyboardInput.H:
                h_key_pressed = True
        return True

    app_window = omni.appwindow.get_default_app_window()
    input_interface = carb.input.acquire_input_interface()
    keyboard_sub = input_interface.subscribe_to_keyboard_events(
        app_window.get_keyboard(), _on_keyboard_event
    )

    ROI_X1, ROI_Y1 = 140, 42
    ROI_X2, ROI_Y2 = 580, 438
    EMPTY_BELT_DEPTH = 2.0358

    
    FITTED_FOCAL_PX = 514.7
    PRINCIPAL_POINT_X, PRINCIPAL_POINT_Y = 320.0, 240.0

    def unproject_to_world(camera, px, py, depth):
        camera_point = np.array([
            (px - PRINCIPAL_POINT_X) * depth / FITTED_FOCAL_PX,
            (py - PRINCIPAL_POINT_Y) * depth / FITTED_FOCAL_PX,
            depth,
            1.0
        ], dtype=np.float64)
        view_matrix_ros = np.array(camera.get_view_matrix_ros())
        world_point = np.linalg.inv(view_matrix_ros) @ camera_point
        return world_point[:3]

    while simulation_app.is_running():  #Main loop

         try:

            
            world.step(render=True)

            rgba_image = vision_camera.get_rgba()
            current_frame = vision_camera.get_current_frame()

            depth_image = None

            if current_frame is not None and "distance_to_image_plane" in current_frame:
               depth_image = current_frame["distance_to_image_plane"]

            if rgba_image is not None and depth_image is not None:

               roi_depth_data = depth_image[ROI_Y1:ROI_Y2, ROI_X1:ROI_X2]
               BOX_THRESHOLD = EMPTY_BELT_DEPTH - 0.03

               binary_mask = ((roi_depth_data < BOX_THRESHOLD) & (roi_depth_data > 0.1)).astype(np.uint8) * 255

               
               SHADOW_CLEAN_KERNEL = np.ones((5, 5), np.uint8)
               binary_mask = cv2.morphologyEx(binary_mask, cv2.MORPH_OPEN, SHADOW_CLEAN_KERNEL)

               contours, _ = cv2.findContours(binary_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

               detected_heights = []

               roi_height, roi_width = binary_mask.shape[:2]

               for contour in contours:
                  if cv2.contourArea(contour) > 7000:

                     
                     clip_x, clip_y, clip_w, clip_h = cv2.boundingRect(contour)
                     if clip_x <= 0 or clip_y <= 0 or clip_x + clip_w >= roi_width or clip_y + clip_h >= roi_height:
                        print(f"[WARNING] Detection touches ROI edge (bbox=({clip_x},{clip_y},{clip_w},{clip_h})) "
                              f"- skipping, reading would be biased by clipping.")
                        continue

                     
                     M = cv2.moments(contour)
                     if M["m00"] != 0:
                        pixel_cx = M["m10"] / M["m00"]
                        pixel_cy = M["m01"] / M["m00"]
                     else:
                        pixel_x, pixel_y, box_w, box_h = cv2.boundingRect(contour)
                        pixel_cx = pixel_x + (box_w / 2.0)
                        pixel_cy = pixel_y + (box_h / 2.0)

                     
                     single_box_mask = np.zeros_like(binary_mask)
                     cv2.drawContours(single_box_mask, [contour], -1, 255, -1)
                     core_mask = cv2.erode(single_box_mask, SHADOW_CLEAN_KERNEL, iterations=2)
                     if np.count_nonzero(core_mask) == 0:
                        core_mask = single_box_mask

                     centroid_depth = np.median(roi_depth_data[core_mask == 255])

                    
                     full_px = ROI_X1 + pixel_cx
                     full_py = ROI_Y1 + pixel_cy

                     world_point = unproject_to_world(vision_camera, full_px, full_py, float(centroid_depth))

                     world_x = float(world_point[0])
                     world_y = float(world_point[1])
                     absolute_target_z = float(world_point[2])

                     detected_heights.append({
                        "z": absolute_target_z,
                        "x": world_x,
                        "y": world_y,
                        "px": full_px,
                        "py": full_py,
                        "depth": float(centroid_depth)
                     })

                     

               if g_key_pressed:
                  print("\n===== [G] CAMERA vs REAL BOX COORDINATES =====")

                  if detected_heights:
                     for i, det in enumerate(detected_heights):
                        print(f"  CAMERA detection #{i+1} -> X: {det['x']:.4f}m | Y: {det['y']:.4f}m | Height(Z): {det['z']:.4f}m "
                              f"| pixel=({det['px']:.2f}, {det['py']:.2f}) depth={det['depth']:.4f}m")
                  else:
                     print("  CAMERA detection -> no boxes detected in ROI right now")

                  for box_path, box_prim in ground_truth_boxes.items():
                     real_pos, _ = box_prim.get_world_pose()
                     print(f"  REAL {box_path} -> X: {real_pos[0]:.4f}m | Y: {real_pos[1]:.4f}m | Z: {real_pos[2]:.4f}m")

                  print("===============================================\n")
                  g_key_pressed = False

               bgr_image = cv2.cvtColor(rgba_image, cv2.COLOR_RGBA2BGR)
               cv2.rectangle(bgr_image, (ROI_X1, ROI_Y1), (ROI_X2, ROI_Y2), (255, 0, 0), 2)


               cv2.imwrite("C:/isaac-sim-projects/debug_vision_feed.jpg", bgr_image)

               if h_key_pressed:
                  snapshot_path = f"C:/isaac-sim-projects/roi_snapshot_{time.strftime('%Y%m%d_%H%M%S')}.jpg"
                  cv2.imwrite(snapshot_path, bgr_image)
                  print(f"[H] ROI snapshot saved -> {snapshot_path}")
                  h_key_pressed = False

         except Exception as e:
            print(f"Loop Error: {e}")
            world.step(render=True)


main()
