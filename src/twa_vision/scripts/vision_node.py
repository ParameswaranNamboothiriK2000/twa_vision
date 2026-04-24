#!/usr/bin/env python3
"""
vision_node.py  —  TWA Vision-to-Motion Project
Ubuntu 24 + ROS 2 Jazzy | Gemini 335Lg USB depth camera.

The Python deps (ultralytics, pyorbbecsdk, torch, opencv-python, PyQt5)
are not rosdep-resolvable, so launch this inside the Python env that has
them installed — see the README.
"""

import os
# Keep DISPLAY from the parent session if set; only default to :0 if missing.
os.environ.setdefault("DISPLAY", ":0")
# Do NOT force QT_QPA_PLATFORM — let cv2 pick the right one.
os.environ.pop("QT_QPA_PLATFORM", None)
# Import cv2 early so it can set QT_QPA_PLATFORM_PLUGIN_PATH to its bundled
# plugins before anything else touches Qt.
import cv2  # noqa: E402

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PointStamped
from std_msgs.msg import String, Header
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import numpy as np
from ultralytics import YOLO
from collections import deque

from pyorbbecsdk import (
    Pipeline, Config,
    OBSensorType, OBFormat, OBFrameAggregateOutputMode,
    OBStreamType, AlignFilter
)
import tf2_ros

# =============================================================
# CONFIGURATION
# =============================================================
TARGET_CLASSES       = ('mouse',)              # computer mouse — YOLO ignores all other classes
YOLO_MODEL           = 'yolo26n.pt'
SMOOTHING_WINDOW     = 5
DEPTH_ROI_SIZE       = 7
DEPTH_MIN            = 0.2
DEPTH_MAX            = 3.0
WORKSPACE_X_MIN, WORKSPACE_X_MAX = 0.2, 0.7
WORKSPACE_Y_MIN, WORKSPACE_Y_MAX = -0.4, 0.4
WORKSPACE_Z_MIN, WORKSPACE_Z_MAX = 0.1, 0.8
PUBLISH_RATE_HZ      = 15.0
CONFIDENCE_THRESHOLD = 0.35       # lowered to catch borderline glass detections
SHOW_CV_WINDOW       = True       # live OpenCV window for debugging
CAMERA_FRAME         = "camera_link"
ROBOT_BASE_FRAME     = "panda_link0"

class VisionNode(Node):

    def __init__(self):
        super().__init__('vision_node')

        self.target_pub = self.create_publisher(PointStamped, '/target_pose', 10)
        self.status_pub = self.create_publisher(String, '/vision_status', 10)
        self.image_pub = self.create_publisher(Image, '/twa/vision_image', 10)
        self.bridge = CvBridge()

        self.tf_buffer   = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.timer       = self.create_timer(1.0 / PUBLISH_RATE_HZ, self.timer_callback)

        self.get_logger().info(f'Loading YOLO: {YOLO_MODEL}')
        self.model  = YOLO(YOLO_MODEL)
        self.device = 'cuda' if self._check_cuda() else 'cpu'
        self.get_logger().info(f'YOLO device: {self.device.upper()}')

        # Resolve target class names to numeric IDs so YOLO only runs detection
        # for these classes and ignores everything else.
        name_to_id = {v: k for k, v in self.model.names.items()}
        self.target_class_ids = [name_to_id[n] for n in TARGET_CLASSES if n in name_to_id]
        missing = [n for n in TARGET_CLASSES if n not in name_to_id]
        if missing:
            self.get_logger().error(f'Target classes not in model: {missing}')
        self.get_logger().info(
            f'Detecting only: {TARGET_CLASSES} (class ids {self.target_class_ids})'
        )

        self._init_camera()

        self.x_buf = deque(maxlen=SMOOTHING_WINDOW)
        self.y_buf = deque(maxlen=SMOOTHING_WINDOW)
        self.z_buf = deque(maxlen=SMOOTHING_WINDOW)
        self.detect_count    = 0
        self.no_detect_count = 0
        self.last_pt         = None

        self.get_logger().info(
            '\n╔══════════════════════════════════════╗\n'
            '║  TWA Vision Node READY               ║\n'
            f'║  Target : {", ".join(TARGET_CLASSES):<28s}║\n'
            f'║  Camera : Gemini 335Lg (SDK V2)      ║\n'
            f'║  Device : {self.device.upper():<28s}║\n'
            '╚══════════════════════════════════════╝'
        )

    # ----------------------------------------------------------
    def _init_camera(self):
        try:
            self.pipeline = Pipeline()
            info = self.pipeline.get_device().get_device_info()
            self.get_logger().info(f'Camera SN: {info.get_serial_number()}')

            config = Config()

            color_profiles = self.pipeline.get_stream_profile_list(OBSensorType.COLOR_SENSOR)
            self.color_profile = color_profiles.get_video_stream_profile(1280, 720, OBFormat.MJPG, 30)
            config.enable_stream(self.color_profile)

            depth_profiles = self.pipeline.get_stream_profile_list(OBSensorType.DEPTH_SENSOR)
            self.depth_profile = depth_profiles.get_video_stream_profile(1280, 720, OBFormat.Y16, 30)
            config.enable_stream(self.depth_profile)

            config.set_frame_aggregate_output_mode(OBFrameAggregateOutputMode.FULL_FRAME_REQUIRE)
            self.pipeline.start(config)

            self.align_filter = AlignFilter(align_to_stream=OBStreamType.COLOR_STREAM)

            try:
                intr = self.color_profile.get_intrinsic()
                self.fx, self.fy = intr.fx, intr.fy
                self.cx, self.cy = intr.cx, intr.cy
            except Exception:
                self.fx = self.fy = 605.0
                self.cx, self.cy = 640.0, 400.0

            self.get_logger().info(
                f'Intrinsics: fx={self.fx:.1f} fy={self.fy:.1f} '
                f'cx={self.cx:.1f} cy={self.cy:.1f}'
            )
        except Exception as e:
            self.get_logger().error(f'Camera init failed: {e}')
            raise

    # ----------------------------------------------------------
    def timer_callback(self):
        frames = self.pipeline.wait_for_frames(100)
        if frames is None:
            return

        aligned = self.align_filter.process(frames)
        if aligned is None:
            return
        aligned = aligned.as_frame_set()

        color_frame = aligned.get_color_frame()
        depth_frame = aligned.get_depth_frame()
        if color_frame is None or depth_frame is None:
            return

        bgr   = self._to_bgr(color_frame)
        depth, scale = self._to_depth(depth_frame)
        if bgr is None or depth is None:
            return

        # Let YOLO handle resize/letterbox internally so box coords stay in full-res pixel space.
        # classes=... restricts inference to our target class IDs only.
        results  = self.model(bgr, device=self.device, conf=CONFIDENCE_THRESHOLD,
                              imgsz=640, classes=self.target_class_ids, verbose=False)
        best_box  = None
        best_conf = 0.0
        best_name = ''
        all_dets  = []                      # every detection, for the debug overlay

        for r in results:
            for box in r.boxes:
                name = self.model.names[int(box.cls[0])]
                conf = float(box.conf[0])
                xyxy = box.xyxy[0].cpu().numpy()
                all_dets.append((name, conf, xyxy))
                if name in TARGET_CLASSES and conf > best_conf:
                    best_conf = conf
                    best_name = name
                    best_box  = xyxy

        z_m = None
        if best_box is not None:
            pcx = int((best_box[0] + best_box[2]) / 2)
            pcy = int((best_box[1] + best_box[3]) / 2)
            z_m = self._depth_at(depth, pcx, pcy, scale)

            if z_m is not None and DEPTH_MIN < z_m < DEPTH_MAX:
                xc = (pcx - self.cx) * z_m / self.fx
                yc = (pcy - self.cy) * z_m / self.fy

                ok, xr, yr, zr = self._tf2_transform(xc, yc, z_m)
                if not ok:
                    xr, yr, zr = self._fallback_transform(xc, yc, z_m)

                self.x_buf.append(xr); self.y_buf.append(yr); self.z_buf.append(zr)
                xs = float(np.clip(np.mean(self.x_buf), WORKSPACE_X_MIN, WORKSPACE_X_MAX))
                ys = float(np.clip(np.mean(self.y_buf), WORKSPACE_Y_MIN, WORKSPACE_Y_MAX))
                zs = float(np.clip(np.mean(self.z_buf), WORKSPACE_Z_MIN, WORKSPACE_Z_MAX))

                pt = PointStamped()
                pt.header.stamp    = self.get_clock().now().to_msg()
                pt.header.frame_id = ROBOT_BASE_FRAME
                pt.point.x, pt.point.y, pt.point.z = xs, ys, zs
                self.target_pub.publish(pt)

                st = String()
                st.data = (f'DETECTED|{best_name}|conf={best_conf:.2f}|'
                           f'depth={z_m:.3f}m|pos=({xs:.3f},{ys:.3f},{zs:.3f})')
                self.status_pub.publish(st)
                self.detect_count += 1
                self.last_pt = (xs, ys, zs)

                if self.detect_count % 30 == 0:
                    self.get_logger().info(
                        f'[{self.detect_count}] x={xs:.3f} y={ys:.3f} z={zs:.3f} '
                        f'depth_raw={z_m:.3f}m'
                    )
            else:
                self._no_detect()
        else:
            self._no_detect()

        self._draw(bgr, depth, scale, best_box, best_conf, z_m, best_name, all_dets)

    # ----------------------------------------------------------
    def _to_bgr(self, f):
        try:
            d = np.frombuffer(f.get_data(), dtype=np.uint8)
            fmt = f.get_format()
            if fmt == OBFormat.MJPG:
                img = cv2.imdecode(d, cv2.IMREAD_COLOR)  # MJPG → BGR directly
                return img
            elif fmt == OBFormat.RGB:
                img = d.reshape((f.get_height(), f.get_width(), 3))
                return cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
            elif fmt == OBFormat.BGR:
                return d.reshape((f.get_height(), f.get_width(), 3))
            else:
                self.get_logger().warn(f'Unsupported color fmt: {fmt}')
                return None
        except Exception as e:
            self.get_logger().warn(f'Color convert: {e}')
            return None

    def _to_depth(self, f):
        try:
            scale = f.get_depth_scale()
            d     = np.frombuffer(f.get_data(), dtype=np.uint16)
            return d.reshape((f.get_height(), f.get_width())), scale
        except Exception as e:
            self.get_logger().warn(f'Depth convert: {e}')
            return None, None

    def _depth_at(self, depth, cx, cy, scale):
        h, w = depth.shape
        half = DEPTH_ROI_SIZE // 2
        roi  = depth[max(0,cy-half):min(h,cy+half+1), max(0,cx-half):min(w,cx+half+1)]
        valid = roi[roi > 0]
        if len(valid) == 0:
            return None
        # Orbbec reports raw depth in millimeters (scale typically 1.0).
        # Divide by 1000 to convert to meters, which is what the rest of
        # the pipeline expects.
        return float(np.median(valid)) * scale / 1000.0

    def _tf2_transform(self, xc, yc, zc):
        try:
            pt = PointStamped()
            pt.header.frame_id = CAMERA_FRAME
            pt.header.stamp    = self.get_clock().now().to_msg()
            pt.point.x, pt.point.y, pt.point.z = xc, yc, zc
            out = self.tf_buffer.transform(pt, ROBOT_BASE_FRAME,
                                           timeout=rclpy.duration.Duration(seconds=0.1))
            return True, out.point.x, out.point.y, out.point.z
        except Exception:
            return False, 0.0, 0.0, 0.0

    def _fallback_transform(self, xc, yc, zc):
        # TODO: measure actual camera mount offsets
        CAM_Z_OFFSET = 0.8
        return zc, -xc, -yc + CAM_Z_OFFSET

    def _no_detect(self):
        self.no_detect_count += 1
        if self.no_detect_count % 30 == 0:
            st = String(); st.data = f'NO_TARGET|searching:{"|".join(TARGET_CLASSES)}'
            self.status_pub.publish(st)

    def _draw(self, bgr, depth, scale, box, conf, z_m, name='', all_dets=None):
        ov = bgr.copy()

        # Draw every YOLO detection in blue so you can see what the model is seeing.
        # The best target (cup / wine glass) will be redrawn in green below.
        if all_dets:
            for det_name, det_conf, (x1, y1, x2, y2) in all_dets:
                x1,y1,x2,y2 = int(x1),int(y1),int(x2),int(y2)
                cv2.rectangle(ov, (x1,y1), (x2,y2), (255, 150, 0), 1)
                cv2.putText(ov, f'{det_name} {det_conf:.2f}', (x1, y1 - 4),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 150, 0), 1)

        if box is not None:
            x1,y1,x2,y2 = [int(v) for v in box]
            cx, cy = (x1+x2)//2, (y1+y2)//2
            cv2.rectangle(ov, (x1,y1), (x2,y2), (0,255,0), 3)
            lbl = f'TARGET {name} {conf:.2f}'
            cv2.putText(ov, lbl, (x1,y1-6), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0,255,0), 2)
            cv2.drawMarker(ov, (cx,cy), (0,0,255), cv2.MARKER_CROSS, 20, 2)
            if z_m:
                cv2.putText(ov, f'{z_m:.3f}m', (x1,y2+20),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0,255,255), 2)
        if self.last_pt:
            x,y,z = self.last_pt
            cv2.putText(ov, f'Robot ({x:.2f},{y:.2f},{z:.2f})m',
                        (10, ov.shape[0]-12), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0,255,255), 2)
        cv2.putText(ov, f'TWA Vision | det={self.detect_count}',
                    (10,22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255,255,0), 2)
        dv = cv2.applyColorMap(cv2.convertScaleAbs(depth, alpha=0.03), cv2.COLORMAP_JET)
        ov[10:130, ov.shape[1]-170:ov.shape[1]-10] = cv2.resize(dv, (160,120))

        # Publish annotated image to ROS topic
        try:
            msg = self.bridge.cv2_to_imgmsg(ov, encoding='bgr8')
            msg.header.stamp = self.get_clock().now().to_msg()
            self.image_pub.publish(msg)
        except Exception:
            pass

        # Live OpenCV window (press q to close — node keeps running)
        if SHOW_CV_WINDOW:
            try:
                cv2.imshow('TWA Vision (q=close window)', ov)
                if cv2.waitKey(1) & 0xFF == ord('q'):
                    cv2.destroyAllWindows()
            except Exception as e:
                self.get_logger().warn(f'cv2.imshow failed: {e}')

    def _check_cuda(self):
        try:
            import torch; return torch.cuda.is_available()
        except ImportError:
            return False

    def destroy_node(self):
        if hasattr(self, 'pipeline'):
            self.pipeline.stop()
        cv2.destroyAllWindows()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    try:
        rclpy.spin(VisionNode())
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()
