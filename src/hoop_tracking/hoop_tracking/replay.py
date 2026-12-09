from collections import Counter
import json
import math
from pathlib import Path
import subprocess
from time import monotonic, sleep

import cv2
from geometry_msgs.msg import TransformStamped
from hoop_interfaces.msg import HoopEstimate
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from tf2_ros import StaticTransformBroadcaster

from hoop_tracking.detector import RimTracker
from hoop_tracking.geometry import Camera, OPTICAL_ROTATION_XYZW
from hoop_tracking.panel import SIZE, render
from hoop_tracking.sources import bag_frames, clip_frames


class Replay(Node):
    def __init__(self):
        super().__init__("hoop_replay")
        self.root = Path(self.declare_parameter("root", ".").value)
        self.scene_id = self.declare_parameter("case", "all").value
        self.raw_root = self.declare_parameter("raw_root", "").value
        self.rate = self.declare_parameter("rate", 1.0).value
        self.headless = self.declare_parameter("headless", True).value
        self.output_video = self.declare_parameter("record", "").value
        if not math.isfinite(self.rate) or self.rate <= 0:
            raise ValueError("rate must be positive")

        self.assets = self.root / "assets"
        self.config = json.loads((self.assets / "scenes.json").read_text())
        poses = self.assets / "calibrated_poses.json"
        self.calibration_poses = json.loads(poses.read_text()) if poses.exists() else {}
        self.default_camera = Camera.load(self.root / "config" / "astra_pro_color_640x480.yaml")
        self.camera = self.default_camera
        self.estimates = self.create_publisher(HoopEstimate, "/hoop/estimate", 32)
        self.overlay = self.create_publisher(Image, "/hoop/replay_image", qos_profile_sensor_data)
        self.tf = StaticTransformBroadcaster(self)
        self._broadcast_optical_frame()

    def _broadcast_optical_frame(self):
        transform = TransformStamped()
        transform.header.stamp = self.get_clock().now().to_msg()
        transform.header.frame_id = "base_link"
        transform.child_frame_id = "camera_color_optical_frame"
        q = transform.transform.rotation
        q.x, q.y, q.z, q.w = OPTICAL_ROTATION_XYZW
        self.tf.sendTransform(transform)

    def _open_video(self):
        path = Path(self.output_video).expanduser()
        path.parent.mkdir(parents=True, exist_ok=True)
        if path.exists():
            raise FileExistsError(path)
        return subprocess.Popen(
            [
                "ffmpeg", "-hide_banner", "-loglevel", "error", "-n",
                "-f", "rawvideo", "-pixel_format", "bgr24", "-video_size", f"{SIZE[0]}x{SIZE[1]}",
                "-framerate", f"{self.config['fps'] * self.rate:.6g}", "-i", "pipe:0",
                "-an", "-c:v", "libx264", "-preset", "veryfast", "-threads", "4",
                "-crf", "19", "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(path),
            ],
            stdin=subprocess.PIPE,
        )

    def _frames(self, scene):
        if self.raw_root:
            if self.camera.size != (640, 480):
                raise ValueError(
                    "raw MCAP replay only supports the 640x480 Astra scene; "
                    "use case:=clipped or omit raw_root"
                )
            return bag_frames(
                Path(self.raw_root) / scene["bag"],
                self.config["image_topic"],
                self.config["fps"],
                scene["keep_rows"],
            )
        return clip_frames(self.assets, scene["id"])

    def _publish_estimate(self, sample, scene, observation):
        message = HoopEstimate()
        message.header.stamp.sec, message.header.stamp.nanosec = divmod(sample.stamp_ns, 1_000_000_000)
        message.header.frame_id = "base_link"
        message.scene = scene["id"]
        message.status = observation.status
        message.reason = observation.reason
        message.position.x, message.position.y, message.position.z = (
            (math.nan, math.nan, math.nan) if observation.center is None
            else tuple(float(value) for value in observation.center)
        )
        message.minor_axis_px = float(2 * observation.ellipse[3])
        message.edge_rmse_px = observation.rmse
        message.arc_sectors = observation.arc_sectors
        message.horizontal_range_m = observation.horizontal_range
        self.estimates.publish(message)
        return message.header.stamp

    def _draw(self, frame, sample, scene, observation, stamp, video):
        subscribed = self.overlay.get_subscription_count() > 0
        if self.headless and video is None and not subscribed:
            return True
        panel = render(frame, scene, sample, observation, self.camera)
        if video is not None:
            video.stdin.write(memoryview(panel))
        if subscribed:
            message = Image()
            message.header.stamp = stamp
            message.header.frame_id = "camera_color_optical_frame"
            message.height, message.width = panel.shape[:2]
            message.encoding = "bgr8"
            message.step = message.width * 3
            message.data = panel.tobytes()
            self.overlay.publish(message)
        if not self.headless:
            cv2.imshow("ROS 2 hoop replay", panel)
            return cv2.waitKey(1) & 0xFF not in (ord("q"), 27)
        return True

    def _scene(self, scene, video):
        camera_cfg = scene.get("camera_config")
        self.camera = (
            Camera.load(self.root / "config" / camera_cfg) if camera_cfg else self.default_camera
        )
        camera_height = scene.get("camera_height_m", self.config["camera_height_m"])
        tracker = RimTracker(
            self.camera, scene["seed_px"],
            self.config["rim_outer_diameter_m"] / 2,
            self.config["rim_center_height_m"] - camera_height,
            horizontal_distance=scene.get("tape_m"),
            calibrate_pose=scene.get("calibrate_pose", False),
            up_camera=self.calibration_poses.get(scene["id"]),
        )
        self.camera = tracker.camera
        statistics = Counter()
        last_state = None
        last_elapsed = None
        origin = monotonic()
        stream = self._frames(scene)
        try:
            for sample in stream:
                dt = (
                    1.0 / self.config["fps"]
                    if last_elapsed is None
                    else (sample.elapsed_ns - last_elapsed) / 1e9
                )
                last_elapsed = sample.elapsed_ns
                remaining = origin + sample.elapsed_ns / (self.rate * 1e9) - monotonic()
                while remaining > 0 and rclpy.ok():
                    sleep(min(remaining, 0.05))
                    remaining = origin + sample.elapsed_ns / (self.rate * 1e9) - monotonic()
                if not rclpy.ok():
                    return False
                calibrated, observation = tracker.update(sample.bgr, dt=dt)
                stamp = self._publish_estimate(sample, scene, observation)
                statistics[observation.status] += 1
                state = observation.status, observation.reason
                if state != last_state:
                    self.get_logger().info(
                        f"{scene['id']} {sample.elapsed_ns / 1e9:.2f}s {state[0]} {state[1]}"
                    )
                    last_state = state
                if not self._draw(calibrated, sample, scene, observation, stamp, video):
                    return False
            if not statistics:
                raise ValueError(f"No replay frames for {scene['id']}")
            self.get_logger().info(
                f"{scene['id']}: MEASURED={statistics['MEASURED']} INVALID={statistics['INVALID']}"
            )
            return True
        finally:
            stream.close()

    def run(self):
        scenes = [
            scene for scene in self.config["scenes"] if self.scene_id in ("all", scene["id"])
        ]
        if not scenes:
            raise ValueError("case must be all, near, far, or clipped")
        cv2.setNumThreads(1)
        video = self._open_video() if self.output_video else None
        try:
            # Allow local DDS discovery before the first preserved source timestamp.
            sleep(0.8)
            for scene in scenes:
                if not self._scene(scene, video):
                    break
        finally:
            if not self.headless:
                cv2.destroyAllWindows()
            if video is not None:
                video.stdin.close()
                if video.wait() != 0:
                    raise RuntimeError("FFmpeg did not finish writing the replay video")


def main():
    rclpy.init()
    node = None
    try:
        node = Replay()
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
