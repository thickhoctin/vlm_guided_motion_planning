import sys
import argparse
from pathlib import Path
import time
import json
import math

import pyqtgraph as pg

from PySide6.QtCore import Qt, QTimer
from scripts.dashboard_stream import (
    read_lidar_snapshot,
    read_rgb_snapshot,
)
from scripts.dashboard_lidar import (
    decode_semantic_lidar,
    to_bev_coordinates,
)
from PySide6.QtWidgets import(
    QApplication,
    QGroupBox,
    QLabel,
    QMainWindow,
    QPlainTextEdit,
    QSplitter,
    QVBoxLayout,
    QWidget,
)
SEMANTIC_COLORS = {
    1: "#2563EB",    # Road
    2: "#A855F7",    # Sidewalk
    3: "#64748B",    # Building
    9: "#22C55E",    # Vegetation
    12: "#EF4444",   # Pedestrian
    14: "#F59E0B",   # Car
    15: "#F59E0B",   # Truck
    16: "#F59E0B",   # Bus
    24: "#22D3EE",   # Road markings
}
from PySide6.QtGui import QImage, QPixmap
from scripts.dashboard_tf import tf_prediction_to_bev


def make_panel(title: str, content: QWidget) ->QGroupBox:
    """Create a titled panel"""
    panel = QGroupBox(title)
    layout = QVBoxLayout(panel)
    layout.addWidget(content)
    return panel


class CameraPreviewLabel(QLabel):
    """Display a camera image without stretching its aspect ratio."""

    def __init__(self):
        super().__init__("Waiting for RGB camera")
        self.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.setMinimumSize(1, 1)
        self._image = None

    def set_image(self, image: QImage) -> None:
        self._image = image
        self._rescale()

    def resizeEvent(self, event) -> None:
        super().resizeEvent(event)
        self._rescale()

    def _rescale(self) -> None:
        if self._image is None:
            return

        pixmap = QPixmap.fromImage(self._image)
        scaled = pixmap.scaled(
            self.size(),
            Qt.AspectRatioMode.KeepAspectRatio,
            Qt.TransformationMode.SmoothTransformation,
        )
        self.setPixmap(scaled)


class DashboardWindow(QMainWindow):
    def __init__(self, run_dir: Path | None = None):
        super().__init__()
        self.lidar_path = (
            run_dir / "latest_lidar.bin"
            if run_dir is not None else None
        )
        self.last_lidar_frame = -1
        self.last_lidar_wall_time = None

        self.rgb_path = (
            run_dir / "latest_rgb.bin"
            if run_dir is not None
            else None
        )

        self.last_rgb_frame = -1
        self.last_rgb_mtime_ns = -1
        self.last_rgb_wall_time = None

        self.tf_path = (
            run_dir / "latest_prediction.json"
            if run_dir is not None
            else None
        )

        self.current_lidar = None
        self.tf_prediction = None
        self.tf_mtime_ns = None
        self.last_tf_plot_key = None
        self.tf_point_count = 0
        self.tf_max_age_s = 3.0

        self.qwen_path = (
            run_dir / "latest_qwen.json"
            if run_dir is not None else None
        )

        self.qwen_mtime_ns = None
        self.qwen_prediction = None

        self.setWindowTitle("CARLA Autonomous Driving Dashboard")
        self.resize(1200, 720)
        self.setMinimumSize(800, 400)

        # central widget
        central = QWidget()
        self.setCentralWidget(central)

        root_layout = QVBoxLayout(central)

        # Main horizontal division: large map + right panel
        horizontal =  QSplitter(Qt.Orientation.Horizontal)
        horizontal.setChildrenCollapsible(False)
        root_layout.addWidget(horizontal)

        # Left: bird's-eye Sensor visualization
        # self.map_label = QLabel("BEV environment view\nNot connected")
        # self.map_label.setAlignment(Qt.AlignmentFlag.AlignCenter)

        # horizontal.addWidget(make_panel("Environment — Bird's-eye View", self.map_label))
        bev_container = QWidget()
        bev_layout = QVBoxLayout(bev_container)
        # 2 dimentional plotting widget
        self.bev_plot = pg.PlotWidget()
        self.bev_plot.setBackground("#080D19")
        # Configure the axes.
        self.bev_plot.setLabel("bottom", "Right", units="m")
        self.bev_plot.setLabel("left", "Forward", units="m")
        # self.bev_plot.showGrid(
        #     x=True,
        #     y=True,
        #     alpha=0.2,
        # )
        self.bev_plot.setAspectLocked(True)
        # Initial visible area around the ego.
        self.bev_plot.setXRange(-40, 40, padding=0)
        self.bev_plot.setYRange(-60, 60, padding=0)
        # Make brush for each category
        self.tag_brushes = {}
        # default brush
        self.tag_brushes = {
            tag: pg.mkBrush(color)
            for tag, color in SEMANTIC_COLORS.items()
        }
        self.default_brushes = pg.mkBrush(103,232,249,210)
        
        self.lidar_points = pg.ScatterPlotItem(
            size=2,
            pen=None,
            brush=pg.mkBrush(103,232,249,210),
            pxMode=True,
        )
        self.bev_plot.addItem(self.lidar_points)
        # Create a line that receive the predicted coordinates
        self.tf_curve = self.bev_plot.plot(
            [],
            [],
            pen=pg.mkPen("#EF4444", width=3),
        )

        self.tf_curve.setZValue(10)
        # Draw a stationary ego outline in metres.
        # Width = 1.9m, length = 4.5m.
        self.bev_plot.plot(
            [-0.95, 0.95, 0.95, -0.95, -0.95],
            [-2.25, -2.25, 2.25, 2.25, -2.25],
            pen=pg.mkPen("#60A5FA", width=2),
        )

        # Arrow showing the forward direction.
        self.bev_plot.plot(
            [0.0, 0.0],
            [2.25, 4.0],
            pen=pg.mkPen("#93C5FD", width=2),
        )

        # Label near the ego vehicle.
        ego_label = pg.TextItem(
            "EGO",
            color="#93C5FD",
        )
        ego_label.setPos(2.0, 0.0)
        self.bev_plot.addItem(ego_label)

        # Display frame information beneath the plot.
        self.bev_status = QLabel("Waiting for LiDAR data")
        self.bev_status.setMinimumHeight(24)

        bev_layout.addWidget(self.bev_plot, stretch=1)
        bev_layout.addWidget(self.bev_status)

        horizontal.addWidget(
            make_panel("Environment — Bird's-eye View", bev_container)
        )

        # Right: 3 indipendently resiable panels
        right = QSplitter(Qt.Orientation.Vertical)
        right.setChildrenCollapsible(False)

        # self.camera_label = QLabel("Front camera not connected")
        # self.camera_label.setAlignment(Qt.AlignmentFlag.AlignCenter)
        # right.addWidget(make_panel("Front RGB Camera", self.camera_label))
        self.camera_label = CameraPreviewLabel()

        self.camera_status = QLabel("RGB not connected")

        camera_container = QWidget()
        camera_layout = QVBoxLayout(camera_container)

        camera_layout.addWidget(self.camera_label, stretch=1)
        camera_layout.addWidget(self.camera_status)

        right.addWidget(
            make_panel("Front RGB Camera", camera_container)
        )

        # Qwen raw response panel
        self.qwen_output = QPlainTextEdit()
        self.qwen_output.setReadOnly(True)
        right.addWidget(make_panel("Qwen — Full Raw Response", self.qwen_output))

        # TF
        self.tf_label = QLabel("TransFuser not connected")
        self.tf_label.setAlignment(
            Qt.AlignmentFlag.AlignLeft
            | Qt.AlignmentFlag.AlignTop
        )
        self.tf_label.setWordWrap(True)
        self.tf_label.setMargin(10)
        self.tf_label.setAlignment(Qt.AlignmentFlag.AlignCenter)
        right.addWidget(make_panel("TransFuser — Trajectory", self.tf_label))

        horizontal.addWidget(right)

        # Initial size ratios
        horizontal.setStretchFactor(0,2)
        horizontal.setStretchFactor(1,1)
        horizontal.setSizes([800, 400])
        right.setSizes([240, 240, 240])
        self.setStyleSheet("""
            QMainWindow, QWidget {
                background-color: #101827;
                color: #E2E8F0;
            }

            QGroupBox {
                background-color: #1E293B;
                border: 1px solid #334155;
                border-radius: 8px;
                margin-top: 12px;
                padding: 8px;
                font-weight: bold;
            }

            QGroupBox::title {
                subcontrol-origin: margin;
                left: 12px;
                padding: 0 5px;
            }

            QLabel {
                background-color: #0F172A;
                border-radius: 5px;
                font-weight: normal;
            }

            QPlainTextEdit {
                background-color: #0F172A;
                color: #E2E8F0;
                border: none;
                font-family: monospace;
            }

            QSplitter::handle {
                background-color: #334155;
            }
        """)
        self.lidar_timer = QTimer(self)
        self.lidar_timer.timeout.connect(self.refresh_lidar)
        self.lidar_timer.timeout.connect(self.refresh_camera)
        self.lidar_timer.timeout.connect(self.refresh_tf)
        self.lidar_timer.start(33)

        self.qwen_timer = QTimer(self)
        self.qwen_timer.timeout.connect(self.refresh_qwen)
        self.qwen_timer.start(250)

    def refresh_lidar(self)->None:
        if self.lidar_path is None:
            self.bev_status.setText("No run directory selected")
            return
        try:
            snapshot = read_lidar_snapshot(self.lidar_path)
        except FileNotFoundError:
            self.bev_status.setText("Waiting for first LiDAR snapshot")
            return
        except (OSError, ValueError) as exc:
            self.bev_status.setText(f"LiDAR read error: {exc}")
            return

        frame_id = snapshot["frame_id"]
        # Unchange frame no need to redraw
        if frame_id == self.last_lidar_frame:
            if(self.last_lidar_wall_time is not None
               and time.monotonic() - self.last_lidar_wall_time > 2.0):
                self.bev_status.setText(f"Frame {frame_id} | source paused or stale")
            return
        try:
            # Decode binary point records.
            points = decode_semantic_lidar(snapshot["raw_data"])
            # Convert from LiDAR sensor coordinates to BEV axes.
            right_m, forward_m = to_bev_coordinates(points)
            tags= points["semantic_tag"]
            brushes = [
                self.tag_brushes.get(int(tag), self.default_brushes)
                for tag in tags
            ]
            # Update the graphical point cloud.
            self.lidar_points.setData(
                x=right_m,
                y=forward_m,
                brush=brushes,
            )
        except (TypeError, ValueError) as exc:
            self.bev_status.setText(f"Invalid LiDAR points: {exc}")
            return
        self.current_lidar = snapshot
        self.last_lidar_frame = frame_id
        self.last_lidar_wall_time = time.monotonic()

        self.bev_status.setText(
            f"Frame {frame_id} | "
            f"{len(points)} points | "
            f"Sim {snapshot['timestamp_s']:.2f}s"
        )
    
    def refresh_camera(self) -> None:
        if self.rgb_path is None:
            return

        try:
            mtime_ns = self.rgb_path.stat().st_mtime_ns

        except FileNotFoundError:
            self.camera_status.setText("Waiting for RGB stream")
            return

        except OSError as exc:
            self.camera_status.setText(f"RGB stat error: {exc}")
            return

        # No new file: keep the current image.
        if mtime_ns == self.last_rgb_mtime_ns:
            if (
                self.last_rgb_wall_time is not None
                and time.monotonic() - self.last_rgb_wall_time > 2.0
            ):
                self.camera_status.setText(
                    f"Frame {self.last_rgb_frame} | paused/stale"
                )
            return

        try:
            snapshot = read_rgb_snapshot(self.rgb_path)

            if snapshot["frame_id"] <= self.last_rgb_frame:
                return

            width = snapshot["width"]
            height = snapshot["height"]

            # CARLA BGRA on little-endian WSL2 matches
            # QImage's ARGB32 memory representation.
            image = QImage(
                snapshot["bgra"],
                width,
                height,
                width * 4,
                QImage.Format.Format_ARGB32,
            ).copy()

            if image.isNull():
                raise ValueError("QImage construction failed")

        except (OSError, ValueError, TypeError) as exc:
            self.camera_status.setText(f"RGB error: {exc}")
            return

        self.camera_label.set_image(image)

        self.last_rgb_frame = snapshot["frame_id"]
        self.last_rgb_mtime_ns = mtime_ns
        self.last_rgb_wall_time = time.monotonic()

        self.camera_status.setText(
            f"Frame {snapshot['frame_id']} | "
            f"{width}x{height} | "
            f"Sim {snapshot['timestamp_s']:.2f}s"
        )
    
    def refresh_tf(self) -> None:
        """Draw the latest valid TF proposal in the current LiDAR frame."""

        if self.tf_path is None:
            self.tf_label.setText("No run directory selected")
            return

        if self.current_lidar is None:
            self.tf_label.setText("Waiting for LiDAR pose")
            return

        try:
            modified_ns = self.tf_path.stat().st_mtime_ns

            # Load the JSON only when the prediction file changes.
            if modified_ns != self.tf_mtime_ns:
                prediction = json.loads(
                    self.tf_path.read_text(encoding="utf-8")
                )

                if not isinstance(prediction, dict):
                    raise ValueError("Prediction must be a JSON object")

                self.tf_prediction = prediction
                self.tf_mtime_ns = modified_ns

        except FileNotFoundError:
            self.tf_curve.setData([], [])
            self.tf_label.setText(
                "Waiting for TransFuser prediction\n"
                "Requires TF_SHADOW_LIVE=1"
            )
            return

        except (OSError, ValueError) as exc:
            self.tf_curve.setData([], [])
            self.tf_label.setText(f"TF read error: {exc}")
            return

        prediction = self.tf_prediction
        lidar = self.current_lidar

        if prediction is None:
            return

        try:
            # Both timestamps refer to CARLA simulation time.
            age_s = (
                float(lidar["timestamp_s"])
                - float(prediction["capture_sim_time_s"])
            )

            if not math.isfinite(age_s):
                raise ValueError("Non-finite prediction age")

            # The LiDAR snapshot is older than this TF prediction.
            if age_s < 0:
                self.tf_curve.setData([], [])
                self.last_tf_plot_key = None
                self.tf_label.setText(
                    "Waiting for LiDAR to catch up"
                )
                return

            if age_s > self.tf_max_age_s:
                self.tf_curve.setData([], [])
                self.last_tf_plot_key = None
                self.tf_label.setText(
                    f"TF prediction stale: {age_s:.2f} sim s\n"
                    "Trajectory hidden"
                )
                return

            # Reproject whenever LiDAR OR TF advances.
            plot_key = (
                lidar["frame_id"],
                self.tf_mtime_ns,
            )

            if plot_key != self.last_tf_plot_key:
                right_m, forward_m = tf_prediction_to_bev(
                    prediction,
                    lidar,
                    max_age_s=self.tf_max_age_s,
                )

                self.tf_curve.setData(
                    right_m,
                    forward_m,
                )

                self.tf_point_count = len(right_m)
                self.last_tf_plot_key = plot_key

            inference_ms = (
                float(prediction["inference_wall_s"]) * 1000
            )

            if not math.isfinite(inference_ms):
                raise ValueError("Non-finite inference time")

            source_paused = (
                self.last_lidar_wall_time is not None
                and time.monotonic() - self.last_lidar_wall_time > 2.0
            )

            status = "PAUSED / REPLAY" if source_paused else "LIVE"

            self.tf_label.setText(
                "TRANSFUSER — SHADOW ONLY\n"
                f"Status: {status}\n"
                f"TF source frame: {prediction['frame_id']}\n"
                f"LiDAR frame: {lidar['frame_id']}\n"
                f"Prediction age: {age_s:.2f} sim s\n"
                f"Inference: {inference_ms:.0f} ms\n"
                f"Future poses displayed: {self.tf_point_count}\n"
                f"Rig matched: "
                f"{prediction.get('model_sensor_rig_matched', False)}\n"
                f"Control applied: "
                f"{prediction.get('control_applied', False)}"
            )

        except (KeyError, TypeError, ValueError, IndexError) as exc:
            self.tf_curve.setData([], [])
            self.last_tf_plot_key = None
            self.tf_label.setText(f"Invalid TF prediction: {exc}")
    def refresh_qwen(self) -> None:
        # TODO 1: Check self.qwen_path exists
        if self.qwen_path is None:
            self.qwen_output.setPlainText("No run directory selected")
            return
        # TODO 2: Check file modification time
        try:
            modified_ns = self.qwen_path.stat().st_mtime_ns
            # Load JSON only if the file changed
            if modified_ns != self.qwen_mtime_ns:
                prediction = json.loads(
                    self.qwen_path.read_text(encoding="utf-8")
                )
                if not isinstance(prediction, dict):
                    raise ValueError("Prediction must be a JSON object")
                self.qwen_prediction = prediction
                self.qwen_mtime_ns = modified_ns
        except FileNotFoundError:
            self.qwen_output.setPlainText(
                "Waiting for Qwen prediction\n"
            )
            return
        except (OSError, ValueError) as exc:
            self.qwen_output.setPlainText(f"TF read error: {exc}")
            return
        prediction = self.qwen_prediction
        try:
            decision = prediction["decision"]
            age_s = time.time() - prediction["completed_wall_time_s"]
            generation_ms = float(prediction["generation_seconds"]) * 1000
            if not math.isfinite(generation_ms):
                raise ValueError("Non-finite inference time")
            if not math.isfinite(age_s):
                raise ValueError("Non-finite prediction age")
            self.qwen_output.setPlainText(
                f"Frame: {prediction['frame_id']}\n"
                f"Vehicle visible: {decision['vehicle_visible']}\n"
                f"Vehicle ahead: {decision['vehicle_ahead']}\n"
                f"Reason: {decision['reason']}\n"
                f"Tokens: {prediction['tokens']}\n"
                f"Generation time: {generation_ms}ms\n"
            )
        except (KeyError, TypeError, ValueError, IndexError) as exc:
            self.qwen_output.setPlainText(f"Invalid Qwen prediction: {exc}")    




def  main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--run-dir",
        type=Path,
        default=None,
        help="CARLA run directory containing latest_lidar.bin",
    )
    args = parser.parse_args()

    app = QApplication([sys.argv[0]])
    window = DashboardWindow(run_dir=args.run_dir)
    window.show()
    sys.exit(app.exec())

if __name__ == "__main__":
    main()
