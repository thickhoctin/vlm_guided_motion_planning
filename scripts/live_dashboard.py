import sys

from PySide6.QtCore import Qt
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

def make_panel(title: str, content: QWidget) ->QGroupBox:
    """Create a titled panel"""
    panel = QGroupBox(title)
    layout = QVBoxLayout(panel)
    layout.addWidget(content)
    return panel

class DashboardWindow(QMainWindow):
    def __init__(self):
        super().__init__()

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
        self.map_label = QLabel("BEV environment view\nNot connected")
        self.map_label.setAlignment(Qt.AlignmentFlag.AlignCenter)

        horizontal.addWidget(make_panel("Environment — Bird's-eye View", self.map_label))

        # Right: 3 indipendently resiable panels
        right = QSplitter(Qt.Orientation.Vertical)
        right.setChildrenCollapsible(False)

        self.camera_label = QLabel("Front camera not connected")
        self.camera_label.setAlignment(Qt.AlignmentFlag.AlignCenter)
        right.addWidget(make_panel("Front RGB Camera", self.camera_label))

        # Qwen raw response panel
        self.qwen_output = QPlainTextEdit()
        self.qwen_output.setReadOnly(True)
        right.addWidget(make_panel("Qwen — Full Raw Response", self.qwen_output))

        # TF
        self.tf_label = QLabel("TransFuser not connected")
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

def  main():
    app = QApplication(sys.argv)
    window = DashboardWindow()
    window.show()
    sys.exit(app.exec())

if __name__ == "__main__":
    main()
