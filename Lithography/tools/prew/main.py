#!/usr/bin/env python3
"""PCB Reverse Engineering Workbench entry point:  python main.py [project_folder]"""
import sys
from pathlib import Path

from PySide6.QtGui import QImageReader
from PySide6.QtWidgets import QApplication

from prew.gui.main_window import MainWindow


def main(argv: list[str]) -> int:
    app = QApplication(argv)
    QImageReader.setAllocationLimit(0)   # Qt's default 256 MB cap rejects large stitched mosaics
    win = MainWindow()
    win.show()
    if len(argv) > 1:
        win.open_project(Path(argv[1]))
    return app.exec()


if __name__ == "__main__":
    sys.exit(main(sys.argv))
