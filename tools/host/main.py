"""MECH 368 two-probe desktop console."""
import sys
from PySide6.QtWidgets import QApplication
from ui.main_window import MainWindow


def main():
    app = QApplication(sys.argv)
    app.setApplicationName("MECH368")
    app.setStyle("Fusion")
    app.setStyleSheet("""
        QWidget { background: #111820; color: #e4edf5; font: 10pt 'Microsoft YaHei UI'; }
        QGroupBox, QTabWidget::pane { border: 1px solid #334453; border-radius: 5px; }
        QGroupBox { margin-top: 12px; padding-top: 9px; }
        QGroupBox::title { subcontrol-origin: margin; left: 9px; color: #7ce1d2; }
        QLineEdit,QSpinBox,QDoubleSpinBox,QComboBox,QAbstractItemView,QPlainTextEdit {
            background: #19232e; border: 1px solid #364654; border-radius: 4px;
            selection-background-color: #225e70; padding: 3px; }
        QPushButton,QToolButton,QTabBar::tab,QHeaderView::section {
            background: #21303e; padding: 5px 9px; border: 1px solid #364654; border-radius: 4px; }
        QPushButton:hover,QToolButton:hover { background: #2a4857; }
        QPushButton:pressed,QPushButton:checked,QTabBar::tab:selected { background: #14605e; }
        QWidget:disabled { color: #81909f; }
        QPushButton#emergency { background: #ab2336; color: white; font-weight: bold; padding: 7px 20px; }
        QPushButton#emergency:disabled { background: #522733; color: #ceadb4; }
        QLabel#brand { font-size: 15pt; font-weight: 700; color: #75e5ce; }
        QToolTip { color: white; background: #243847; border: 1px solid #51718a; }
        QSplitter::handle { background: #283846; }
    """)
    window = MainWindow()
    window.show()
    if "--simulate" in sys.argv:
        window.port.setCurrentText("SIM")
        window.connect_device()
    return app.exec()


if __name__ == "__main__":
    sys.exit(main())
