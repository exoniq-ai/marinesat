"""Shared native UI design tokens. Original MarineSat theme."""
try:
    from marine_sat_sim import __version__ as VERSION   # one declared package version for every GUI screen
except Exception:  # pragma: no cover - packaging without the attribute
    VERSION = 'UNKNOWN'
COLORS = dict(background='#111d2b', panel='#172637', elevated='#213749', border='#304354',
    text='#d8e3ed', secondary='#93aabc', accent='#65c4d4', warning='#efb46a',
    error='#ce7c82', success='#93bda8', selection='#2b4c64', grid='#203040')
SPACING = (4,8,12,16,24,32)
RADIUS = 4
FONT = 'Segoe UI'
FONT_SIZES = dict(body=12, small=11, heading=17, hero=38)
ICON_SIZE = 24
THEME='''
QWidget {background:#111d2b;color:#d8e3ed;font-family:"Segoe UI";font-size:12px;}
QMainWindow::separator {background:#304354;width:7px;height:7px;border:1px solid #1b2a36;}
QMainWindow::separator:hover {background:#4f8fb5;}
QSplitter::handle {background:#304354;}
QSplitter::handle:horizontal {width:7px;}
QSplitter::handle:vertical {height:7px;}
QSplitter::handle:hover {background:#4f8fb5;}
QMenuBar,QToolBar {background:#0b1b29;padding:2px;spacing:4px;border-bottom:1px solid #294355;}
QMenu {background:#203245;} QMenu::item:selected {background:#345a70;}
QPushButton {background:#243c50;border:1px solid #3b576c;border-radius:4px;padding:7px 12px;}
QPushButton:hover {background:#30536a;} QPushButton:disabled {color:#62788a;background:#182838;}
QLineEdit,QComboBox {background:#0f1a26;border:1px solid #344c62;border-radius:3px;padding:5px;}
QLineEdit:read-only {color:#92a9bb;background:#172534;}
QPushButton:focus,QToolButton:focus,QComboBox:focus,QLineEdit:focus,QDoubleSpinBox:focus,QSpinBox:focus {border:1px solid #9fd3ea;}
QPushButton#primaryAction:focus {border:1px solid #9fd3ea;}
QTabBar::tab {background:#122635;color:#93aabc;padding:6px 10px;border-bottom:2px solid #172637;}
QTabBar::tab:selected {background:#213749;color:#e9f3f9;border-bottom:2px solid #63b6d1;}
QDockWidget::title {background:#122c3d;padding:5px;color:#d5e5ef;font-weight:600;}
QPushButton#primaryAction {background:#0066bd;border:1px solid #26a6ff;color:white;}
QPushButton#primaryAction:disabled {background:#182838;border-color:#304354;color:#62788a;}
QLabel#metricCaption {font-size:10px;color:#93aabc;}
QLabel#metricValue {font-size:19px;font-weight:600;color:#e2eef5;}
QListWidget {background:#0d202d;outline:0;border:0;}
QListWidget::item:selected {background:#064f86;color:#edf8ff;}
QListWidget::item:hover {background:#193e56;}
QTreeWidget,QTableView,QPlainTextEdit {background:#121f2e;alternate-background-color:#182939;border:0;selection-background-color:#2b4c64;}
QHeaderView::section {background:#213649;color:#b8cfdd;border:1px solid #2b4357;padding:5px;}
QScrollBar:vertical {background:#152536;width:11px;} QScrollBar::handle:vertical {background:#3b5467;min-height:25px;}
QStatusBar {background:#172b3b;color:#a8c0d1;}
QLabel#hero {font-size:38px;font-weight:600;color:#e2eef5;}
QLabel#eyebrow {font-size:12px;font-weight:600;color:#8cb7c9;padding-bottom:12px;}
QLabel#welcomeCard {background:#172637;border:1px solid #304354;border-radius:6px;padding:18px;color:#a9c1d2;}
QLabel#scientificNote {font-size:11px;color:#cba66b;}
'''
