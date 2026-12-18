"""Original 24 px vector pictograms, drawn from project-owned SVG paths."""
from PySide6.QtCore import QByteArray,Qt
from PySide6.QtGui import QPixmap,QPainter,QIcon
from PySide6.QtSvg import QSvgRenderer

PATHS={
    'mount':'M4 20 H20 M7 20 V15 H17 V20 M12 15 V4 M5 8 H19',
    'az_motor':'M12 3 A9 9 0 1 1 11.9 3 M2 12 H6 M18 12 H22 M8 16 V8 L12 13 L16 8 V16',
    'el_motor':'M12 3 A9 9 0 1 1 11.9 3 M2 12 H6 M18 12 H22 M8 16 V8 L12 13 L16 8 V16',
    'gearbox':'M3 6 H13 V16 H3 Z M11 10 H21 V20 H11 Z M7 10 V12 M17 14 V16',
    'imu':'M5 19 V5 M5 19 H20 M5 19 L15 9 M2 8 L5 5 L8 8 M17 16 L20 19 L17 22',
    'encoder':'M12 4 A8 8 0 1 1 11.9 4 M12 4 V8 M4 12 H8 M12 16 V20 M16 12 H20 M12 12 L17 7',
    'logger':'M5 2 H16 L20 6 V22 H5 Z M8 9 H17 M8 13 H17 M8 17 H15',
    'Environment':'M2 8 Q5 3 8 8 T14 8 T22 8 M2 15 Q5 10 8 15 T14 15 T22 15',
    'Hydrodynamics':'M3 19 V5 H21 M5 15 Q9 3 12 12 T21 9',
    'Vessel':'M2 13 H22 L18 20 H6 Z M7 13 V8 H16 V13 M11 8 V4',
    'Antenna':'M5 4 Q3 18 18 19 L5 4 M10 12 L18 4 M15 4 H20 V9 M10 18 V22 H17',
    'Drives':'M6 7 H18 V18 H6 Z M2 12 H6 M18 12 H22 M10 9 L8 16 L16 9 L14 16',
    'Control':'M3 18 V6 H8 V18 H15 V6 H21 V18',
    'Sensors':'M12 5 A7 7 0 1 1 5 12 M12 2 V7 M2 12 H7 M12 12 L19 5',
    'Satellite':'M9 9 H15 V15 H9 Z M2 4 L6 2 L10 8 L6 10 Z M14 16 L18 14 L22 20 L18 22 Z',
    'Output':'M3 3 H21 V21 H3 Z M6 15 L10 10 L14 14 L19 7',
}


def pixmap(category,size=24,kind=None):
    path=PATHS.get(kind,PATHS.get(category,PATHS['Output']))
    svg=f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 24 24"><path d="{path}" fill="none" stroke="#8cb7c9" stroke-width="1.5" stroke-linejoin="round" stroke-linecap="round"/></svg>'
    image=QPixmap(size,size);image.fill(Qt.GlobalColor.transparent)
    painter=QPainter(image);QSvgRenderer(QByteArray(svg.encode())).render(painter);painter.end();return image


def icon(category,kind=None):return QIcon(pixmap(category,kind=kind))
