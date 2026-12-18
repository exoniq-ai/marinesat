"""Cached offline synthetic catalog art. Never a manufacturer/CAD claim."""
from functools import lru_cache
from pathlib import Path
from PySide6.QtCore import Qt,QSize
from PySide6.QtGui import QPixmap,QPainter,QColor,QFont

ASSETS=Path(__file__).with_name('assets')/'components'
MOTORS={'generic.motor.'+name:'motor_'+name+'.png' for name in
        ('baseline','higher_k','lower_inertia','low_resistance','high_inductance','high_damping')}
CATEGORY_FILES={'MOTOR':'motor_baseline.png','GEARBOX':'gearbox.png','ENCODER':'encoder.png',
    'IMU':'imu.png','CURRENT SENSOR':'current_sensor.png','MOUNT':'mount.png',
    'ANTENNA':'antenna.png','PAYLOAD':'antenna.png','CONTROLLER':'controller.png',
    'DATA LOGGER':'logger.png','DRIVE':'controller.png','VESSEL':'vessel.png'}

def image_path(definition):
    return ASSETS/MOTORS.get(definition.id,CATEGORY_FILES.get(definition.category,'fallback.png'))

@lru_cache(maxsize=128)
def load_preview(path,width=240,height=140):
    """Bad/missing paths give a visible honest fallback, not a broken pixmap."""
    source=QPixmap(str(path)) if Path(path).is_file() else QPixmap()
    image=QPixmap(width,height);image.fill(QColor('#d5dce0'))
    painter=QPainter(image)
    if not source.isNull():
        fitted=source.scaled(QSize(width,height),Qt.AspectRatioMode.KeepAspectRatio,Qt.TransformationMode.SmoothTransformation)
        painter.drawPixmap((width-fitted.width())//2,(height-fitted.height())//2,fitted)
    else:
        painter.setPen(QColor('#314b5b'));painter.setFont(QFont('Segoe UI',10))
        painter.drawText(image.rect(),Qt.AlignmentFlag.AlignCenter,'Preview unavailable\nGeneric component')
    painter.end();return image

def preview(definition,width=240,height=140):return load_preview(str(image_path(definition)),width,height)

def short_name(definition):return definition.name.replace('GENERIC / SYNTHETIC — ','').replace('USER-DEFINED — ','')

def key_values(definition):
    values={p.key:p for p in definition.parameter_set.parameters}
    preferred={'MOTOR':['voltage_limit','Kt','R'],'GEARBOX':['ratio'],
        'ENCODER':['counts_per_revolution','noise_std_rad'],'IMU':['gyro_noise_std','accelerometer_noise_std'],
        'CURRENT SENSOR':['range_A','noise_std_A']}.get(definition.category,[])
    return ' · '.join(f'{values[k].value:g} {values[k].unit}' for k in preferred if k in values)

def catalog_with_visual_candidates(assembly):
    """Additional offline candidates only; installed/baseline definitions untouched."""
    from marine_sat_sim.components.catalog import definition,MOTOR
    from marine_sat_sim.components.models import Category,ComponentCatalog
    definitions=dict(assembly.definitions)
    for suffix,name,change,color in [('low_resistance','Motor lower resistance',{'R':1.5},'#4e6a7d'),
            ('high_inductance','Motor higher inductance',{'L':.06},'#677584'),
            ('high_damping','Motor higher damping',{'B':.004},'#54798f')]:
        d=definition(Category.MOTOR,suffix,name,MOTOR,change,'motor',color)
        definitions.setdefault(d.id,d)
    return ComponentCatalog(definitions=definitions)


# ---------------------------------------------------------------- real-world products
REAL_TYPE_FILES = {**CATEGORY_FILES, 'WIND SENSOR': 'fallback.png', 'INCLINOMETER': 'imu.png'}


def is_real(definition):
    """REAL-WORLD VERIFIED means the definition itself is manufacturer-specified. An operator-edited copy keeps the
    'real-world' tag (catalog service, core) but is USER PROVIDED and must not wear the real badge (A4-01)."""
    return definition.provenance.origin == 'MANUFACTURER SPECIFIED' and 'real-world' in getattr(definition, 'tags', [])


def is_edited_real(definition):
    """Operator-edited copy of a real product: USER PROVIDED provenance with the inherited real-world tags."""
    return definition.provenance.origin == 'USER PROVIDED' and 'real-world' in getattr(definition, 'tags', [])


def datasheet_envelope(definition):
    """True when the envelope comes from the manufacturer datasheet (real or edited-real definition), else synthetic."""
    return definition.envelope_m is not None and (is_real(definition) or is_edited_real(definition))


def visual_label(definition):
    """Honest geometry wording: real products are REPRESENTATIVE (proportions from the datasheet envelope when drawn to it);
    synthetic fixtures and user variants of them are GENERIC VISUAL. Never manufacturer CAD."""
    if is_real(definition) or is_edited_real(definition):
        drawn = getattr(definition.visual, 'display_size_m', None) is not None or 'proportions from the official envelope' in (definition.visual.source or '')
        return 'REPRESENTATIVE VISUAL (proportions from datasheet envelope)' if drawn else 'REPRESENTATIVE VISUAL (generic housing; envelope not drawn)'
    return 'GENERIC VISUAL'


def parameter_status(parameter):
    """(DERIVED) / (MODEL SETTING) / (datasheet) / (user) / (synthetic) label of one physics-active parameter, from its provenance."""
    source = parameter.provenance.source or ''
    if 'MODEL SETTING' in source: return 'MODEL SETTING'
    if parameter.provenance.origin == 'IDENTIFIED' or source.startswith('DERIVED'): return 'DERIVED'
    if parameter.provenance.origin == 'MANUFACTURER SPECIFIED': return 'datasheet'
    if parameter.provenance.origin == 'USER PROVIDED': return 'user'
    return 'synthetic'


REAL_LIBRARY_ERROR = None    # reason the real-product library could not be loaded (shown in the catalog), None when it loaded


def real_library_error():
    return REAL_LIBRARY_ERROR


def catalog_with_real_products(assembly):
    """Visual synthetic candidates + category-A real products (model-bound, installable).
    Real products that cannot drive the executable model stay library records (reference cards)."""
    global REAL_LIBRARY_ERROR
    catalog = catalog_with_visual_candidates(assembly)
    try:
        for key, d in real_product_definitions().items():
            catalog.definitions.setdefault(key, d)
        REAL_LIBRARY_ERROR = None
    except Exception as exc:  # the synthetic catalog stays usable if the evidence files are unreadable; the catalog says so (A4-10)
        REAL_LIBRARY_ERROR = f'{type(exc).__name__}: {exc}'
    return catalog


@lru_cache(maxsize=1)
def real_product_definitions():
    from marine_sat_sim.application.component_extension import real_definitions
    return real_definitions()


@lru_cache(maxsize=1)
def real_product_records():
    """(records, eligibility) for every real product; static evidence files, computed once."""
    from marine_sat_sim.application.component_extension import real_records, eligibility
    records = real_records()
    return records, {key: eligibility(r) for key, r in records.items()}


def real_product_records_or_empty():
    """real_product_records() for the catalog: an unreadable evidence library gives ({}, {}) and records the reason
    (REAL_LIBRARY_ERROR) instead of taking the whole catalog refresh down (A4-10)."""
    global REAL_LIBRARY_ERROR
    try:
        return real_product_records()
    except Exception as exc:
        REAL_LIBRARY_ERROR = f'{type(exc).__name__}: {exc}'
        return {}, {}


@lru_cache(maxsize=256)
def _badged(path, width, height, title, subtitle, colour):
    image = QPixmap(load_preview(path, width, height))
    painter = QPainter(image)
    painter.fillRect(0, 0, width, 15, QColor(colour)); painter.setPen(QColor('#ffffff'))
    painter.setFont(QFont('Segoe UI', 7, QFont.Weight.Bold)); painter.drawText(4, 11, title)
    painter.fillRect(0, height-14, width, 14, QColor(20, 34, 44, 200)); painter.setPen(QColor('#e6eef2'))
    painter.setFont(QFont('Segoe UI', 7)); painter.drawText(4, height-4, subtitle)
    painter.end(); return image


def real_preview(definition, width=240, height=140):
    """Category art with an explicit REPRESENTATIVE PREVIEW banner (never a manufacturer photo)."""
    return _badged(str(image_path(definition)), width, height, 'REAL PRODUCT · MODEL-BOUND', 'REPRESENTATIVE PREVIEW · not OEM', '#2f7d4f')


def record_preview(record, width=240, height=140):
    path = ASSETS/REAL_TYPE_FILES.get(record.component_type, 'fallback.png')
    return _badged(str(path), width, height, 'REAL PRODUCT · REFERENCE', 'REPRESENTATIVE PREVIEW · not OEM', '#7a5a1f')
