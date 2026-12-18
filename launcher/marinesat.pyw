"""Console-free development entry point; no scientific or GUI implementation here."""
from __future__ import annotations

import ctypes
from ctypes import wintypes
import faulthandler
import hashlib
import logging
from logging.handlers import RotatingFileHandler
import os
from pathlib import Path
import sys
import traceback

ROOT = Path(__file__).absolute().parent.parent


def notify(message, error=False):
    ctypes.windll.user32.MessageBoxW(None, message, 'MarineSat Engineering Simulator', 0x10 if error else 0x40)


def main():
    # The OS releases this handle even after a crash: no stale PID/lock files.
    kernel = ctypes.WinDLL('kernel32', use_last_error=True)
    kernel.CreateMutexW.argtypes = (ctypes.c_void_p, wintypes.BOOL, wintypes.LPCWSTR)
    kernel.CreateMutexW.restype = wintypes.HANDLE
    kernel.CloseHandle.argtypes = (wintypes.HANDLE,)
    identity = hashlib.sha256(str(ROOT).casefold().encode('utf-8')).hexdigest()[:24]
    handle = kernel.CreateMutexW(None, False, 'Local\\MarineSat-' + identity)
    if not handle:
        notify('MarineSat başlangıç kilidi oluşturulamadı.', True)
        return 1
    if ctypes.get_last_error() == 183:
        kernel.CloseHandle(handle)
        notify('MarineSat zaten açık. Görev çubuğundaki MarineSat penceresine geçin.')
        return 0
    stream = None
    try:
        os.chdir(ROOT)
        log_dir = ROOT / 'launcher' / 'logs'
        log_dir.mkdir(exist_ok=True)
        # Bounded startup history plus current-session native/Python diagnostics.
        logger = logging.getLogger('marinesat.launcher')
        logger.setLevel(logging.INFO)
        handler = RotatingFileHandler(log_dir / 'startup.log', maxBytes=1_000_000, backupCount=2, encoding='utf-8')
        handler.setFormatter(logging.Formatter('%(asctime)s %(levelname)s %(message)s'))
        logger.addHandler(handler)
        stream = (log_dir / 'session.log').open('w', encoding='utf-8', buffering=1)
        sys.stdout = sys.stderr = stream
        faulthandler.enable(stream)
        logger.info('START pid=%s interpreter=%s root=%s', os.getpid(), sys.executable, ROOT)
        expected = ROOT / '.venv' / 'Scripts'
        if Path(sys.executable).absolute().parent != expected:
            raise RuntimeError('Projenin .venv Python ortamı gerekli. launcher/install.ps1 dosyasını çalıştırın.')
        from PySide6.QtCore import qInstallMessageHandler
        from PySide6.QtGui import QIcon
        from PySide6.QtWidgets import QApplication
        from marine_sat_sim.gui.main import main as application_main
        qInstallMessageHandler(lambda kind, context, message: print(f'Qt {kind}: {message}', file=stream))
        app = QApplication.instance() or QApplication(sys.argv[:1])
        app.setWindowIcon(QIcon(str(ROOT / 'launcher' / 'MarineSat.ico')))
        def exception_hook(kind, value, tb):
            logger.error('Unhandled exception', exc_info=(kind, value, tb))
            traceback.print_exception(kind, value, tb, file=stream)
            notify('MarineSat hata kaydı: ' + str(log_dir / 'startup.log'), True)
        sys.excepthook = exception_hook
        result = application_main()
        logger.info('EXIT code=%s', result)
        return result
    except Exception:
        detail = traceback.format_exc()
        if stream:
            print(detail, file=stream)
            logger.error('STARTUP FAILED\n%s', detail)
        notify('MarineSat açılamadı.\n\nBaşlangıç ortamı veya gerekli bir kaynak yüklenemedi.'
               '\nProje ortamını ve dosya erişimini kontrol edip yeniden deneyin.'
               '\n\nTeknik ayrıntılar: ' + str(ROOT / 'launcher' / 'logs'), True)
        return 1
    finally:
        kernel.CloseHandle(handle)
        # Python/Qt shutdown can still write stderr; leave stream alive until exit.


if __name__ == '__main__':
    import multiprocessing
    multiprocessing.freeze_support()
    raise SystemExit(main())
