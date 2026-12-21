"""One bounded application log alongside the existing launcher logs."""
import logging
from logging.handlers import RotatingFileHandler
from pathlib import Path
from marine_sat_sim.locations import workspace_root
import tempfile

LOG_DIR=workspace_root()/'launcher/logs'


def application_log():
    logger=logging.getLogger('marinesat.application')
    if not logger.handlers:
        try:
            LOG_DIR.mkdir(parents=True,exist_ok=True)
            handler=RotatingFileHandler(LOG_DIR/'application.log',maxBytes=1_000_000,backupCount=2,encoding='utf-8')
        except OSError:
            fallback=Path(tempfile.gettempdir())/'MarineSat'
            fallback.mkdir(parents=True,exist_ok=True)
            handler=RotatingFileHandler(fallback/'application.log',maxBytes=1_000_000,backupCount=2,encoding='utf-8')
        handler.setFormatter(logging.Formatter('%(asctime)s %(levelname)s %(message)s'))
        logger.addHandler(handler);logger.setLevel(logging.INFO);logger.propagate=False
    return logger


def log_path():
    return Path(application_log().handlers[0].baseFilename)


def explanation(error):
    """Keep tracebacks and large validation payloads out of the primary message."""
    from pydantic import ValidationError
    if isinstance(error,PermissionError):
        return 'The file or folder cannot be accessed.'+(f' ({Path(error.filename).name})' if error.filename else ''), 'Choose a writable folder or check whether another application has locked the file.'
    if isinstance(error,FileNotFoundError):
        return 'A required file or referenced resource is missing.', 'Restore the resource or choose another file. Your current project is retained.'
    if isinstance(error,ValidationError):
        first=(error.errors() or [{}])[0]
        where='.'.join(str(part) for part in first.get('loc',()))
        return (f"The supplied data does not match the required project/configuration format: {where+': ' if where else ''}"
                +str(first.get('msg','invalid')).removeprefix('Value error, '))[:350], 'Correct the input or open a valid saved project. Details are in the log.'
    if isinstance(error,OSError):
        return 'A file operation could not be completed.', 'Check the destination, available space and access permissions, then retry.'
    if isinstance(error,ValueError) and str(error).strip() and 'Traceback' not in str(error):
        return str(error).splitlines()[0][:350], 'Correct the input or finish the active operation, then retry.'
    return 'The operation encountered an unexpected error.', 'Use Reset after the worker stops, or retry the operation. Open the log for technical details.'


def report(window,context,error,action=None):
    logger=application_log()
    logger.error(context,exc_info=(type(error),error,error.__traceback__))
    reason,recovery=explanation(error)
    from PySide6.QtWidgets import QMessageBox
    from PySide6.QtCore import Qt
    box=QMessageBox(window);box.setAttribute(Qt.WidgetAttribute.WA_DeleteOnClose)
    box.setWindowTitle('MarineSat — '+context);box.setIcon(QMessageBox.Icon.Warning)
    box.setText('WHAT HAPPENED\n'+context)
    box.setInformativeText('WHY / CONTEXT\n'+reason+'\n\nWHAT CAN I DO\n'+(action or recovery))
    box.setDetailedText('Technical log: '+str(log_path()))
    # Non-blocking: workers, shutdown and other windows keep processing events.
    window.last_error_dialog=box
    box.open()
    window.message('ERROR',context+' — '+reason)
    return box
