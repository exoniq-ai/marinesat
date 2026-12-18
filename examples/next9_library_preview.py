"""Offscreen Qt layout evidence. Not a native end-user/Unreal acceptance test."""
import os
os.environ['QT_QPA_PLATFORM']='offscreen'
import sys
from pathlib import Path
from PySide6.QtWidgets import QApplication,QWidget
from PySide6.QtGui import QFontDatabase,QFont
from marine_sat_sim.application.project import new_project
from marine_sat_sim.gui.parametric import ParametricDialog


def main():
    folder=Path(sys.argv[1]);folder.mkdir(parents=True,exist_ok=False)
    app=QApplication([]);host=QWidget();host.project=new_project();host.project.duration_s=.04
    QFontDatabase.addApplicationFont('C:/Windows/Fonts/segoeui.ttf');app.setFont(QFont('Segoe UI',10))
    from marine_sat_sim.gui.theme import THEME
    host.setStyleSheet(THEME)
    dialog=ParametricDialog(host);dialog.show();app.processEvents()
    for name,role,category,candidate in [
        ('motor','az_motor','MOTOR','generic.motor.higher_k'),
        ('gearbox','az_gearbox','GEARBOX','generic.gearbox.12'),
        ('imu','imu','IMU','generic.imu.lower_noise')]:
        library=dialog.library;library.role=role;library.category=category
        library.selected_id=candidate;library.populate();library.install_selected();app.processEvents()
        assert dialog.grab().save(str(folder/(name+'.png')))
    library.category='MOTOR';library.selected_id='manufacturer.maxon.148867';library.populate()
    library.inspector.setCurrentIndex(1);app.processEvents()
    assert dialog.grab().save(str(folder/'manufacturer_reference.png'))
    dialog.close();host.close()


if __name__=='__main__':main()
