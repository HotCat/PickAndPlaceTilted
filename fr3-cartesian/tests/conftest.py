"""Keep offline tests away from running workbench sessions and production files."""
import pytest


@pytest.fixture(autouse=True)
def isolated_workbench_storage(tmp_path, monkeypatch):
    # MainWindow creates a local bridge even for a simulator. Its descriptor
    # must never overwrite a real Studio's live bridge while tests run.
    for variable, leaf in (('XDG_DATA_HOME','data'),('XDG_CONFIG_HOME','config'),('XDG_STATE_HOME','state')):
        location=tmp_path/leaf
        location.mkdir(exist_ok=True)
        monkeypatch.setenv(variable,str(location))
    yield
    # close() hides a Qt window; it does not destroy its event filter, child
    # widgets or signal references. Hundreds of retained test windows otherwise
    # process later language/layout events and stall the simulated jog watchdog.
    # Tests close their sessions in finally blocks; destroy those UI objects
    # here before the next test (all belong to this offline pytest process).
    from PySide6.QtCore import QCoreApplication, QEvent
    from PySide6.QtWidgets import QApplication
    app = QApplication.instance()
    if app is not None:
        for widget in app.topLevelWidgets():
            widget.deleteLater()
        QCoreApplication.sendPostedEvents(None, QEvent.DeferredDelete)
