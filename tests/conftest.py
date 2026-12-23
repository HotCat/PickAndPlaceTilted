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
