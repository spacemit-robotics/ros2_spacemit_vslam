"""Test the offline model setup without a K3, camera or live ROS graph."""

import json
import os
from pathlib import Path
import subprocess

import pytest

import configure_navigation_models as setup

@pytest.fixture
def installation(tmp_path):
    """Create the files a K3 helper needs, using a protocol stub instead of inference."""
    prefix = tmp_path / "sdk"
    models = tmp_path / "models"
    for folder in (
        prefix / "bin", prefix / "lib", models / "cosplace", models / "aliked",
        models / "las2_tensor"
    ):
        folder.mkdir(parents=True)
    helper = prefix / "bin/vio_aliked_las2"
    helper.write_text(
        "#!/bin/sh\n"
        "# Check the input file names and report a completed VLF2 handshake.\n"
        'test -s "$1" && test -s "$2" && printf VLF2\n',
        encoding="utf-8",
    )
    helper.chmod(0o700)
    (models / "aliked" / setup.ALIKED).write_bytes(b"test")
    (models / setup.LAS2).write_bytes(b"test")
    return prefix, models

def test_model_configuration(installation):
    prefix, models = installation
    setup.configure(prefix, models)
    setup.configure(prefix, models)
    folder = models / "aliked"
    manifest = json.loads((folder / "aliked_manifest.json").read_text())
    assert manifest["las2"] == "../las2_tensor/LAS2_M_288x384.fp16.onnx"
    for name in ("executable", "aliked", "las2"):
        assert (folder / manifest[name]).is_file()
    assert os.access(folder / manifest["executable"], os.X_OK)
    assert "SpaceMITExecutionProvider" in (models / "cosplace/cosplace.yaml").read_text()

def test_configuration_preserves_local_changes(installation):
    prefix, models = installation
    config = models / "cosplace/cosplace.yaml"
    config.write_text("custom\n")
    with pytest.raises(ValueError, match="--replace"):
        setup.configure(prefix, models)
    assert config.read_text() == "custom\n"
    setup.configure(prefix, models, replace=True)
    assert config.read_text() == setup.COSPLACE_CONFIG

def test_runtime_handshake_required(installation):
    prefix, models = installation
    (prefix / "bin/vio_aliked_las2").write_text("#!/bin/sh\nexit 0\n")
    with pytest.raises(ValueError, match="DeformConv"):
        setup.configure(prefix, models)
    assert not (models / "aliked/aliked_manifest.json").exists()
    assert not (models / "cosplace/cosplace.yaml").exists()

def test_runtime_scoped_to_helper(installation, tmp_path):
    prefix, models = installation
    runtime = tmp_path / "ep"
    runtime.mkdir()
    with pytest.raises(ValueError, match="libonnxruntime"):
        setup.configure(prefix, models, runtime)
    for name in ("libonnxruntime.so.1", "libspacemit_ep.so.2", "libspine_tcm.so.0"):
        (runtime / name).touch()
    script = setup.helper_script(prefix, runtime)
    assert f"LD_PRELOAD={runtime}/libonnxruntime.so.1:{runtime}/libspacemit_ep.so.2" in script
    assert f"LD_LIBRARY_PATH={runtime}:{prefix}/lib" in script
    subprocess.run(["bash", "-n"], input=script, text=True, check=True)

def test_helper_uses_isolated_vslam_libraries(installation, monkeypatch):
    """Include K3 OpenCV during the offline probe without changing the parent environment."""
    prefix, models = installation
    monkeypatch.setenv("SPACEMIT_VSLAM_LIBRARY_PATH", "/vendor/opencv:/vendor/blas")
    monkeypatch.setenv("LD_LIBRARY_PATH", "/ros/lib")
    (prefix / "bin/vio_aliked_las2").write_text(
        "#!/bin/sh\n"
        "# Verify the runtime search order before reporting a successful handshake.\n"
        f'test "$LD_LIBRARY_PATH" = "{prefix}/lib:/vendor/opencv:/vendor/blas:/ros/lib" '
        "&& printf VLF2\n"
    )
    setup.configure(prefix, models)
    assert os.environ["LD_LIBRARY_PATH"] == "/ros/lib"

def test_verify_only_has_no_download_side_effects(tmp_path):
    script = Path(__file__).with_name("download_navigation_models.sh")
    result = subprocess.run(
        ["bash", str(script), "--verify-only"], env=dict(os.environ, HOME=str(tmp_path)),
        capture_output=True, text=True, check=False,
    )
    assert result.returncode != 0 and "Missing" in result.stderr
    assert not (tmp_path / ".cache").exists()
