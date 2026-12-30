#!/usr/bin/env python3
"""Check K3 ALIKED model loading and configure the current user's navigation models offline."""

import argparse
import json
import os
from pathlib import Path
import shlex
import subprocess
import tempfile

ALIKED = "aliked-np_fp16.func.onnx"
LAS2 = "las2_tensor/LAS2_M_288x384.fp16.onnx"
COSPLACE_CONFIG = """model_path: cosplace_resnet50_512.q.onnx
class: deploy.cosplace.CosPlaceRecognizer
default_params:
    num_threads: 1
    providers:
        - SpaceMITExecutionProvider
"""

def helper_script(prefix, runtime):
    """Return an isolated launcher so LAS2 and CosPlace keep their SDK runtime."""
    helper = prefix / "bin/vio_aliked_las2"
    if not helper.is_file() or not os.access(helper, os.X_OK):
        raise ValueError(f"Missing SDK executable: {helper}. Build the K3 SDK first.")
    directories = [prefix / "lib"]
    preload = ""
    if runtime:
        for name in ("libonnxruntime.so.1", "libspacemit_ep.so.2", "libspine_tcm.so.0"):
            if not (runtime / name).is_file():
                raise ValueError(f"Missing ALIKED runtime file: {runtime / name}")
        directories.insert(0, runtime)
        preload = f"{runtime}/libonnxruntime.so.1:{runtime}/libspacemit_ep.so.2"
    if any(":" in str(path) or any(c.isspace() for c in str(path)) for path in directories):
        raise ValueError("The SDK and runtime library paths cannot contain spaces or colons.")
    libraries = ":".join(map(str, directories))
    return (
        "#!/usr/bin/env bash\n"
        "# Keep the ALIKED runtime local to the feature extraction process.\n"
        "set -eu\n"
        f'export LD_LIBRARY_PATH={shlex.quote(libraries)}'
        '"${SPACEMIT_VSLAM_LIBRARY_PATH:+:$SPACEMIT_VSLAM_LIBRARY_PATH}"'
        '"${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"\n'
        f"export LD_PRELOAD={shlex.quote(preload)}\n"
        f'exec {shlex.quote(str(helper))} "$@"\n'
    )

def configure(prefix, models, runtime=None, replace=False):
    """Verify the helper's VLF2 startup handshake before replacing any configuration."""
    feature_dir = models / "aliked"
    manifest = {
        "executable": "run_aliked.sh",
        "aliked": ALIKED,
        "las2": "../" + LAS2,
    }
    outputs = {
        feature_dir / "run_aliked.sh": helper_script(prefix, runtime),
        models / "cosplace/cosplace.yaml": COSPLACE_CONFIG,
        feature_dir / "aliked_manifest.json": json.dumps(manifest, indent=4) + "\n",
    }
    for path, content in outputs.items():
        if path.is_symlink() or (path.exists() and not path.is_file()):
            raise ValueError(f"Expected a regular file at {path}. Move it aside first.")
        if path.exists() and path.read_text(encoding="utf-8") != content and not replace:
            raise ValueError(
                f"Existing configuration differs: {path}. Back it up or use --replace."
            )

    with tempfile.TemporaryDirectory(dir=models, prefix=".configure.") as folder:
        for path, content in outputs.items():
            temporary = Path(folder) / path.name
            temporary.write_text(content, encoding="utf-8")
            temporary.chmod(0o700 if path.suffix == ".sh" else 0o600)
        # EOF after session initialization checks operator support without any camera or ROS I/O.
        result = subprocess.run(
            [str(Path(folder) / "run_aliked.sh"), str(feature_dir / ALIKED), str(models / LAS2)],
            stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, timeout=90, check=False,
        )
        if result.returncode or result.stdout != b"VLF2":
            raise ValueError(
                "ALIKED initialization failed. Check DeformConv support and "
                "--aliked-lib-dir. Existing configurations have been preserved."
            )
        for path in outputs:
            (Path(folder) / path.name).replace(path)

def main():
    """Read the active SDK prefix, validate cached weights and write machine-local settings."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--prefix", type=Path,
                        default=os.environ.get("SPACEMIT_ROBOT_SDK_PREFIX") or os.getenv("PREFIX"),
                        help="Install prefix (default: SPACEMIT_ROBOT_SDK_PREFIX or PREFIX)")
    parser.add_argument("--aliked-lib-dir", type=Path,
                        help="Directory containing the compatible K3 ONNX Runtime, EP and TCM")
    parser.add_argument("--replace", action="store_true", help="Update existing configurations")
    args = parser.parse_args()
    if not args.prefix:
        parser.error("Source build/envsetup.sh or specify --prefix.")
    models = Path.home() / ".cache/models/vision"
    download = Path(__file__).with_name("download_navigation_models.sh")
    try:
        subprocess.run(["bash", str(download), "--verify-only"], check=True)
        runtime = args.aliked_lib_dir.expanduser().resolve() if args.aliked_lib_dir else None
        configure(args.prefix.expanduser().resolve(), models, runtime, args.replace)
    except (OSError, ValueError, subprocess.SubprocessError) as error:
        parser.exit(1, f"{error}\n")
    print(f"ALIKED initialized. Navigation configuration ready in {models}")

if __name__ == "__main__":
    main()
