"""Archive the two Release CLIs and verify the frozen runtime inputs."""
import argparse
import gzip
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import tarfile
import tempfile

from run_pair import LIBRARY_SHA, SCENARIO_SHA

ARMS = ("CONTACT_POINT", "CENTER_RELATIVE")
SOLVER = "libacados_ocp_solver_terminal_landing.so"
COMMON = {
    "libacados.so": "3383083123db1dd746fd794dd42af4def299028866db5de62d41542280b8b4b0",
    "libhpipm.so": "dd5db38c0066b727e06eb3e1b43f7e34a4f995f865d2b40f86c8504557126bf1",
    "libblasfeo.so": "9c3e3365a6ae952069e1d17af46e5d35430657f17d18c4583d917170893e9426",
}


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def copy(source, target, expected=None):
    actual = digest(source)
    if expected is not None and actual != expected:
        raise ValueError(f"{source}: expected {expected}, got {actual}")
    target.parent.mkdir(parents=True, exist_ok=True)
    shutil.copy2(source, target)


def package(args, directory):
    wrapper = Path(__file__).resolve().parent
    repo = wrapper.parents[3]
    sources = set(wrapper.glob("*.*"))
    sources.update(repo / path for path in (
        "src/aruco_precision_landing_cpp/test/contact_window_offline/CMakeLists.txt",
        "src/aruco_precision_landing_cpp/test/contact_terminal_offline/CMakeLists.txt",
        "scripts/generate_terminal_center_relative_ablation_ocp.py",
        "scripts/generate_terminal_landing_ocp.py",
        "scripts/terminal_nmpc_requirements.lock",
        "src/aruco_precision_landing_cpp/config/terminal_nmpc_synthetic_development.json",
    ))
    for name, expected in COMMON.items():
        copy(args.acados / "lib" / name, directory / "common" / name, expected)
    for arm in ARMS:
        output = directory / arm
        original = args.generated / arm / "generated"
        build = args.build / arm
        copy(original / SOLVER, output / "lib" / SOLVER, LIBRARY_SHA[arm])
        copy(original / "manifest.json", output / "generated-manifest.json")
        copy(build / "contact_window_cli", output / "contact_window_cli.elf")
        dependencies = subprocess.check_output(["ninja", "-C", build, "-t", "deps"], text=True)
        sources.update(Path(line.strip()) for line in dependencies.splitlines()
                       if line.strip().startswith(str(repo) + "/"))
        launcher = output / "contact_window_cli"
        launcher.write_text('''#!/bin/sh
set -eu
here=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd -P)
unset LD_LIBRARY_PATH LD_PRELOAD LD_AUDIT
exec /lib64/ld-linux-x86-64.so.2 --inhibit-rpath '' \\
  --library-path "$here/lib:$here/../common" "$here/contact_window_cli.elf" "$@"
''')
        launcher.chmod(0o755)
    for name, expected in (
        ("contract_test.py", None),
        ("run_pair.py", "69bd09501c14ac95c09f76f461fbb29ba8a0d44af095940d75c1a9fd472ef223"),
        ("example_init.json", SCENARIO_SHA),
        ("example_expected.json", None),
        ("material_at_epoch.json", None),
    ):
        copy(wrapper / name, directory / name, expected)
    copy(wrapper / "RUNTIME_README.md", directory / "README.md")
    copy(repo / "scripts/terminal_nmpc_requirements.lock",
         directory / "terminal_nmpc_requirements.lock",
         "42a06528caf511cd8d2cdc12316c8bfb5529d501f809ebaa1ac8358a74dff508")
    payload = {str(p.relative_to(directory)): digest(p) for p in sorted(directory.rglob("*"))
               if p.is_file()}
    manifest = {
        "version": "contact-window-offline-20261201",
        "files_sha256": payload,
        "source_sha256": {str(p.relative_to(repo)): digest(p) for p in sorted(sources)},
        "generated_headers_sha256": {
            arm: digest(args.generated / arm / "generated/acados_solver_terminal_landing.h")
            for arm in ARMS
        },
        "scenario_sha256": SCENARIO_SHA,
        "scenario_seed": 0,
        "original_mission_deadline_abs_s": 1002.0,
        "supported_epoch_origin_s": 1000.0,
        "planning_step_s": .05,
        "plant_step_s": .005,
    }
    manifest_path = directory / "manifest.json"
    manifest_path.write_text(json.dumps(manifest, indent=2) + "\n")
    payload["manifest.json"] = digest(manifest_path)
    (directory / "SHA256SUMS").write_text("".join(f"{sha}  {name}\n"
                                                for name, sha in sorted(payload.items())))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("build", type=Path, help="isolated Release root with both arm builds")
    parser.add_argument("generated", type=Path, help="root containing both frozen generated arms")
    parser.add_argument("acados", type=Path, help="frozen dependency prefix")
    parser.add_argument("archive", type=Path, help="new .tar.gz filename")
    args = parser.parse_args()
    with tempfile.TemporaryDirectory(prefix="contact-window-package.") as staging:
        directory = Path(staging)
        package(args, directory)
        if sum(p.stat().st_size for p in directory.rglob("*") if p.is_file()) >= 64 * 2**20:
            raise ValueError("runtime payload exceeds evidence budget")
        with args.archive.open("xb") as output, gzip.GzipFile(
            filename="", fileobj=output, mtime=0
        ) as compressed, tarfile.open(fileobj=compressed, mode="w|") as archive:
            for path in sorted(directory.rglob("*")):
                name = path.relative_to(directory)
                info = archive.gettarinfo(str(path), arcname=str(name))
                info.uid = info.gid = info.mtime = 0
                info.uname = info.gname = ""
                if path.is_file():
                    with path.open("rb") as stream:
                        archive.addfile(info, stream)
                else:
                    archive.addfile(info)
    print(digest(args.archive), args.archive)


if __name__ == "__main__":
    main()
