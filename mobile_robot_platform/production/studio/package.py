"""Build an additive Studio runtime for an existing production installation."""

import argparse
import hashlib
from pathlib import Path
from zipfile import ZIP_DEFLATED, ZipFile


def runtime_files(studio):
    dist = studio / "frontend/dist"
    files = sorted(studio.glob('*.py')) + sorted(studio.glob('*.md'))
    files.extend([studio / 'Start Studio.command', studio / 'requirements.txt'])
    files.extend(studio / 'examples/native' / name for name in ('amr-spec.json', 'drive-test.usda', 'model.urdf', 'model.usda'))
    files.extend(sorted((studio / 'examples').glob('suppliers/*/amr-spec.json')))
    files.append(dist / "index.html")
    files.extend(sorted((dist / "assets").glob("*.js")))
    files.extend(sorted((dist / "assets").glob("*.css")))
    members = {p.relative_to(studio.parent): p for p in files}
    for lib in ("react", "react-dom", "scheduler", "lucide-react", "three"):
        name = Path("studio/licenses") / (lib + ".txt")
        license_file = studio / "frontend/node_modules" / lib / "LICENSE"
        members[name] = license_file if license_file.is_file() else studio.parent / name
    if any(not p.is_file() or p.is_symlink() for p in members.values()) or not any(p.suffix == ".js" for p in files):
        raise ValueError("先完成 npm ci 和 npm run build，并核对前端许可证")
    return members


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("output", type=Path)
    args = cli.parse_args()
    try:
        members = runtime_files(Path(__file__).resolve().parent)
    except ValueError as exc:
        cli.error(str(exc))
    with ZipFile(args.output, "x", compression=ZIP_DEFLATED) as archive:
        for name, source in members.items():
            archive.write(source, name)
    print(args.output, hashlib.sha256(args.output.read_bytes()).hexdigest())


if __name__ == "__main__":
    main()
