"""Build an additive Studio runtime for an existing production installation."""

import argparse
import hashlib
from pathlib import Path
from zipfile import ZIP_DEFLATED, ZipFile


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("output", type=Path)
    args = cli.parse_args()
    studio = Path(__file__).resolve().parent
    dist = studio / "frontend/dist"
    files = [
        studio / name
        for name in (
            "__init__.py",
            "__main__.py",
            "server.py",
            "bridge.py",
            "projects.py",
            "scenes.py",
            "mechanics.py",
            "vendor.py",
            "advanced.py",
            "usd_library.py",
            "usd_stage.py",
            "history.py",
            "Start Studio.command",
            "requirements.txt",
            "README.md",
        )
    ]
    files.append(dist / "index.html")
    files.extend(sorted((dist / "assets").glob("*.js")))
    files.extend(sorted((dist / "assets").glob("*.css")))
    members = {p.relative_to(studio.parent): p for p in files}
    for lib in ("react", "react-dom", "scheduler", "lucide-react", "three"):
        members[Path("studio/licenses") / (lib + ".txt")] = (
            studio / "frontend/node_modules" / lib / "LICENSE"
        )
    if any(not p.is_file() for p in members.values()) or not any(p.suffix == ".js" for p in files):
        cli.error("先完成 npm ci 和 npm run build")
    with ZipFile(args.output, "x", compression=ZIP_DEFLATED) as archive:
        for name, source in members.items():
            archive.write(source, name)
    print(args.output, hashlib.sha256(args.output.read_bytes()).hexdigest())


if __name__ == "__main__":
    main()
