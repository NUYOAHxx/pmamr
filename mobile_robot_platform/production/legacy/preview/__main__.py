"""Run from the copied platform root with python3 -m preview."""
import argparse
import json
import math
import tempfile
from pathlib import Path

from core.config import ROOT, load_manifest
from .trajectory import simulate


def export(cases, root=ROOT):
    """Write a fresh self-contained HTML/JSON pair under runs."""
    runs = Path(root) / "runs"
    if runs.is_symlink():
        raise ValueError("runs must not be a symbolic link")
    runs.mkdir(exist_ok=True)
    payload = json.dumps(cases, ensure_ascii=False, allow_nan=False, separators=(",", ":"))
    template = Path(__file__).with_name("player.html").read_text(encoding="utf-8")
    html = template.replace("__PREVIEW_DATA__", payload.replace("<", "\\u003c"))
    folder = Path(tempfile.mkdtemp(prefix="preview-", dir=str(runs)))
    (folder / "preview.json").write_text(payload, encoding="utf-8")
    (folder / "index.html").write_text(html, encoding="utf-8")
    return folder


def main(argv=None):
    parser = argparse.ArgumentParser(description="离线合成直通道选型预览")
    parser.add_argument("--manifest", required=True, action="append", help="可重复，路径相对子项目根")
    parser.add_argument("--aisle-mm", type=float, default=1200)
    parser.add_argument("--motion", choices=("demo", "straight", "spin", "lateral"), default="demo")
    parser.add_argument("--headless", action="store_true", help="只输出 JSON 摘要，不写文件")
    args = parser.parse_args(argv)
    if not math.isfinite(args.aisle_mm) or args.aisle_mm <= 0:
        parser.error("invalid aisle width")
    try:
        cases = []
        for path in args.manifest:
            case = simulate(load_manifest(path), args.aisle_mm/1000, args.motion)
            cases.append(dict(manifest=path, **case))
        result = {"cases": [{k: v for k, v in case.items() if k not in ("frames", "wheels")}
                            for case in cases]}
        if not args.headless:
            result["folder"] = str(export(cases).relative_to(ROOT))
        print(json.dumps(result, ensure_ascii=False, allow_nan=False, indent=2))
    except (ValueError, OSError) as error:
        parser.error(str(error))


if __name__ == "__main__":
    main()
