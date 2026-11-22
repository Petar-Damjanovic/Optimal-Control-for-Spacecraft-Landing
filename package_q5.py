"""Build a minimal Codabench archive: submission.py and complete lander/ source."""
import argparse
import hashlib
import json
from pathlib import Path
from zipfile import ZIP_DEFLATED, ZipFile


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=Path("output/submissions/q5_improved_submission.zip"))
    args = parser.parse_args()
    sources = [Path("submission.py"), *sorted(Path("lander").rglob("*.py"))]
    if not sources[0].is_file() or not Path("lander/challenge.py").is_file():
        raise FileNotFoundError("Run from the project root after implementing the Q5 policy")
    sources = [p for p in sources if "__pycache__" not in p.parts]
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with ZipFile(args.output, "w", ZIP_DEFLATED) as archive:
        for path in sources:
            archive.write(path, path.as_posix())
    manifest = dict(archive=args.output.name, sha256=hashlib.sha256(args.output.read_bytes()).hexdigest(),
                    files={p.as_posix(): hashlib.sha256(p.read_bytes()).hexdigest() for p in sources})
    args.output.with_suffix(".manifest.json").write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
    print(f"Created {args.output} with {len(sources)} source files; SHA256 {manifest['sha256']}")


if __name__ == "__main__":
    main()
