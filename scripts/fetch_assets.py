"""Fetch the pinned W01 reference files and AMP1 planner geometry."""
from hashlib import sha256
from pathlib import Path
from urllib.request import urlopen

import json

ROOT = Path(__file__).resolve().parents[1]
BASE = "https://raw.githubusercontent.com/"
FILES = json.loads(Path(__file__).with_name("assets.json").read_text())

if __name__ == "__main__":
    print("NVIDIA RoboLab geometry via Apple AMP1 · CC BY-NC-SA 4.0 · see", ROOT / "src/amp/geometry/assets/NOTICE")
    for name, (url, digest) in FILES.items():
        path = ROOT / name
        path.parent.mkdir(parents=True, exist_ok=True)
        if path.exists():
            data = path.read_bytes()
        else:
            with urlopen(BASE + url, timeout=45) as response:
                data = response.read()
        if sha256(data).hexdigest() != digest:
            raise SystemExit(f"Unexpected SHA-256 for {name}. Check the file before retrying.")
        if not path.exists():
            with path.open("xb") as output:
                output.write(data)
        print("Verified", name)
