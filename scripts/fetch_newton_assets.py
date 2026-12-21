"""Install the official W01 reference asset outside the source distribution."""
import argparse
import hashlib
import json
from pathlib import Path
from urllib.request import urlopen

parser = argparse.ArgumentParser()
parser.add_argument("root", type=Path, nargs="?", default=Path(__file__).resolve().parents[1]/"external/newton-w01")
root = parser.parse_args().root
manifest = json.loads(Path(__file__).with_name("newton_assets.json").read_text())
base = "https://raw.githubusercontent.com/newton-physics/newton-assets/" + manifest["revision"]
for name, checksum in manifest["files"].items():
    dst = root / name
    if dst.exists():
        content = dst.read_bytes()
    else:
        with urlopen(f"{base}/{name}", timeout=90) as response:
            content = response.read()
    if hashlib.sha256(content).hexdigest() != checksum:
        raise ValueError("Invalid Newton asset checksum: "+name)
    if not dst.exists():
        dst.parent.mkdir(parents=True, exist_ok=True)
        dst.write_bytes(content)
print("Verified", len(manifest["files"]), "assets from", manifest["revision"])
