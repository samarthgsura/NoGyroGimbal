"""Embed a captured mpu_check log into dashboard.html as the recorded snapshot.
Usage: python embed_snapshot.py <log.jsonl> "<capture time text>"
"""
import json, re, sys, pathlib

here = pathlib.Path(__file__).parent
page = here / "dashboard.html"
lines = [l.strip().lstrip("﻿") for l in pathlib.Path(sys.argv[1]).read_text(encoding="utf-8-sig").splitlines()]
lines = [l for l in lines if l.startswith("{")]
snap = {"captured": sys.argv[2], "lines": lines}
js = "const SNAPSHOT = " + json.dumps(snap).replace("</", "<\\/") + ";"
html = page.read_text(encoding="utf-8")
new, n = re.subn(r"(/\*@@SNAPSHOT_START@@\*/\n).*?(\n/\*@@SNAPSHOT_END@@\*/)", lambda m: m.group(1) + js + m.group(2), html, flags=re.S)
assert n == 1, "snapshot markers not found"
page.write_text(new, encoding="utf-8")
print(f"embedded {len(lines)} lines captured {sys.argv[2]}")
