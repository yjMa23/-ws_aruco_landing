"""Frozen regression entry point, also used before the new implementation."""
import json
import pathlib
import subprocess
import sys

review = pathlib.Path("../ws_aruco_landing-bfd6d961/build/chatgpt_codex/reviews")
request = json.loads((review / "dynamic-window-support-readiness-independent-negative-20261202.json")
                     .read_text())["counterexample"]
result = json.loads(subprocess.check_output([sys.argv[1]], input=json.dumps(request), text=True))
expected = {"status": "UNKNOWN", "reason": "UNSUPPORTED_NUMERIC_DOMAIN"}
print(json.dumps(result))
if sys.argv[2] == "historical":
    assert result["candidates"][0]["fixed_deck_aligned"]["status"] == "EXCLUDED"
else:
    assert all(result[k] == v for k, v in expected.items()), result
