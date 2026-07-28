#!/usr/bin/env bash
# Rebuilds the browser version of ASCENT into docs/, which GitHub Pages serves.
#
#   pip install pygbag
#   ./build_web.sh
#
# pygbag wants the entry point to be called main.py, so FINAL_CODE.PY gets
# copied under that name into a scratch folder and packed from there. Nothing
# in the game source changes for the web build - the same file runs on desktop.
set -euo pipefail

here="$(cd "$(dirname "$0")" && pwd)"
tmp="$(mktemp -d)"
trap 'rm -rf "$tmp"' EXIT

# the folder name becomes the name of the packed archive, so keep it tidy
work="$tmp/ascent"
mkdir -p "$work"
cp "$here/FINAL_CODE.PY" "$work/main.py"

python3 -m pygbag --build --title "ASCENT - Rocket Design and Launch Simulator" "$work"

rm -rf "$here/docs"
mkdir -p "$here/docs"
cp -r "$work/build/web/." "$here/docs/"
touch "$here/docs/.nojekyll"

# the stock template stretches the canvas over the whole window, which squashes
# the 1280x760 layout on anything that isn't the same shape. Letterbox it instead.
python3 - "$here/docs/index.html" <<'PATCH'
import pathlib
import sys

page = pathlib.Path(sys.argv[1])
html = page.read_text()
css = """<style>
/* keep the 1280x760 game canvas in proportion and centred, on a dark page */
html, body { background-color: #0b0f14 !important; }
canvas.emscripten#canvas {
    width: min(100vw, calc(100vh * 1280 / 760)) !important;
    height: min(100vh, calc(100vw * 760 / 1280)) !important;
    top: 0 !important; bottom: 0 !important; left: 0 !important; right: 0 !important;
    margin: auto !important;
}
</style>
</head>"""
assert html.count("</head>") == 1, "unexpected pygbag template"
page.write_text(html.replace("</head>", css))
PATCH

echo "docs/ rebuilt. Commit it and GitHub Pages will pick it up."
