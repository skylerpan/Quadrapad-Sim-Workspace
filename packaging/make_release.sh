#!/usr/bin/env bash
# Pack one quadsim .run with what a user needs next to it into dist/quadsim-<ver>-linux-<arch>.tar.gz
# (run via `pixi run release`, after `pixi run bundle`).
#   packaging/make_release.sh [dist/quadsim-<ver>-linux-<arch>.run]      default: the newest .run in dist/
# Contents, under quadsim-<ver>-linux-<arch>/:
#   quadsim-<ver>-linux-<arch>.run   the bundle
#   README.txt                       where to start
#   docs/                            the user manual in English, zh-TW and zh-CN (docs/manual*.md) + its image
#   compose/                         packaging/compose with .env pointing at the .run (Mac / Docker hosts)
#   packaging/                       the scripts that built the bundle and this archive (reference; they need the repo)
# gzip only wraps the files: the .run is already compressed (zstd -3 and xz -1 on it both save under 0.3 %).
# Staging in dist/.tmp, removed on success.
set -euo pipefail
REPO="$(cd "$(dirname "$0")/.." && pwd)"
OUT="$REPO/dist"
RUN="${1:-$(ls -t "$OUT"/quadsim-*.run 2>/dev/null | head -1)}"
[[ -f "$RUN" ]] || { echo "make_release: no .run (pixi run bundle first, or pass its path)" >&2; exit 1; }
RUN="$(readlink -f "$RUN")"
NAME="$(basename "$RUN" .run)"
VER="${NAME#quadsim-}"
TMP="$OUT/.tmp/release/$NAME"
rm -rf "$OUT/.tmp/release"; mkdir -p "$TMP"/{docs/img,packaging}
echo "[release] $NAME"

cp "$RUN" "$TMP/"
cp "$REPO"/docs/manual.md "$REPO"/docs/manual.zh-TW.md "$REPO"/docs/manual.zh-CN.md "$TMP/docs/"
cp "$REPO/docs/img/tui.gif" "$TMP/docs/img/"
cp -r "$REPO/packaging/compose" "$TMP/compose"
sed "s|^QUADSIM_RUN=.*|QUADSIM_RUN=../$NAME.run|" "$TMP/compose/.env.example" > "$TMP/compose/.env"
cp "$REPO"/packaging/{build_bundle.sh,make_release.sh,run_header.sh,quadsim} "$TMP/packaging/"
cat > "$TMP/README.txt" <<EOF
quadsim $VER

Start here (Linux, glibc >= 2.35, same architecture as in the file name; no Docker, no ROS install):
  chmod +x $NAME.run
  ./$NAME.run tui        # menus: run the sim, build scenes, settings
  ./$NAME.run            # the sim with its defaults; web viewer on http://<host>:8755

User manual (features, menus, which scenes have GNSS):
  docs/manual.md         English
  docs/manual.zh-TW.md   繁體中文
  docs/manual.zh-CN.md   简体中文

Mac / Docker host: cd compose && docker compose up     (manual section 9)
packaging/ holds the scripts that built this archive, for reference; they need the source repository.
EOF

TGZ="$OUT/$NAME.tar.gz"
tar -C "$OUT/.tmp/release" -cf - "$NAME" | gzip -1 > "$TGZ.partial"
mv "$TGZ.partial" "$TGZ"
rm -rf "$OUT/.tmp/release"
echo "[release] done: $TGZ ($(du -h "$TGZ" | cut -f1))"
