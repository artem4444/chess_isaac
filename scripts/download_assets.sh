#!/usr/bin/env bash
# Re-fetch Piper + chess assets into assets/ (idempotent).
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
TMP="${TMPDIR:-/tmp}/piper_chess_fetch_$$"
mkdir -p "$TMP"
cleanup() { rm -rf "$TMP"; }
trap cleanup EXIT

echo "[1/2] AgileX piper_isaac_sim (USD + piper_description)"
git clone --depth 1 --filter=blob:none --sparse \
  https://github.com/agilexrobotics/piper_isaac_sim.git "$TMP/piper"
(
  cd "$TMP/piper"
  git sparse-checkout set USD piper_description
)
rm -rf "$ROOT/assets/piper/USD" "$ROOT/assets/piper/piper_description"
mkdir -p "$ROOT/assets/piper"
cp -a "$TMP/piper/USD" "$ROOT/assets/piper/USD"
cp -a "$TMP/piper/piper_description" "$ROOT/assets/piper/piper_description"

echo "[2/2] ASWF Open Chess Set + Khronos ABeautifulGame.glb"
git clone --depth 1 --filter=blob:none --sparse \
  https://github.com/usd-wg/assets.git "$TMP/usd_assets"
(
  cd "$TMP/usd_assets"
  git sparse-checkout set full_assets/OpenChessSet
)
rm -rf "$ROOT/assets/chess/OpenChessSet"
mkdir -p "$ROOT/assets/chess/ABeautifulGame"
cp -a "$TMP/usd_assets/full_assets/OpenChessSet" "$ROOT/assets/chess/OpenChessSet"
curl -fsSL -o "$ROOT/assets/chess/ABeautifulGame/ABeautifulGame.glb" \
  "https://raw.githubusercontent.com/KhronosGroup/glTF-Sample-Assets/main/Models/ABeautifulGame/glTF-Binary/ABeautifulGame.glb"

echo "Done."
du -sh "$ROOT/assets/piper" "$ROOT/assets/chess"
