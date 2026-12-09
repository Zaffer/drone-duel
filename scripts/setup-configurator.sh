#!/usr/bin/env bash
# Betaflight's configurator (DESIGN.md §6.6), built as the static web app it is, for the game to
# serve beside its page, and for `duels web` to copy beside the web version's:
# external/betaflight-configurator/src/dist. scripts/setup.sh and the Pages workflow run this.
# Re-running skips a build already made from the pinned commit.
#
# It is betaflight/betaflight-configurator (GPL-3.0), unchanged, built with bun (its package asks
# for node, which this needs none of). The commit is master's of 2026-11-22 (2026.12.0 in the
# making): the 2026.6.2 release has the WebSocket link the game uses but not the `?connect=`
# address that opens it. It speaks MSP API 1.44 to 1.49; Betaflight 2026.6 is 1.48.
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
BFC_REF="${BFC_REF:-a4822cf8ce0f794decb8953bc09a63211502adb8}"
BFC="$ROOT/external/betaflight-configurator"
BUN="$(command -v bun || echo "$HOME/.bun/bin/bun")"
mkdir -p "$ROOT/external"

if [ ! -d "$BFC/.git" ]; then
    git init -q "$BFC"
    git -C "$BFC" remote add origin https://github.com/betaflight/betaflight-configurator.git
fi
if [ "$(git -C "$BFC" rev-parse HEAD 2>/dev/null)" != "$BFC_REF" ]; then
    git -C "$BFC" fetch -q --depth 1 origin "$BFC_REF"
    git -C "$BFC" checkout -q -f FETCH_HEAD
fi
if [ "$(cat "$BFC/src/dist/.built" 2>/dev/null)" != "$BFC_REF" ]; then
    # No lifecycle scripts: they set up its developers' git hooks.
    (cd "$BFC" && "$BUN" install --ignore-scripts && "$BUN" x --bun vite build)
    echo "$BFC_REF" >"$BFC/src/dist/.built"
fi
