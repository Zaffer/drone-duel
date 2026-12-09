#!/usr/bin/env bash
# INAV's configurator, for the Chupito wing's INAV as Betaflight's is for the quad (DESIGN.md
# §6.6): built as a static web page for the game to serve beside its page, into
# external/inav-configurator/dist. Re-running skips a build already made from the pinned commit
# and the same build config.
#
# It is iNavFlight/inav-configurator (GPL-3.0) 9.1.1, unchanged. It is an Electron app, but its
# window is plain web code that reaches Node and Electron only through window.electronAPI (its
# js/main/preload.js); web/src/inav-configurator-shim.ts stands in for that in the page, and
# carries its TCP link to the simulator's address over the game's MessagePort. Only the main
# window is built, with bun and vite (scripts/inav-configurator.vite.config.js), without
# electron-forge, Electron or the main process's native modules.
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
INAVC_REF="${INAVC_REF:-4c343e38aba4ef655afd88e8339ef21d0c3c53ac}" # tag 9.1.1
INAVC="$ROOT/external/inav-configurator"
CONFIG="$ROOT/scripts/inav-configurator.vite.config.js"
# The build's own tools, the app's vite and inject plugin at its yarn.lock's versions, in a
# folder of their own: the app's devDependencies are electron-forge's (Electron, native
# rebuilds, packagers), and one of them, a GitHub tarball, fails its yarn.lock checksum.
VITE=7.2.4
INJECT=5.0.5
TOOLS="$INAVC/.web-build"
BUN="$(command -v bun || echo "$HOME/.bun/bin/bun")"
mkdir -p "$ROOT/external"

if [ ! -d "$INAVC/.git" ]; then
    git init -q "$INAVC"
    git -C "$INAVC" remote add origin https://github.com/iNavFlight/inav-configurator.git
    printf '%s\n' /.web-build/ /bun.lock >>"$INAVC/.git/info/exclude"
fi
if [ "$(git -C "$INAVC" rev-parse HEAD 2>/dev/null)" != "$INAVC_REF" ]; then
    git -C "$INAVC" fetch -q --depth 1 origin "$INAVC_REF"
    git -C "$INAVC" checkout -q -f FETCH_HEAD
fi
STAMP="$INAVC_REF vite $VITE inject $INJECT config $(sha256sum "$CONFIG" | cut -c1-16)"
if [ "$(cat "$INAVC/dist/.built" 2>/dev/null)" != "$STAMP" ]; then
    # The page's packages, as its yarn.lock has them: bun reads that when there is no bun.lock,
    # and the bun.lock it writes from it does not parse again (the GitHub tarball), so it goes
    # each time. No lifecycle scripts: they download Electron and build the serial and USB
    # modules, none of them the page's.
    rm -f "$INAVC/bun.lock"
    (cd "$INAVC" && "$BUN" install --ignore-scripts --omit=dev && rm -f bun.lock)
    mkdir -p "$TOOLS"
    cat >"$TOOLS/package.json" <<EOF
{ "private": true, "type": "module",
  "dependencies": { "vite": "$VITE", "@rollup/plugin-inject": "$INJECT" } }
EOF
    cp "$CONFIG" "$TOOLS/vite.config.js"
    (cd "$TOOLS" && "$BUN" install --ignore-scripts && "$BUN" x --bun vite build)
    echo "$STAMP" >"$INAVC/dist/.built"
fi
