#!/usr/bin/env bash
# Install this package into your DimOS environment, so `dimos run` can find the swarm blueprints.
#
#   ./scripts/install.sh              install into ~/dimos/.venv (or set DIMOS_VENV)
#   ./scripts/install.sh --claude     also install Claude support (langchain-anthropic)
#
# It is an "editable" install: the environment points at this folder, so after
# you change the code here there is nothing to reinstall.
set -euo pipefail

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

if [ -n "${DIMOS_VENV:-}" ]; then
  VENV="$DIMOS_VENV"
elif [ -x "$HOME/dimos/.venv/bin/python" ]; then
  VENV="$HOME/dimos/.venv"
elif [ -x "$HOME/dimos-app/.venv/bin/python" ]; then
  VENV="$HOME/dimos-app/.venv"
else
  echo "No DimOS environment found in ~/dimos/.venv or ~/dimos-app/.venv." >&2
  echo "Set DIMOS_VENV to your DimOS virtual environment and run this again." >&2
  exit 1
fi
PY="$VENV/bin/python"
[ -x "$VENV/bin/dimos" ] || { echo "No 'dimos' command in $VENV. Is DimOS installed there?" >&2; exit 1; }
command -v uv >/dev/null 2>&1 || { echo "'uv' not found. DimOS's installer puts it in ~/.local/bin; add that to PATH." >&2; exit 1; }

echo "[install] DimOS environment: $VENV"
echo "[install] installing dimos-px4-swarm (editable) ..."
uv pip install --python "$PY" -e "$REPO_DIR"

if [ "${1:-}" = "--claude" ]; then
  # Pin to the langchain-core DimOS already has, so installing the Claude
  # package cannot upgrade DimOS's own LangChain underneath it.
  core="$("$PY" -c "import importlib.metadata as m; print(m.version('langchain-core'))" 2>/dev/null || true)"
  echo "[install] installing langchain-anthropic (matched to langchain-core ${core:-latest}) ..."
  if [ -n "$core" ]; then
    uv pip install --python "$PY" langchain-anthropic "langchain-core==$core"
  else
    uv pip install --python "$PY" langchain-anthropic
  fi
fi

echo "[install] checking that the swarm blueprints load in this DimOS ..."
"$PY" -c "import dimos_swarm.blueprint" || { echo "[install] the blueprints failed to load (error above)." >&2; exit 1; }
"$VENV/bin/dimos" list | grep -i 'swarm' || { echo "[install] installed, but 'dimos list' does not show the swarm blueprints." >&2; exit 1; }
echo "[install] done. Next: ./scripts/agent.sh --no-llm   (or ./scripts/agent.sh with an API key)"
