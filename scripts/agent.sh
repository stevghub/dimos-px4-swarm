#!/usr/bin/env bash
# Start DimOS with the swarm.
#
#   ./scripts/agent.sh             fleet + skills + LLM agent. Talk to it with:  ./scripts/agent.sh cli
#   ./scripts/agent.sh --no-llm    fleet + skills only, no API key needed. Drive it with:
#                                    ./scripts/agent.sh call swarm_takeoff
#                                    ./scripts/agent.sh call swarm_formation shape=x spacing=6
#   ./scripts/agent.sh cli         open the Human CLI (in a second terminal)
#   ./scripts/agent.sh call NAME [key=value ...]    call one skill by hand
#   ./scripts/agent.sh stop        stop DimOS
#
# The agent needs an LLM key in the environment: ANTHROPIC_API_KEY (also run
# scripts/install.sh --claude once) or OPENAI_API_KEY. To avoid typing it each
# time, put the export line in ~/.config/dimos-px4-swarm/api.env and make that
# file readable only by you (chmod 600). This script loads it if it exists.
set -euo pipefail

if [ -n "${DIMOS_VENV:-}" ]; then
  VENV="$DIMOS_VENV"
elif [ -x "$HOME/dimos/.venv/bin/dimos" ]; then
  VENV="$HOME/dimos/.venv"
else
  VENV="$HOME/dimos-app/.venv"
fi
DIMOS="$VENV/bin/dimos"
[ -x "$DIMOS" ] || { echo "No 'dimos' command in $VENV. Set DIMOS_VENV." >&2; exit 1; }

KEY_FILE="$HOME/.config/dimos-px4-swarm/api.env"
# shellcheck disable=SC1090
[ -f "$KEY_FILE" ] && . "$KEY_FILE"

case "${1:-agent}" in
  cli)
    exec "$DIMOS" humancli
    ;;
  call)
    shift
    [ $# -ge 1 ] || { echo "Usage: agent.sh call SKILL [key=value ...]" >&2; exit 1; }
    skill="$1"; shift
    args=()
    for kv in "$@"; do args+=(-a "$kv"); done
    exec "$DIMOS" mcp call "$skill" -t 120 "${args[@]}"
    ;;
  stop)
    exec "$DIMOS" stop
    ;;
  --no-llm)
    echo "[swarm] starting DimOS with the swarm skills (no LLM) ..."
    exec "$DIMOS" --viewer none run dimos-px4-swarm.swarm-skills
    ;;
  agent)
    if [ -z "${ANTHROPIC_API_KEY:-}" ] && [ -z "${OPENAI_API_KEY:-}" ] && [ -z "${DIMOS_SWARM_AGENT_MODEL:-}" ]; then
      echo "No ANTHROPIC_API_KEY or OPENAI_API_KEY is set, so the agent could not think." >&2
      echo "Set one, or use:  ./scripts/agent.sh --no-llm" >&2
      exit 1
    fi
    echo "[swarm] starting DimOS with the swarm agent ..."
    exec "$DIMOS" --viewer none run dimos-px4-swarm.swarm-agentic
    ;;
  *)
    sed -n '2,15p' "$0"
    exit 1
    ;;
esac
