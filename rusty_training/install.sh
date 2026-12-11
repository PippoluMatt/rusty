#!/usr/bin/env bash
# Install the Python dependencies listed in rusty_training/requirements.txt
# into a virtualenv (default: <repo>/.venv, created if missing).
#
# Overridable environment variables:
#   VENV_DIR      target virtualenv      (default: <repo>/.venv)
#   REQUIREMENTS  requirements file      (default: <script dir>/requirements.txt)
#   PYTHON_BIN    interpreter for venv   (default: python3)
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd -- "$SCRIPT_DIR/.." && pwd)"
VENV_DIR="${VENV_DIR:-$REPO_ROOT/.venv}"
REQUIREMENTS="${REQUIREMENTS:-$SCRIPT_DIR/requirements.txt}"
PYTHON_BIN="${PYTHON_BIN:-python3}"
PIP="$VENV_DIR/bin/pip"

# Keep ROS/source overlays from leaking into the venv (e.g. a sourced ROS
# PYTHONPATH exposes system packages and confuses dependency checks).
unset PYTHONPATH

if [[ ! -f $REQUIREMENTS ]]; then
    echo "error: requirements file not found: $REQUIREMENTS" >&2
    exit 1
fi

if ! "$PYTHON_BIN" -c 'import sys; sys.exit(0 if sys.version_info >= (3, 10) else 1)'; then
    echo "error: Python >= 3.10 required, found: $("$PYTHON_BIN" -V 2>&1)" >&2
    exit 1
fi

if [[ -x $PIP ]]; then
    echo "Using existing virtualenv: $VENV_DIR"
elif [[ -d $VENV_DIR ]]; then
    echo "error: $VENV_DIR exists but is not a valid virtualenv (no $PIP)" >&2
    echo "       remove it or set VENV_DIR to another path" >&2
    exit 1
else
    echo "Creating virtualenv: $VENV_DIR"
    "$PYTHON_BIN" -m venv "$VENV_DIR"
fi

echo "Installing dependencies from: $REQUIREMENTS"
"$PIP" install --upgrade pip setuptools wheel
"$PIP" install -r "$REQUIREMENTS"

echo "Verifying installed dependencies..."
"$PIP" check

echo
echo "Done. Activate with: source \"$VENV_DIR/bin/activate\""
