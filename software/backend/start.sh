#!/bin/bash
# Starts the cobot backend with the token/config loaded from .env.
# Used by cobot-api.service (see software/systemd/cobot-api.service) — you normally don't need
# to run this by hand, but it's handy for testing in a foreground terminal.
cd "$(dirname "$0")" || exit 1

set -a
. ./.env
set +a

exec ./venv/bin/uvicorn main:app --host 0.0.0.0 --port 8100
