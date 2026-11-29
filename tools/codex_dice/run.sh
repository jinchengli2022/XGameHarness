#!/usr/bin/env bash
set -euo pipefail

exec /home/zjy/miniconda3/envs/depth/bin/python \
  /home/zjy/code/harness-codex-dice/recognize.py \
  --codex /home/zjy/.vscode-server/extensions/openai.chatgpt-26.51117.41037-linux-x64/bin/linux-x86_64/codex
