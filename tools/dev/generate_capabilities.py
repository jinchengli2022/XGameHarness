#!/usr/bin/env python3
"""Generate reference documentation from the same registry used by agent list."""
from pathlib import Path
import sys
ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src"))
from bright2.capabilities.registry import CATALOG

def render():
    lines = ['# 原子能力目录', '', '由 `tools/dev/generate_capabilities.py` 生成，请修改 `src/bright2/capabilities/` 中的定义。', '', '| 能力 | 状态 | 效果 | 说明 |', '|---|---|---|---|']
    for name, spec in sorted(CATALOG.items()):
        lines.append('| ' + ' | '.join([name,spec['implementation'],spec['effect'],spec['description']]) + ' |')
    lines += ['', '精确输入、检查及限制：`bash tools/agent.sh describe CAPABILITY`。', 'available 表示接口存在；实机证据与限制见 [STATUS](STATUS.md)。', '']
    return '\n'.join(lines)

if __name__ == '__main__':
    path = ROOT / 'docs/CAPABILITIES.md'
    if '--check' in sys.argv:
        raise SystemExit(0 if path.read_text() == render() else 'Capability reference is stale')
    path.write_text(render())
