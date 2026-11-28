import ast
import json
from pathlib import Path
import subprocess
import sys
import unittest

from bright2.capabilities.registry import CATALOG

ROOT = Path(__file__).resolve().parents[2]

class ArchitectureTests(unittest.TestCase):
    def test_exact_approved_directory_structure(self):
        subprocess.run([sys.executable, 'tools/dev/check_layout.py'], cwd=ROOT, check=True)

    def test_developer_shell_module_targets_exist(self):
        import importlib.util
        import re
        for path in (ROOT / 'tools/dev').glob('*.sh'):
            for name in re.findall(r'python3 -m ([A-Za-z0-9_.]+)', path.read_text()):
                self.assertIsNotNone(importlib.util.find_spec(name), (path, name))

    def test_public_capability_contract_matches_committed_baseline(self):
        baseline = json.loads((ROOT / 'tests/fixtures/capabilities-v1.json').read_text())
        changed = {'dice.select_white', 'cup.plan_grasp', 'cup.grasp', 'grasp.verify',
                   'cup.cover_die', 'cup.reveal', 'cup.place', 'motion.plan_linear',
                   'motion.plan_target', 'motion.plan_jog', 'motion.plan_wrist_shake', 'gripper.command', 'robot.state'}
        for name, previous in baseline.items():
            if name not in changed: self.assertEqual(CATALOG[name], previous, name)
        current = json.loads((ROOT / 'tests/fixtures/capabilities-v5.json').read_text())
        self.assertEqual(CATALOG, current)

    def test_core_cannot_depend_on_entrypoints_or_hardware_adapters(self):
        for path in (ROOT / 'bright2/core').rglob('*.py'):
            for node in ast.walk(ast.parse(path.read_text())):
                names = [node.module or ''] if isinstance(node, ast.ImportFrom) else [a.name for a in node.names] if isinstance(node, ast.Import) else []
                for name in names:
                    self.assertFalse(name.startswith(('experiments', 'bright2.adapters', 'bright2.agent', 'rclpy')), (path, name))

    def test_session_handlers_do_not_import_experimental_or_legacy_modules(self):
        for folder in ('execution', 'capabilities', 'adapters/ex001'):
            for path in (ROOT / 'bright2' / folder).rglob('*.py'):
                for node in ast.walk(ast.parse(path.read_text())):
                    names = [node.module or ''] if isinstance(node, ast.ImportFrom) else [a.name for a in node.names] if isinstance(node, ast.Import) else []
                    for name in names:
                        self.assertFalse(name.startswith(('experiments', 'experiments.keyboard', 'experiments.aruco_reach')), (path, name))

    def test_discovery_without_site_packages_or_robot_dependencies(self):
        result = subprocess.run([sys.executable, '-S', '-m', 'bright2.agent', 'list'], cwd=ROOT, capture_output=True, text=True, check=True)
        self.assertEqual(len(json.loads(result.stdout)['data']['capabilities']), 28)

    def test_generated_reference_and_task_dependencies(self):
        subprocess.run([sys.executable, 'tools/dev/generate_capabilities.py', '--check'], cwd=ROOT, check=True)
        task = json.loads((ROOT / 'tasks/dice/task.json').read_text())
        self.assertFalse(task['executable'])
        self.assertTrue(set(task['required_capabilities']) <= CATALOG.keys())
        case1 = task['cases']['1']
        self.assertEqual(case1['kind'], 'reference_sop')
        self.assertNotIn('table.estimate', CATALOG)
        self.assertNotIn('legacy.table_survey', CATALOG)
        self.assertEqual(case1['coordinate_frames'], ['left_neutral', 'right_neutral'])
        self.assertEqual(case1['arm_selection'], 'agent_per_primitive')
        self.assertEqual(case1['mode'], 'codex_composes_primitives')
        self.assertFalse(any(n.startswith('task.case1.') for n in CATALOG))
        for name in case1['required_capabilities']:
            self.assertEqual(CATALOG[name]['implementation'], 'available', name)

if __name__ == '__main__': unittest.main()
