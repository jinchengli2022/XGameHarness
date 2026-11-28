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
        current = json.loads((ROOT / 'tests/fixtures/capabilities.json').read_text())
        self.assertEqual(CATALOG, current)
        self.assertTrue(all(c['implementation'] == 'available' for c in CATALOG.values()))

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
                        self.assertFalse(name.startswith(('experiments', 'tools', 'bright2.adapters.wallx')), (path, name))

    def test_discovery_without_site_packages_or_robot_dependencies(self):
        result = subprocess.run([sys.executable, '-S', '-m', 'bright2.agent', 'list'], cwd=ROOT, capture_output=True, text=True, check=True)
        self.assertEqual(len(json.loads(result.stdout)['data']['capabilities']), 15)

    def test_generated_reference_and_no_business_protocol(self):
        subprocess.run([sys.executable, 'tools/dev/generate_capabilities.py', '--check'], cwd=ROOT, check=True)
        self.assertFalse(any(n.startswith(('task.', 'cup.', 'dice.', 'game.', 'roll.', 'speech.', 'legacy.')) for n in CATALOG))
        self.assertTrue({'motion.plan_linear', 'motion.plan_target', 'motion.execute', 'gripper.command',
                         'robot.state', 'observation.capture', 'perception.locate_object', 'frames.transform'} <= CATALOG.keys())

if __name__ == '__main__': unittest.main()
