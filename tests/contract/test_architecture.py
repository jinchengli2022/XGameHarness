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
            for name in re.findall(r'python3\s+(?:-[uS]\s+)*-m\s+([A-Za-z0-9_.]+)', path.read_text()):
                self.assertIsNotNone(importlib.util.find_spec(name), (path, name))

    def test_public_capability_contract_matches_committed_baseline(self):
        current = json.loads((ROOT / 'tests/fixtures/capabilities.json').read_text())
        self.assertEqual(CATALOG, current)
        self.assertTrue(all(c['implementation'] == 'available' for c in CATALOG.values()))

    def test_core_cannot_depend_on_entrypoints_or_hardware_adapters(self):
        for path in (ROOT / 'src/bright2/core').rglob('*.py'):
            for node in ast.walk(ast.parse(path.read_text())):
                names = [node.module or ''] if isinstance(node, ast.ImportFrom) else [a.name for a in node.names] if isinstance(node, ast.Import) else []
                for name in names:
                    self.assertFalse(name.startswith(('experiments', 'bright2.adapters', 'bright2.agent', 'rclpy')), (path, name))

    def test_session_handlers_do_not_import_experimental_or_legacy_modules(self):
        for folder in ('execution', 'capabilities', 'adapters/ex001'):
            for path in (ROOT / 'src/bright2' / folder).rglob('*.py'):
                for node in ast.walk(ast.parse(path.read_text())):
                    names = [node.module or ''] if isinstance(node, ast.ImportFrom) else [a.name for a in node.names] if isinstance(node, ast.Import) else []
                    for name in names:
                        self.assertFalse(name.startswith(('experiments', 'tools', 'bright2.adapters.wallx')), (path, name))

    def test_discovery_without_site_packages_or_robot_dependencies(self):
        result = subprocess.run([sys.executable, '-S', '-m', 'bright2.agent', 'list'], cwd=ROOT, capture_output=True, text=True, check=True)
        self.assertEqual(len(json.loads(result.stdout)['data']['capabilities']), len(CATALOG))

    def test_generated_reference_and_no_business_protocol(self):
        subprocess.run([sys.executable, 'tools/dev/generate_capabilities.py', '--check'], cwd=ROOT, check=True)
        self.assertFalse(any(n.startswith(('task.', 'cup.', 'dice.', 'game.', 'roll.', 'speech.', 'legacy.')) for n in CATALOG))
        self.assertTrue({'motion.plan_linear', 'motion.plan_cup', 'motion.execute', 'gripper.command',
                         'robot.state', 'observation.capture', 'perception.locate_object', 'perception.recognize_dice', 'frames.transform'} <= CATALOG.keys())

    def test_internal_import_modules_and_symbols_exist_without_importing_ros(self):
        modules = {}
        for folder in ('src/bright2', 'tools', 'tests', 'atomic'):
            base = ROOT / 'src' if folder == 'src/bright2' else ROOT
            for path in (ROOT / folder).rglob('*.py'):
                name = '.'.join(path.relative_to(base).with_suffix('').parts).removesuffix('.__init__')
                modules[name] = (path, ast.parse(path.read_text()))
        def symbols(tree):
            result = set()
            for node in ast.walk(tree):
                if isinstance(node, (ast.FunctionDef, ast.ClassDef, ast.AsyncFunctionDef)):
                    result.add(node.name)
                elif isinstance(node, ast.Name) and isinstance(node.ctx, ast.Store):
                    result.add(node.id)
                elif isinstance(node, (ast.Import, ast.ImportFrom)):
                    result.update(a.asname or (a.name if isinstance(node, ast.ImportFrom) else a.name.split('.')[0]) for a in node.names)
            return result
        for name, (path, tree) in modules.items():
            for node in ast.walk(tree):
                if isinstance(node, ast.Import):
                    for alias in node.names:
                        if alias.name.split('.')[0] in ('bright2', 'tools', 'tests', 'atomic'):
                            self.assertIn(alias.name, modules, (path, node.lineno))
                elif isinstance(node, ast.ImportFrom):
                    package = name.split('.') if path.name == '__init__.py' else name.split('.')[:-1]
                    target = '.'.join(package[:len(package)-node.level+1] + ([node.module] if node.module else [])) if node.level else node.module
                    if not target or target.split('.')[0] not in ('bright2', 'tools', 'tests', 'atomic'):
                        continue
                    self.assertIn(target, modules, (path, node.lineno, target))
                    exported = symbols(modules[target][1])
                    for alias in node.names:
                        self.assertTrue(alias.name in exported or target+'.'+alias.name in modules,
                                        (path, node.lineno, target, alias.name))

    def test_capability_sources_resolve_to_real_definitions(self):
        for capability in CATALOG.values():
            for reference in capability['source'].split(' / '):
                parts = reference.split('.')
                for end in range(len(parts), 0, -1):
                    path = (ROOT / 'src').joinpath(*parts[:end]).with_suffix('.py')
                    if path.is_file():
                        tree = ast.parse(path.read_text())
                        break
                else:
                    self.fail((capability['name'], reference))
                for symbol in parts[end:]:
                    matches = [n for n in tree.body if isinstance(n, (ast.FunctionDef, ast.ClassDef)) and n.name == symbol]
                    self.assertEqual(len(matches), 1, (capability['name'], reference, symbol))
                    tree = matches[0]

if __name__ == '__main__': unittest.main()
