"""Build-cache provenance works for direct and nested executable targets."""
from pathlib import Path
import tempfile
import unittest
from collect import cache_file


class BuildCache(unittest.TestCase):
    def test_nested_target_uses_actual_parent_cache(self):
        with tempfile.TemporaryDirectory() as t:
            root = Path(t); cache = root/'build/CMakeCache.txt'; cache.parent.mkdir(); cache.write_text('fixed')
            binary = root/'build/joint/export_proposals'; binary.parent.mkdir()
            self.assertEqual(cache_file(binary, root), cache)

    def test_direct_target_uses_its_own_build_cache(self):
        with tempfile.TemporaryDirectory() as t:
            root = Path(t); (root/'CMakeCache.txt').write_text('fixed')
            self.assertEqual(cache_file(root/'export_initialization', root), root/'CMakeCache.txt')

    def test_nearest_nested_cache_is_used(self):
        with tempfile.TemporaryDirectory() as t:
            root = Path(t); (root/'CMakeCache.txt').write_text('outer'); child = root/'child'; child.mkdir(); (child/'CMakeCache.txt').write_text('inner')
            self.assertEqual(cache_file(child/'program', root), child/'CMakeCache.txt')

    def test_no_unrelated_workspace_cache_fallback(self):
        with tempfile.TemporaryDirectory() as t:
            root = Path(t); (root/'CMakeCache.txt').write_text('unrelated'); child = root/'task'; child.mkdir()
            with self.assertRaisesRegex(ValueError, 'BUILD_CACHE_MISSING'):
                cache_file(child/'program', child)


if __name__ == '__main__':
    unittest.main()
