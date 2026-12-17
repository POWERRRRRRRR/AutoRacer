from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from autoracer.common import Invalid, digest
from tests.delivery import FILES, blockers, restore, snapshot


class Delivery(unittest.TestCase):
    def test_failed_restore_uses_output_volume_and_cleans_only_its_own_tree(self):
        from unittest.mock import patch
        from tests.delivery import build

        with TemporaryDirectory() as directory:
            output = Path(directory).resolve() / "dist"
            evidence = output / "tm99" / "record"
            evidence.parent.mkdir(parents=True)
            evidence.write_bytes(b"retained")

            def fail_restore(data, sha, target):
                self.assertEqual(target.parent.parent, output)
                self.assertEqual(target.parent.stat().st_mode & 0o777, 0o700)
                target.mkdir()
                raise Invalid("injected restore failure")

            with patch("tests.delivery.restore", side_effect=fail_restore):
                with self.assertRaisesRegex(Invalid, "injected restore failure"):
                    build(Path(directory), output)
            self.assertEqual(list(output.iterdir()), [evidence.parent])
            self.assertEqual(evidence.read_bytes(), b"retained")

    def test_snapshot(self):
        data = snapshot()
        self.assertEqual(data, snapshot())
        self.assertNotIn("Licenses.dat", FILES)
        with TemporaryDirectory() as root:
            target = Path(root) / "test"
            with self.assertRaises(Invalid):
                restore(data + b"invalid", digest(data), target)
            restore(data, digest(data), target)
            self.assertEqual(
                sorted(str(p.relative_to(target)) for p in target.rglob("*") if p.is_file()), FILES
            )
            with self.assertRaises(Invalid):
                restore(data, digest(data), target)

    def test_blockers(self):
        self.assertTrue(blockers("a", "b", "prior", "a"))
        self.assertTrue(blockers("a", None, "prior", "a"))
        self.assertTrue(blockers("a", "a", "prior", None))
        self.assertTrue(blockers("a", "a", None, "a"))

    def test_shared_dependency_is_pinned_and_has_no_profile_only_edges(self):
        from unittest.mock import patch
        import shutil
        from scripts.lib import vendor

        with TemporaryDirectory() as tmp:
            root = Path(tmp).resolve()
            common = root / "common/src"
            stage = root / "rc/.import.fixture/src"
            pkg = stage / "foo"
            pkg.mkdir(parents=True)
            xml = pkg / "package.xml"
            xml.write_text("<package><name>foo</name></package>")
            (root / "vendor-packages-rc.tsv").write_text("foo\tfoo\nprivate_lib\tprivate_lib\n")
            (root / "vendor-packages.tsv").write_text("foo\tfoo\n")
            lock = root / "vendor-common.tsv"
            lock.write_text("foo\t" + vendor.fingerprint(pkg) + "\n")
            with patch.object(vendor, "DEPS", root):
                vendor.split(stage, common)
                self.assertFalse(pkg.exists())
                self.assertEqual(vendor.check_common(common), ["foo"])
                shutil.copytree(common / "foo", pkg)
                xml.write_text("<package><depend>private_lib</depend></package>")
                with self.assertRaisesRegex(ValueError, "changed"):
                    vendor.split(stage, common)
                self.assertTrue(pkg.exists())
                self.assertEqual(vendor.check_common(common), ["foo"])
                lock.write_text("foo\t" + vendor.fingerprint(pkg) + "\n")
                with self.assertRaisesRegex(ValueError, "private packages"):
                    vendor.check_common(stage)
                with self.assertRaisesRegex(ValueError, "private import stage"):
                    vendor.split(common, common)

    def test_workspace_profiles_are_independent_and_not_delivered(self):
        import subprocess
        from autoracer.source import ROOT
        self.assertFalse(any(f.startswith((".workspace/", "vendor_ws/", "vendor_ws_full/")) for f in FILES))
        for profile in ("rc", "full"):
            env = {"PATH": "/usr/bin:/bin"}
            result = subprocess.run(["bash", "-euc", """
                source scripts/lib/workspace.bash
                autoracer_select_workspace "$PWD" "$1"
                [[ "$AUTORACER_PRODUCT_WS" == "$PWD/.workspace/$1/product" ]]
                [[ "$AUTORACER_COMMON_WS" == "$PWD/.workspace/common" ]]
                [[ "$AUTORACER_VENDOR_WS" == "$PWD/.workspace/$1" ]]
                if autoracer_select_workspace "$PWD" "$2"; then exit 11; fi
            """, "check", profile, "full" if profile == "rc" else "rc"], cwd=ROOT,
                env=env, capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertIn("Foreign product", result.stderr)
            result = subprocess.run(["bash", "-c", "source scripts/ros_env.sh"], cwd=ROOT,
                                    env=dict(env, AUTORACER_PROFILE=profile, AUTORACER_SOURCE_VENDOR_SETUP="false"),
                                    capture_output=True, text=True)
            self.assertNotEqual(result.returncode, 0)
            self.assertIn("Product requires vendor dependencies", result.stderr)
        for key, bad in (("AUTORACER_VENDOR_WS", "vendor_ws"),
                         ("AUTORACER_PRODUCT_WS", ".workspace/full/product"),
                         ("CPATH", ".workspace/full/ros-deps/usr/include"),
                         ("CMAKE_PREFIX_PATH", ".workspace/rc/../full/ros-deps"),
                         ("LIBRARY_PATH", ".workspace/full/install/fixposition_driver_lib/lib"),
                         ("AMENT_PREFIX_PATH", ".workspace/full/install/nebula_hesai")):
            result = subprocess.run(["bash", "-c", "source scripts/ros_env.sh"], cwd=ROOT,
                                    env={"PATH": "/usr/bin:/bin", key: str(ROOT / bad)},
                                    capture_output=True, text=True)
            self.assertNotEqual(result.returncode, 0)
            self.assertIn("Foreign product", result.stderr)
        result = subprocess.run(["bash", "-c", "source scripts/ros_env.sh"], cwd=ROOT,
                                env={"PATH": "/usr/bin:/bin", "AUTORACER_BUILD_SHARED": "true",
                                     "CPATH": f"::{ROOT}/.workspace/rc/install/include:"},
                                capture_output=True, text=True)
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("Foreign product overlay in CPATH", result.stderr)
        self.assertNotIn("realpath:", result.stderr)
        with TemporaryDirectory() as temp:
            workspace = Path(temp) / ".workspace"
            (workspace / "rc").mkdir(parents=True)
            (workspace / "full/install").mkdir(parents=True)
            (workspace / "rc/install").symlink_to("../full/install")
            result = subprocess.run(["bash", "-c", """
                source scripts/lib/workspace.bash
                autoracer_select_workspace "$1" rc
            """, "check", temp], cwd=ROOT, env=env, capture_output=True, text=True)
            self.assertNotEqual(result.returncode, 0)
            self.assertIn("Linked workspace component", result.stderr)

    def test_dependency_and_product_prefixes_cannot_be_swapped(self):
        from scripts.lib import vendor

        self.assertEqual([len(vendor.products(k)) for k in ("rc", "full")], [10, 17])
        for name, private in (("rc", 16), ("full", 23)):
            shared, selected = vendor.layers(name)
            self.assertEqual(len(shared), 76)
            self.assertEqual(len(selected), private)
            self.assertTrue(set(shared).isdisjoint(selected))
        with TemporaryDirectory() as temp:
            root = Path(temp).resolve()
            prefix = root / "rc/install"
            marker = prefix / "pkg/share/colcon-core/packages/pkg"
            marker.parent.mkdir(parents=True)
            marker.touch()
            vendor.check_install(prefix, {"pkg"})
            library = prefix / "pkg/lib/libpkg.so"
            library.parent.mkdir()
            library.touch()
            with self.assertRaisesRegex(ValueError, "Empty or missing library"):
                vendor.check_install(prefix, {"pkg"})
            library.write_bytes(b"fixture")
            vendor.check_install(prefix, {"pkg"})
            saved = root / "full"
            (prefix / "pkg").rename(saved)
            with self.assertRaises(ValueError):
                vendor.check_install(prefix, {"pkg"})
            (prefix / "pkg").symlink_to(saved)
            with self.assertRaises(ValueError):
                vendor.check_install(prefix, {"pkg"})
            with self.assertRaises(ValueError):
                vendor.check_sources(prefix, {"pkg": "pkg"})
