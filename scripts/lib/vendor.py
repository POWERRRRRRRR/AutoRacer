"""One immutable source tree for the exact packages shared by the two ROS builds."""
import argparse
import hashlib
from pathlib import Path
import shutil
import tempfile
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[2]
DEPS = ROOT / "dependencies"


def read_pairs(path):
    rows = {}
    for line in path.read_text().splitlines():
        key, value = line.split("\t")
        if key in rows or not key or not value or Path(value).is_absolute() or ".." in Path(value).parts:
            raise ValueError(f"Invalid dependency entry in {path}: {line}")
        rows[key] = value
    if not rows:
        raise ValueError(f"Empty dependency list: {path}")
    return rows


def packages(profile):
    name = "vendor-packages-rc.tsv" if profile == "rc" else "vendor-packages.tsv"
    return read_pairs(DEPS / name)


def fingerprint(directory):
    digest = hashlib.sha256()
    if not directory.is_dir() or directory.resolve() != directory:
        raise ValueError(f"Missing or linked dependency: {directory}")
    for item in sorted(directory.rglob("*")):
        if item.is_symlink():
            raise ValueError(f"Linked dependency input: {item}")
        if item.is_dir() or ("__pycache__" in item.parts and item.suffix == ".pyc"):
            continue
        digest.update(item.relative_to(directory).as_posix().encode() + b"\0")
        digest.update(bytes([bool(item.stat().st_mode & 0o111)]))
        digest.update(hashlib.sha256(item.read_bytes()).digest())
    return digest.hexdigest()


def dependencies(directory):
    return {element.text.strip() for element in ET.parse(directory / "package.xml").getroot()
            if element.tag.endswith("depend") and element.tag != "test_depend"}


def check_sources(source, required):
    """A combined package count would miss a private package moved under common."""
    if not source.is_dir() or source.resolve() != source:
        raise ValueError(f"Missing or linked dependency root: {source}")
    actual = {}
    for path in source.rglob("*"):
        if path.is_symlink():
            raise ValueError(f"Linked dependency input: {path}")
        if path.name == "package.xml":
            name = ET.parse(path).findtext("name")
            if name in actual:
                raise ValueError(f"Duplicate dependency: {name}")
            actual[name] = path.parent.relative_to(source).as_posix()
    if actual != required:
        raise ValueError(f"Dependency layout differs: {sorted(actual.items() ^ required.items())}")


def check_install(prefix, names):
    actual = {p.name for p in prefix.iterdir() if p.is_dir()}
    if actual != set(names):
        raise ValueError(f"Unexpected or missing installations: {sorted(actual ^ set(names))}")
    for name in names:
        path = prefix / name
        if path.resolve() != path or not (path / "share/colcon-core/packages" / name).is_file():
            raise ValueError(f"Missing or linked package prefix: {path}")
        # A linker interrupted after opening its output can leave a zero-byte
        # target that an incremental build considers up to date.
        for library in (path / "lib").glob("*.so*"):
            if not library.is_file() or library.stat().st_size == 0:
                raise ValueError(f"Empty or missing library, rebuild {name}: {library}")


def layers(profile):
    common = read_pairs(DEPS / "vendor-common.tsv")
    selected = packages(profile)
    return ({name: selected[name] for name in common},
            {name: rel for name, rel in selected.items() if name not in common})


def check_common(source):
    common = read_pairs(DEPS / "vendor-common.tsv")
    rc, full = packages("rc"), packages("full")
    for name, expected in common.items():
        if name not in rc or rc[name] != full.get(name):
            raise ValueError(f"Different dependency paths: {name}")
        base = source / rc[name]
        if base == source or base == source.parent:
            raise ValueError(f"Invalid package directory: {name}")
        if fingerprint(base) != expected:
            raise ValueError(f"Shared dependency changed: {name}")
        incompatible = dependencies(base) & ((rc.keys() | full.keys()) - common.keys())
        if incompatible:
            raise ValueError(f"{name} requires private packages: {sorted(incompatible)}")
    return [rc[name] for name in common]


def split(stage, shared):
    """The complete incoming tree was already patched and validated by the importer."""
    if (stage.resolve() != stage or stage.name != "src" or not stage.parent.name.startswith(".import.")
            or stage.parents[1].name not in ("rc", "full") or shared != stage.parents[2] / "common/src"
            or shared.resolve() != shared):
        raise ValueError("Expected a private import stage and its shared workspace")
    paths = check_common(stage)
    if shared.exists():
        check_common(shared)
        for rel in paths:
            shutil.rmtree(stage / rel)
    else:
        shared.parent.mkdir(exist_ok=True, parents=True)
        with tempfile.TemporaryDirectory(dir=shared.parent) as temp:
            tmp = Path(temp) / "src"
            for rel in paths:
                (tmp / rel).parent.mkdir(exist_ok=True, parents=True)
                (stage / rel).rename(tmp / rel)
            tmp.rename(shared)


def products(profile):
    groups = ["core", "platform/rc"]
    if profile == "full":
        groups.append("platform/hooke2")
    return {p.parent.name for group in groups for p in (ROOT / "src" / group).glob("*/package.xml")}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("profile", choices=("rc", "full"))
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--split-stage", type=Path)
    mode.add_argument("--installed", choices=("true", "false"), metavar="WITH_PRODUCT")
    args = parser.parse_args()
    base = ROOT / ".workspace"
    shared, private = base / "common", base / args.profile
    common_packages, selected = layers(args.profile)
    if args.installed:
        check_install(shared / "install", common_packages)
        check_install(private / "install", selected)
        if args.installed == "true":
            check_install(private / "product/install", products(args.profile))
    elif args.split_stage:
        check_sources(args.split_stage, packages(args.profile))
        split(args.split_stage, shared / "src")
    else:
        check_common(shared / "src")
        check_sources(shared / "src", common_packages)
        check_sources(private / "src", selected)


if __name__ == "__main__":
    try:
        main()
    except (ValueError, OSError, KeyError, ET.ParseError) as problem:
        raise SystemExit(f"Invalid vendor workspace: {problem}") from None
