"""Check the additive M10.3 Simulink integration against the M9 snapshot."""
import argparse
import hashlib
from pathlib import Path
import xml.etree.ElementTree as ET
from zipfile import ZipFile


ROOT = "simulink/systems/system_root.xml"
SLX = "ProjectSimulink_V1.slx"
SCRIPT = "SAD53_MAIN_SCRIPT.m"
MANIFEST = Path("audit/SAD53_sources.sha256")
INIT = (
    b"\n%% PEGASUS-30K magnetometer parameters\n"
    b"addpath(fullfile(scriptFolder,'MAGNETOMETER'));\n"
    b"Sensors = SAD53_Mag_Init(Sensors);\n"
)
ADDED_EDGES = {
    ("IGRF14 field for Magnetometer", "1", "B_N column", "1"),
    ("B_N column", "1", "Magnetometer", "1"),
    ("Kinematics", "1", "Magnetometer", "2"),
    ("Magnetometer", "1", "B_M_meas", "1"),
    ("Magnetometer", "2", "Ideal field logging", "1"),
    ("Magnetometer", "3", "Mag_inRangeTruth", "1"),
    ("Magnetometer", "4", "Mag_available", "1"),
}


def read_manifest(path):
    return {name: digest for digest, name in
            (line.split("  ", 1) for line in path.read_text().splitlines())}


def verify_hashes(root, manifest):
    entries = read_manifest(manifest)
    for name, digest in entries.items():
        assert hashlib.sha256((root / name).read_bytes()).hexdigest() == digest, name
    print(f"SHA-256 PASS {len(entries)} entries: {manifest.name}")
    return entries


def blocks(root):
    return {block.attrib["Name"]: block for block in root.findall("Block")}


def edges(root):
    names = {block.attrib["SID"]: name for name, block in blocks(root).items()}
    wiring = set()
    for line in root.findall("Line"):
        sid, port = line.findtext('P[@Name="Src"]').split("#out:")
        for sink in line.findall('.//P[@Name="Dst"]'):
            target, target_port = sink.text.split("#in:")
            wiring.add((names[sid], port, names[target], target_port))
    return wiring


def check_slx(before, after):
    with ZipFile(before) as a, ZipFile(after) as b:
        assert set(a.namelist()) == set(b.namelist())
        changed = {n for n in a.namelist() if a.read(n) != b.read(n)}
        assert ROOT in changed
        assert changed <= {
            ROOT, "metadata/coreProperties.xml", "simulink/blockDiagram.json",
            "simulink/graphicalInterface.json",
        }, changed
        old_root, new_root = (ET.fromstring(z.read(ROOT)) for z in (a, b))
    old, new = blocks(old_root), blocks(new_root)
    for name, block in old.items():
        assert name in new and ET.tostring(block) == ET.tostring(new[name]), name
    added = {"IGRF14 field for Magnetometer", "B_N column", "Magnetometer",
             "B_M_meas", "Ideal field logging", "Mag_inRangeTruth", "Mag_available"}
    assert new.keys() - old.keys() == added
    old_wiring, new_wiring = edges(old_root), edges(new_root)
    assert old_wiring <= new_wiring and new_wiring - old_wiring == ADDED_EDGES
    for name in sorted(changed):
        print(f"SLX changed member: {name}")
    print(f"SLX PASS: {len(old)} original root blocks and {len(old_wiring)} original edges; "
          f"{len(added)} new blocks, {len(ADDED_EDGES)} new edges.")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("app", type=Path)
    parser.add_argument("pre", type=Path)
    args = parser.parse_args()
    app, pre = args.app, args.pre
    verify_hashes(pre, pre / "entrypoints.sha256")
    verify_hashes(app, pre / "incoming.sha256")
    verify_hashes(app, app / "audit/m10_2/SAD53_M10_2_sources.sha256")
    current = verify_hashes(app, app / MANIFEST)
    m9 = read_manifest(app / "audit/m9_integration/SAD53_M9_sources.sha256")
    for name in m9.keys() - {SLX, SCRIPT}:
        assert current[name] == m9[name], name
    assert (app / SCRIPT).read_bytes().replace(INIT, b"", 1) == (pre / SCRIPT).read_bytes()
    check_slx(pre / SLX, app / SLX)
    print("I09 PASS: incoming, bench, protected M9 sources and authorized entry-point diff.")


if __name__ == "__main__":
    main()
