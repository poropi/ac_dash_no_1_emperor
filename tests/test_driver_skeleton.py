"""運転手の骨組みの定義（tools/driver_skeleton.py）の形の検査。"""
from tools.driver_skeleton import BONES, HEAD_MESHES, SKINNED_MESHES, NECK_SOURCE


def test_bone_count_matches_kunos_driver():
    assert len(BONES) == 56


def test_bone_names_unique_and_parents_come_first():
    seen = set()
    for name, parent in BONES:
        assert name not in seen
        assert parent is None or parent in seen
        seen.add(name)
    assert BONES[0] == ("DRIVER:DRIVER", None)


def test_mesh_names_for_racer():
    assert HEAD_MESHES == ("DRIVER:HELMET", "DRIVER:VISOR")
    assert SKINNED_MESHES == ("DRIVER:BODY", "DRIVER:GLOVES")
    assert NECK_SOURCE in SKINNED_MESHES
    assert not set(HEAD_MESHES) & {n for n, _ in BONES}
