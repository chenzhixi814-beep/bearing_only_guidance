"""Installed-artifact provenance regression tests; no ROS process is started."""
import hashlib
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'scripts'))
import environment_manifest
from environment_manifest import _default_prefix, _installed_artifacts


def digest(data):
    return hashlib.sha256(data).hexdigest()


def two_libraries(tmp_path):
    prefix = tmp_path/'install'
    (prefix/'lib').mkdir(parents=True)
    truth = prefix/'lib/libguidance_truth_system.so'
    drag = prefix/'lib/libguidance_quadratic_drag.so'
    truth.write_bytes(b'truth-plugin')
    drag.write_bytes(b'drag-plugin')
    record = {'build_artifacts': {'sha256': {
        'lib/libguidance_truth_system.so': digest(b'truth-plugin'),
        'lib/libguidance_quadratic_drag.so': digest(b'drag-plugin')}}}
    return prefix, record


def test_each_library_resolves_by_relative_path(tmp_path):
    prefix, record = two_libraries(tmp_path)
    installed = _installed_artifacts(prefix, tmp_path/'share', record)
    truth = installed['lib/libguidance_truth_system.so']
    drag = installed['lib/libguidance_quadratic_drag.so']
    assert truth['path'] == str(prefix/'lib/libguidance_truth_system.so')
    assert drag['path'] == str(prefix/'lib/libguidance_quadratic_drag.so')
    assert truth['matches_build'] is True
    assert drag['matches_build'] is True


def test_missing_drag_library_is_unknown_not_false_match(tmp_path):
    prefix, record = two_libraries(tmp_path)
    (prefix/'lib/libguidance_quadratic_drag.so').unlink()
    installed = _installed_artifacts(prefix, tmp_path/'share', record)
    drag = installed['lib/libguidance_quadratic_drag.so']
    assert drag['path'] is None
    assert drag['matches_build'] is None
    assert drag['unknown_reason']
    assert installed['lib/libguidance_truth_system.so']['matches_build'] is True


def test_package_relative_artifact_uses_package_share(tmp_path):
    package_share = tmp_path/'share/bearing_only_guidance_sim'
    (package_share/'config').mkdir(parents=True)
    (package_share/'config/foo.yaml').write_text('value: 1\n')
    record = {'build_artifacts': {'sha256': {
        'bearing_only_guidance_sim/config/foo.yaml': digest(b'value: 1\n')}}}
    installed = _installed_artifacts(tmp_path/'install', package_share, record)
    item = installed['bearing_only_guidance_sim/config/foo.yaml']
    assert item['path'] == str(package_share/'config/foo.yaml')
    assert item['matches_build'] is True


def test_default_prefix_uses_share_layout(tmp_path):
    package_share = tmp_path/'install/share/bearing_only_guidance_sim'
    assert _default_prefix(package_share) == tmp_path/'install'


def test_default_prefix_uses_ament_for_source_tree(tmp_path, monkeypatch):
    import ament_index_python.packages as packages
    monkeypatch.setattr(packages, 'get_package_prefix', lambda name: str(tmp_path/'ament_install'))
    package_share = tmp_path/'src/bearing_only_guidance/bearing_only_guidance_sim'
    assert _default_prefix(package_share) == tmp_path/'ament_install'


def test_default_prefix_is_none_when_ament_unavailable(tmp_path, monkeypatch):
    import ament_index_python.packages as packages
    def unavailable(name):
        raise LookupError(name)
    monkeypatch.setattr(packages, 'get_package_prefix', unavailable)
    package_share = tmp_path/'src/bearing_only_guidance/bearing_only_guidance_sim'
    assert _default_prefix(package_share) is None


def test_patch_list_includes_airborne_handover():
    assert ('px4-airborne-handover.patch', '') in environment_manifest.PATCHES


def test_check_patches_checks_airborne_handover(tmp_path, monkeypatch):
    calls = []
    monkeypatch.setattr(environment_manifest, 'capture', lambda *a, **k: {})
    monkeypatch.setattr(environment_manifest, '_default_prefix', lambda _path: tmp_path)

    def fake_command(args, cwd=None):
        calls.append((args, cwd))
        return {'returncode': 1, 'stdout': '', 'stderr': ''}

    monkeypatch.setattr(environment_manifest, 'command', fake_command)
    output = tmp_path/'check.json'
    monkeypatch.setattr(sys, 'argv', ['environment_manifest.py', str(tmp_path/'px4'),
        '--check-patches', str(tmp_path/'patches'), '--output', str(output)])
    assert environment_manifest.main() == 1
    pn = [call for call in calls if 'px4-airborne-handover.patch' in str(call[0])]
    assert pn and all(Path(call[1]) == tmp_path/'px4' for call in pn)
    assert output.is_file()


def test_cli_errors_when_prefix_cannot_be_determined(tmp_path, monkeypatch):
    monkeypatch.setattr(environment_manifest, '_default_prefix', lambda _path: None)
    monkeypatch.setattr(sys, 'argv', ['environment_manifest.py', str(tmp_path/'px4')])
    with pytest.raises(SystemExit):
        environment_manifest.main()
