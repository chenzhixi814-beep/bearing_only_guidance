"""Reserved identity conflicts and idempotent external registration."""
from pathlib import Path
import pytest
from install_custom_airframe import install, NAME, RELATIVE


def test_install_and_conflicts(tmp_path):
    px4 = tmp_path/'px4'
    directory = px4/RELATIVE; directory.mkdir(parents=True)
    cmake = directory/'CMakeLists.txt'
    original = 'px4_add_romfs_files(\n\t# [22000, 22999] Reserve for custom models\n)\n# unrelated change\n'
    cmake.write_text(original)
    source = tmp_path/NAME; source.write_text('known airframe\n')
    backups = tmp_path/'data/backups'
    assert not install(px4, source, backups)
    assert not install(px4, source, backups, apply=True)
    assert next(backups.glob('*/CMakeLists.txt')).read_text() == original
    assert install(px4, source, backups, apply=True)
    assert cmake.read_text().count(NAME) == 1
    assert '# unrelated change' in cmake.read_text()
    (directory/NAME).write_text('unknown')
    with pytest.raises(ValueError, match='conflict'): install(px4, source, backups, apply=True)
    (directory/NAME).unlink(); (directory/'22000_gz_other').touch()
    with pytest.raises(ValueError, match='conflict'): install(px4, source, backups, apply=True)
