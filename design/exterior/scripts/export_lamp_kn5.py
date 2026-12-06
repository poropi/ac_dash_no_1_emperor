"""ゲーム側のツールと外装の材質表を使い、試走用の主 KN5 と LOD をまとめる。"""
from pathlib import Path
from tempfile import TemporaryDirectory
from zipfile import ZIP_DEFLATED, ZipFile
import os
import shutil
import subprocess
import sys

OUT = Path(__file__).resolve().parents[1]
TOOLS = OUT.parents[1] / 'tools'
sys.dont_write_bytecode = True
sys.path.insert(0, str(TOOLS))
import kn5io
import lights
import textures


def export():
    blender = '/opt/homebrew/bin/blender'
    model = OUT / 'dash_emperor_exterior.blend'
    materials = OUT / 'kn5_materials'
    with TemporaryDirectory(dir=OUT) as folder:
        work = Path(folder)
        tex = work / 'textures'
        prepared = work / 'prepared.blend'
        main = work / 'dash_emperor.kn5'
        env = dict(os.environ, TMPDIR=folder, PYTHONDONTWRITEBYTECODE='1')

        def run(blend, script, *args):
            subprocess.run([blender, '-b', '--factory-startup', blend, '--python-exit-code', '1',
                            '--python', TOOLS / script, '--', *args], env=env, check=True)

        run(model, 'prepare_blend.py', '--out', prepared, '--tex-dir', tex)
        textures.make_default_textures(tex)
        textures.write_paint(tex / 'paint_livery.png', tex / 'paint.dds', (2048, 2048))
        for image in materials.glob('*.dds'):
            shutil.copyfile(image, tex / image.name)
        run(prepared, 'blend_to_kn5.py', '--materials', materials / 'materials.json',
            '--tex-dir', tex, '--out', main)
        run(prepared, 'lods.py', '--materials', materials / 'materials.json', '--out', work)
        exported = kn5io.read(main)
        errors = lights.problems(lights.lights_ini(), lights.ext_config_for(main), exported)
        if errors:
            raise ValueError(errors)
        files = [main, *(work / f'dash_emperor_lod_{level}.kn5' for level in 'bcd')]
        archive = work / 'kn5_04e.zip'
        with ZipFile(archive, 'w', compression=ZIP_DEFLATED) as package:
            for file in files:
                package.write(file, file.name)
        archive.replace(OUT / archive.name)


if __name__ == '__main__':
    export()
