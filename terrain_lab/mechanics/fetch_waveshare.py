"""Download the vendor CAD used for this design and check its identity."""
from hashlib import sha256
from io import BytesIO
import json
from pathlib import Path
from tempfile import NamedTemporaryFile
from urllib.request import urlopen
from zipfile import ZipFile


MODEL_URL = 'https://files.waveshare.com/upload/b/b5/ROBOTIC_DOG_-STEP.zip'
MECHANICS = Path(__file__).resolve().parent


def main():
    dest = MECHANICS / 'Waveshare_12DOF.step'
    geometry = json.loads((MECHANICS.parent / 'lab/src/geometry.json').read_text())
    expected = geometry['source_sha256']
    if dest.exists():
        if sha256(dest.read_bytes()).hexdigest() != expected:
            raise SystemExit(f'Unexpected contents at {dest}. Move the file before retrying.')
        print(f'Verified existing {dest}')
        return
    with urlopen(MODEL_URL, timeout=40) as response, ZipFile(BytesIO(response.read())) as archive:
        model = archive.read('ROBOTIC DOG.step')
    if sha256(model).hexdigest() != expected:
        raise SystemExit('Waveshare STEP differs from the input recorded in geometry.json')
    with NamedTemporaryFile(dir=MECHANICS, delete=False) as tmp:
        tmp.write(model)
    Path(tmp.name).replace(dest)
    print(f'{dest}  SHA-256 {expected}')


if __name__ == '__main__':
    main()
