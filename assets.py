"""Cache pinned Gazebo Fuel models beside the project, independent of $HOME."""
from hashlib import sha256
from pathlib import Path
from urllib.request import urlretrieve
from zipfile import ZipFile

CACHE = Path(__file__).resolve().parent / '.cache'
MODELS = {
    'Depot': ('OpenRobotics', 6, '760ac4a94293a39aaf878243e927608bebdea006ea97e55d95264007548f07de'),
    'MiR100': ('OpenRobotics', 2, '9e73ce6503b9ad5af9facf02fde9c58b8e5f069f6d96a570f2d3bb92972541cf'),
    'Pallet_Rack': ('OpenRobotics', 1, 'e6ac1aa4e072915df1f39a2ef427f8816ac15b9da175f7ef8d3c41d427626b05'),
    'Cardboard%20box': ('OpenRobotics', 4, 'ff5c78194f17ef444e388dfff48e67dd38aeb058a7aef83ace56939096f6cbae'),
    'conveyor_block': ('Open-RMF', 4, 'ab6f108ba144bc076b26166619f27ec1af479a9d33e875a8ef61d3e418460a54'),
    'DeliveryRobotWithConveyor': ('Open-RMF', 2, '81d38dd4fb5a5b30fba87400db671a11da24e3a32d34e362bce2520ffcbbefa8'),
}


def prepare():
    CACHE.mkdir(exist_ok=True)
    for name, (owner, version, digest) in MODELS.items():
        folder = CACHE / name.replace('%20', '_')
        if (folder / '.version').is_file() and (folder / '.version').read_text() == digest:
            continue
        archive = CACHE / (name + '.zip')
        if not archive.is_file() or sha256(archive.read_bytes()).hexdigest() != digest.lower():
            print('Downloading', name, flush=True)
            url = f'https://fuel.gazebosim.org/1.0/{owner}/models/{name}/{version}/{name}.zip'
            urlretrieve(url, archive)
        if sha256(archive.read_bytes()).hexdigest() != digest.lower():
            raise RuntimeError(f'Unexpected Fuel archive checksum for {name}')
        with ZipFile(archive) as model:
            model.extractall(folder)
        (folder / '.version').write_text(digest)
