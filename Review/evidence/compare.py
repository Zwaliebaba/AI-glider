"""From a board copy containing regenerated files in regen/, compare the archived plots."""
from zipfile import ZipFile
from pathlib import Path
import re
def normal(data):
    data = re.sub(rb'10\.0\.9\+1', b'10.0.9', data)
    return re.sub(rb'20\d\d-\d\d-\d\d[T ]\d\d:\d\d:\d\d(?:[+]00:00)?', b'UTC', data)
with ZipFile('gerbers.zip') as z:
    for name in sorted(z.namelist()):
        a, b = z.read(name), (Path('regen')/name).read_bytes()
        assert normal(a)==normal(b), name
        print(name, 'match after UTC and tool version normalization')
