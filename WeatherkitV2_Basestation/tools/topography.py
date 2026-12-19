"""Michigan terrain in geographic coordinates. Raster rows and contour UVs run south."""
import gzip
import io
import json
import time
from urllib.error import URLError
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from urllib.parse import urlencode
from urllib.request import urlopen

import contourpy
import numpy as np
from PIL import Image, ImageDraw

BOUNDS = (41.6, 48.4, -90.5, -82.3)
WATER = Path(__file__).with_name("michigan_water.json.gz")
DEM = "https://elevation.nationalmap.gov/arcgis/rest/services/3DEPElevation/ImageServer/exportImage"


def water():
    with gzip.open(WATER, "rt") as f:
        return json.load(f)


def water_mask(shape, polygons):
    h, w = shape
    mask = Image.new("L", (w, h))
    draw = ImageDraw.Draw(mask)
    for _, rings in polygons:
        for i, ring in enumerate(rings):
            coords = [((lon+90.5)*w/8.2-.5, (48.4-lat)*h/6.8-.5) for lon, lat in ring]
            draw.polygon(coords, fill=0 if i else 255)
    return np.asarray(mask) != 0


def synthetic(shape):
    h, w = shape
    y, x = np.ogrid[:h, :w]
    x, y = (x+.5)/w, (y+.5)/h
    return (285 + 54*np.sin(31*x+2*np.sin(16*y)) + 38*np.cos(33*y+np.sin(25*x))
            + 14*np.sin(79*x+43*y) + 8*np.cos(73*y-35*x))


def usgs_dem(cache=None):
    # ~250 m sampling at 45N. Each export uses exact pixel edges in EPSG:4326.
    h, w = 3072, 2560
    dest = np.empty((h,w), dtype=np.float32)
    def fetch(pos):
        row, col = pos
        path = Path(cache)/f"3dep-v1-{row}-{col}.tif" if cache else None
        if path and path.exists():
            data = path.read_bytes()
        else:
            west = -90.5 + col*512*8.2/w
            north = 48.4 - row*512*6.8/h
            query = urlencode(dict(bbox=f"{west},{north-512*6.8/h},{west+512*8.2/w},{north}",
                bboxSR=4326,imageSR=4326,size="512,512",adjustAspectRatio="false",
                renderingRule=json.dumps({"rasterFunction":"None"}),format="tiff",pixelType="F32",
                interpolation="RSP_BilinearInterpolation",noData=-9999,f="image"))
            for attempt in range(6):
                try:
                    with urlopen(DEM+"?"+query, timeout=150) as r:
                        data = r.read()
                    break
                except (URLError, TimeoutError):
                    if attempt == 5: raise
                    time.sleep(2**attempt)
        with Image.open(io.BytesIO(data)) as img:
            if img.mode != "F" or img.size != (512,512):
                raise ValueError("3DEP export must be a 512-square float elevation grid")
            tile = np.array(img)
        if path and not path.exists():
            path.parent.mkdir(parents=True,exist_ok=True)
            path.write_bytes(data)
        return row, col, tile
    with ThreadPoolExecutor(max_workers=4) as pool:
        for row,col,tile in pool.map(fetch, np.ndindex(h//512,w//512)):
            dest[row*512:(row+1)*512,col*512:(col+1)*512] = tile
    dest[(dest < -100) | (dest > 1000)] = np.nan
    if np.isfinite(dest).mean() < .45:
        raise ValueError("3DEP returned insufficient Michigan coverage")
    return dest


def clipped_segments(ring):
    # Clip edges individually so the frame of the map never becomes a shoreline.
    current = []
    for (x,y),(xx,yy) in zip(ring,ring[1:]):
        dx, dy = xx-x, yy-y
        lo, hi = 0., 1.
        for p,q in ((-dx,x+90.5),(dx,-82.3-x),(-dy,y-41.6),(dy,48.4-y)):
            if p < 0: lo = max(lo,q/p)
            elif p > 0: hi = min(hi,q/p)
            elif q < 0: hi = -1
        if lo < hi:
            a,b = (x+lo*dx,y+lo*dy), (x+hi*dx,y+hi*dy)
            if not current: current.append(a)
            current.append(b)
        if hi < 1 and current:
            yield current
            current = []
    if current: yield current


def features(real, cache=None):
    from gen_vector_map import quant, simplify
    polygons = water()
    for cls, rings in polygons:
        for ring in rings:
            for path in clipped_segments(ring):
                yield 8+cls, (10,25)[cls], 0, [quant(*p) for p in path]
    z = usgs_dem(cache) if real else synthetic((768,768))
    z[water_mask(z.shape,polygons)] = np.nan
    h,w = z.shape
    cg = contourpy.contour_generator(x=(np.arange(w)+.5)*65535/w,
        y=(np.arange(h)+.5)*65535/h, z=z, line_type="Separate",corner_mask=False)
    for level in range(15, int(np.nanmax(z))+1, 15):
        major = level%45 == 0
        for path in cg.lines(level):
            # Remove sub-kilometre DEM speckles before simplifying the isoline.
            if np.ptp(path,axis=0).max() < (95 if major else 145): continue
            pts = simplify(np.rint(path).astype(int).tolist(), 8 if real else 2)
            if len(pts)>=2 and (len(pts)>3 or pts[0]!=pts[-1]):
                yield 10 if major else 11, 15 if major else 35, level, pts

