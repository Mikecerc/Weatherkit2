"""Source coverage for the offline southeast Michigan detail."""
import io
import json
import math
from pathlib import Path
from urllib.parse import urlencode
from zipfile import ZipFile

import numpy as np
from PIL import Image, ImageDraw

from topography import DEM

DETAIL = (42.15, 43.60, -84.28, -82.85)
KETTERING = (43.0125, -83.7125)
DETAIL_LEVEL = 6
TILE = 256
MASK_GRAY = 24


def michigan_land(path):
    import shapefile

    with ZipFile(path) as boundary:
        def member(extension):
            name = next(name for name in boundary.namelist() if name.endswith(extension))
            return io.BytesIO(boundary.read(name))

        with shapefile.Reader(shp=member(".shp"), dbf=member(".dbf")) as reader:
            shape = next(row.shape for row in reader.iterShapeRecords()
                         if row.record["STATEFP"] == "26")
    geometry = shape.__geo_interface__
    return ([geometry["coordinates"]] if geometry["type"] == "Polygon"
            else geometry["coordinates"])


def land_mask(polygons, bounds, size):
    south, north, west, east = bounds
    width, height = size
    def project(ring):
        return [((lon - west) * width / (east - west) - .5,
                 (north - lat) * height / (north - south) - .5) for lon, lat in ring]

    image = Image.new("1", size)
    draw = ImageDraw.Draw(image)
    for exterior, *holes in polygons:
        draw.polygon(project(exterior), fill=1)
        for hole in holes:
            draw.polygon(project(hole), fill=0)
    return image


def detail_tiles(bounds, overview, polygons, cache, fetch):
    """Yield rows of sparse detail tiles, downsampled from a single aligned DEM."""
    south, north, west, east = bounds
    ds, dn, dw, de = DETAIL
    side = TILE << DETAIL_LEVEL
    dx, dy = (east - west) / side, (north - south) / side
    left, right = (dw - west) / dx, (de - west) / dx
    top, bottom = (north - dn) / dy, (north - ds) / dy
    x0, y0 = math.floor(left / TILE) - 1, math.floor(top / TILE) - 1
    x1, y1 = math.ceil(right / TILE) + 1, math.ceil(bottom / TILE) + 1
    box = x0 * TILE, y0 * TILE, x1 * TILE, y1 * TILE
    width, height = box[2] - box[0], box[3] - box[1]
    region = (north - box[3] * dy, north - box[1] * dy,
              west + box[0] * dx, west + box[2] * dx)
    dem = fetch_dem(region, (width, height), cache, fetch)
    land = land_mask(polygons, region, (width, height))
    valid = np.isfinite(dem) & (dem > -100) & (dem < 1000)
    if valid[np.asarray(land)].mean() < .98:
        raise ValueError("3DEP detail is missing over Michigan land")
    dem = np.where(valid, dem, 176)
    cy, cx = np.gradient(dem)
    slope_x = cx / (dx * 111195 * math.cos(math.radians((ds + dn) / 2)))
    slope_y = cy / (dy * 111195)
    detail = np.clip(69 + 260 * (slope_y + slope_x) / np.sqrt(1 + slope_x**2 + slope_y**2),
                     24, 105)
    x = np.arange(box[0], box[2]) + .5
    y = np.arange(box[1], box[3]) + .5
    fx = np.clip(np.minimum(x - left, right - x) / TILE + 1, 0, 1)
    fy = np.clip(np.minimum(y - top, bottom - y) / TILE + 1, 0, 1)
    weight = fy[:, None] * fx
    overview_box = tuple(edge * overview.width / side for edge in box)
    background = np.asarray(overview.resize((width, height), Image.Resampling.BILINEAR,
                                           box=overview_box))
    shade = Image.fromarray(np.where(land, detail * weight + background * (1 - weight),
                                    MASK_GRAY).astype(np.uint8))
    # Resample every tile from the same image to keep the pixel centers aligned.
    for level in range(3, DETAIL_LEVEL + 1):
        step = TILE << (DETAIL_LEVEL - level)
        for row in range(box[1] // step, math.ceil(box[3] / step)):
            for col in range(box[0] // step, math.ceil(box[2] / step)):
                x, y = col * step, row * step
                tile_bounds = (north - (y + step) * dy, north - y * dy,
                               west + x * dx, west + (x + step) * dx)
                if land_mask(polygons, tile_bounds, (TILE, TILE)).getbbox() is None:
                    continue
                crop = (x - box[0], y - box[1], x + step - box[0], y + step - box[1])
                if crop[0] >= 0 and crop[1] >= 0 and crop[2] <= width and crop[3] <= height:
                    tile = shade.resize((TILE, TILE), Image.Resampling.BILINEAR, box=crop)
                else:
                    # Boundary tiles extend beyond the detailed raster. Start with
                    # the statewide image and composite the aligned portion in it.
                    coarse = tuple(v * overview.width / side for v in (x, y, x + step, y + step))
                    source = overview.resize((step, step), Image.Resampling.BILINEAR, box=coarse)
                    source.paste(shade, (-crop[0], -crop[1]))
                    tile = source.resize((TILE, TILE), Image.Resampling.BILINEAR)
                yield level, col, row, tile


def fetch_dem(bounds, size, cache, fetch):
    from concurrent.futures import ThreadPoolExecutor

    south, north, west, east = bounds
    width, height = size
    chunk = 1024
    result = np.empty((height, width), dtype=np.float32)
    positions = [(x, y) for y in range(0, height, chunk) for x in range(0, width, chunk)]
    dx, dy = (east - west) / width, (north - south) / height

    def download(pos):
        x, y = pos
        w, h = min(chunk, width - x), min(chunk, height - y)
        bbox = west + x * dx, north - (y + h) * dy, west + (x + w) * dx, north - y * dy
        params = urlencode(dict(bbox=",".join(map(str, bbox)), bboxSR=4326, imageSR=4326,
                                size=f"{w},{h}", adjustAspectRatio="false", format="tiff",
                                renderingRule=json.dumps({"rasterFunction": "None"}),
                                pixelType="F32", interpolation="RSP_BilinearInterpolation",
                                noData=-9999, f="image"))
        path = Path(cache) / f"regional-3dep-v1-{x}-{y}.tif"
        data = path.read_bytes() if path.exists() else fetch(DEM + "?" + params)
        with Image.open(io.BytesIO(data)) as image:
            if image.mode != "F" or image.size != (w, h):
                raise ValueError(f"Unexpected 3DEP response for {bbox}")
            samples = np.array(image)
        if not path.exists():
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_bytes(data)
        return x, y, samples

    with ThreadPoolExecutor(max_workers=6) as pool:
        for x, y, samples in pool.map(download, positions):
            result[y:y + samples.shape[0], x:x + samples.shape[1]] = samples
    return result
