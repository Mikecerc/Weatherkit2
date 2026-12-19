"""Build the WeatherKit little-endian tile archive (WKT1)."""
import argparse
import io
import os
import struct
import tempfile
import urllib.request
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
from PIL import Image, ImageFilter

BOUNDS = (41.6, 48.4, -90.5, -82.3)
SIDE = 1024


def download(url):
    for retry in range(4):
        try:
            with urllib.request.urlopen(url, timeout=45) as response:
                return response.read()
        except OSError:
            if retry == 3:
                raise
            time.sleep(2**retry)


def usgs(bounds):
    """Mosaic cached Web Mercator tiles, then resample to geographic archive rows."""
    south, north, west, east = bounds
    level = 8
    world = 256 * (1 << level)
    x = (np.linspace(west, east, SIDE, endpoint=False) + (east-west)/(2*SIDE) + 180) * world / 360
    lat = np.linspace(north, south, SIDE, endpoint=False) - (north-south)/(2*SIDE)
    y = (1 - np.arcsinh(np.tan(np.radians(lat))) / np.pi) * world / 2
    x0, x1 = int(x.min())//256, int(x.max()+1)//256
    y0, y1 = int(y.min())//256, int(y.max()+1)//256
    canvas = Image.new("L", ((x1-x0+1)*256, (y1-y0+1)*256))
    base = "https://basemap.nationalmap.gov/arcgis/rest/services/USGSShadedReliefOnly/MapServer/tile"

    def read_tile(pos):
        col, row = pos
        url = f"{base}/{level}/{row}/{col}"
        tile = Image.open(io.BytesIO(download(url))).convert("L")
        if tile.size != (256, 256):
            raise ValueError(f"Unexpected tile dimensions at {url}")
        return pos, tile

    positions = [(col,row) for row in range(y0,y1+1) for col in range(x0,x1+1)]
    with ThreadPoolExecutor(max_workers=4) as pool:
        for (col,row), tile in pool.map(read_tile, positions):
            canvas.paste(tile, ((col-x0)*256,(row-y0)*256))
    pixels = np.asarray(canvas)
    x = np.clip(x-x0*256-.5, 0, canvas.width-1.001)
    y = np.clip(y-y0*256-.5, 0, canvas.height-1.001)
    ix, iy = x.astype(int), y.astype(int)
    result = np.empty((SIDE,SIDE), dtype=np.uint8)
    for row,j in enumerate(iy):
        top = pixels[j,ix]*(1-(x-ix))+pixels[j,ix+1]*(x-ix)
        bottom = pixels[j+1,ix]*(1-(x-ix))+pixels[j+1,ix+1]*(x-ix)
        # The service uses near-white across flat terrain. Keep those plains
        # charcoal so contour ink, roads, and station symbols retain contrast.
        luminance = top*(1-(y[row]-j))+bottom*(y[row]-j)
        result[row] = np.clip(76 - 3.5*(254-luminance), 16, 86)
    return Image.fromarray(result).filter(ImageFilter.GaussianBlur(.8))


def terrain(bounds, fetch):
    if fetch:
        return usgs(bounds)
    from topography import synthetic, water_mask, water
    h = synthetic((SIDE,SIDE))
    dy, dx = np.gradient(h)
    shade = np.clip(64 + 4.5*(dy-dx), 20, 120)
    if bounds == BOUNDS:
        mask = Image.fromarray(water_mask(h.shape,water()).astype("uint8")*255)
        weight = np.asarray(mask.filter(ImageFilter.GaussianBlur(SIDE/160)))/255.
        shade = shade*(1-weight) + 40*weight
    return Image.fromarray(shade.astype("uint8")).filter(ImageFilter.GaussianBlur(2))


def lz4_block(src):
    """Raw LZ4 block. Leave five final literals and the last twelve bytes unmatched."""
    out, table = bytearray(), {}
    def length(n):
        while n >= 255:
            out.append(255)
            n -= 255
        out.append(n)
    anchor = i = 0
    while i <= len(src)-12:
        key = src[i:i+4]
        prev = table.get(key)
        table[key] = i
        if prev is None:
            i += 1
            continue
        end = i+4
        while end < len(src)-5 and src[end] == src[prev+end-i]:
            end += 1
        literals, match = i-anchor, end-i-4
        out.append((min(literals,15)<<4) | min(match,15))
        if literals >= 15: length(literals-15)
        out.extend(src[anchor:i])
        out.extend(struct.pack("<H",i-prev))
        if match >= 15: length(match-15)
        anchor = i = end
    tail = len(src)-anchor
    out.append(min(tail,15)<<4)
    if tail >= 15: length(tail-15)
    out.extend(src[anchor:])
    return out


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument("--procedural", action="store_true")
    modes.add_argument("--fetch-usgs", action="store_true")
    modes.add_argument("--input", type=Path)
    parser.add_argument("--bounds", default=",".join(map(str, BOUNDS)))
    parser.add_argument("--output", type=Path, default=Path(__file__).resolve().parents[1]/"sim/data/tiles.pak")
    parser.add_argument("--format",choices=("jpeg","i4-lz4"),default="i4-lz4")
    parser.add_argument("--max-zoom", type=int, choices=range(5), default=2)
    parser.add_argument("--regional-boundary", type=Path,
                        help="Build southeast Michigan detail using the Census 500k states ZIP.")
    parser.add_argument("--dem-cache", type=Path, default=Path(".build/dem"))
    args = parser.parse_args()
    global SIDE
    SIDE = 256 << args.max_zoom
    depth = args.max_zoom+1
    bounds = tuple(map(float, args.bounds.split(",")))
    if len(bounds)!=4 or not (-90 <= bounds[0]<bounds[1]<=90 and -180<=bounds[2]<bounds[3]<=180):
        parser.error("invalid south,north,west,east bounds")
    img = Image.open(args.input).convert("L") if args.input else terrain(bounds, args.fetch_usgs)
    regional_depth = depth
    polygons = None
    if args.regional_boundary:
        if bounds != BOUNDS or args.max_zoom != 2 or not (args.fetch_usgs or args.input):
            parser.error("regional detail requires the Michigan bounds, overview depth 2 and a measured overview")
        from regional_map import DETAIL_LEVEL, MASK_GRAY, detail_tiles, land_mask, michigan_land
        polygons = michigan_land(args.regional_boundary)
        img = img.resize((SIDE, SIDE), Image.Resampling.LANCZOS)
        img = Image.composite(img, Image.new("L", img.size, MASK_GRAY),
                              land_mask(polygons, bounds, img.size))
        regional_depth = DETAIL_LEVEL + 1
    threshold = np.array([[0,8,2,10],[12,4,14,6],[3,11,1,9],[15,7,13,5]])
    dither = np.tile((threshold+.5)/16, (64,64))
    blocks = []

    def append(z, x, y, tile):
        if args.format == "jpeg":
            buf = io.BytesIO()
            tile.save(buf, "JPEG", quality=88, progressive=False)
            blob = buf.getvalue()
        else:
            levels = np.clip(np.floor((np.asarray(tile, dtype=float)-12)/12+dither),
                             0, 15).astype("uint8").ravel()
            blob = lz4_block(((levels[::2] << 4) | levels[1::2]).tobytes())
        blocks.append((z, x, y, blob))

    # Fetch regional elevation before encoding the overview so source errors
    # leave the previous archive intact.
    if polygons is not None:
        for z, x, y, tile in detail_tiles(bounds, img, polygons, args.dem_cache, download):
            append(z, x, y, tile)
    for z in range(depth):
        n = 1 << z
        mip = img.resize((256*n, 256*n), Image.Resampling.LANCZOS)
        for y in range(n):
            for x in range(n):
                append(z, x, y, mip.crop((256*x, 256*y, 256*(x+1), 256*(y+1))))
    blocks.sort(key=lambda block: (block[0], block[2], block[1]))
    count = len(blocks)
    version = 3 if args.regional_boundary else 2
    header = struct.pack("<4sI4dIII", b"WKT1", version, *bounds, regional_depth,
                         count, int(args.format=="i4-lz4"))
    if version == 3:
        header += struct.pack("<I", depth)
    index, data = bytearray(), bytearray()
    start = len(header) + count * 16
    for z, x, y, blob in blocks:
        data.extend(bytes(-(start+len(data)) % 16))
        index.extend(struct.pack("<IHHII", z, x, y, start+len(data), len(blob)))
        data.extend(blob)
    archive = header + index + data
    if len(archive)>8*1024**2:
        parser.error("archive exceeds map_tiles partition")
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile(dir=args.output.parent, delete=False) as tmp:
        tmp.write(archive)
    try:
        os.replace(tmp.name, args.output)
    except PermissionError:
        parser.error(f"Close any simulator using {args.output} and check write permissions.")
    finally:
        Path(tmp.name).unlink(missing_ok=True)
    print(f"{args.output}: {count} {args.format} tiles, {len(archive):,} bytes")


if __name__ == "__main__":
    main()
