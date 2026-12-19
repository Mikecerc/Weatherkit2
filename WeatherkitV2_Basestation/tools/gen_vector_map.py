"""Build a grid-indexed WKVM archive. Coordinates run east and south."""
import argparse
from collections import defaultdict
import json
import math
import os
import tempfile
from itertools import groupby
import struct
import urllib.request
from pathlib import Path
from urllib.parse import urlencode
from michigan import PLACES

BOUNDS = (41.6,48.4,-90.5,-82.3)
LIMIT = 1500000
DEFAULT = Path(__file__).resolve().parents[1]/"sim/data/vectors.pak"


def quant(lon, lat, bounds=BOUNDS):
    south, north, west, east = bounds
    return tuple(round(max(0,min(1,k))*65535)
                 for k in ((lon-west)/(east-west), (north-lat)/(north-south)))


def offline():
    import gzip
    with gzip.open(Path(__file__).with_name("michigan_routes.json.gz"),"rt") as f:
        for ref, points in json.load(f):
            cls = 0 if ref.startswith("I-") else 1 if ref.startswith("US") else 2
            yield cls, (10,18,25)[cls], ref, [tuple(p) for p in points]
    for i,line in enumerate(PLACES.splitlines()):
        name,lat,lon = line.split("|")
        cls = 0 if i < 6 else 1 if i < 19 else 2 if i < 38 else 3
        yield 4+cls, (10,20,40,32)[cls], name, [quant(float(lon),float(lat))]


def osm_feature(tags, coords, point):
    if not coords or not any(-90.5<=x<=-82.3 and 41.6<=y<=48.4 for x,y in coords):
        return
    if point:
        cls = {"city":0,"town":2}.get(tags.get("place"),3)
        name = tags.get("name")
        if name and (cls!=3 or tags.get("aeroway")=="aerodrome" or tags.get("tourism")=="attraction"):
            return 4+cls, (18,24,40,64)[cls], name, [quant(*coords[0])]
    elif tags.get("highway") in ("motorway","trunk","primary") and len(coords)>1:
        ref = tags.get("ref","").split(";")[0].replace(" ","-")
        cls = 0 if ref.startswith("I-") else 1 if ref.startswith("US-") else 2 if ref.startswith("M-") else 3
        return cls,(10,18,25,55)[cls],ref,[p for p,_ in groupby(quant(*c) for c in coords)]


def clipped_paths(coords, clip, bounds):
    path = []
    for start, end in zip(coords, coords[1:]):
        interval = clip(start, end)
        if interval is None:
            if len(path) > 1:
                yield path
            path = []
            continue
        first, last = interval
        a, b = (quant(start[0] + (end[0] - start[0]) * t,
                      start[1] + (end[1] - start[1]) * t, bounds) for t in (first, last))
        if not path or path[-1] != a:
            if len(path) > 1:
                yield path
            path = [a]
        if a != b:
            path.append(b)
    if len(path) > 1:
        yield path


def clip_rectangle(start, end, bounds):
    south, north, west, east = bounds
    first, last = 0., 1.
    for a, b, low, high in zip(start, end, (west, south), (east, north)):
        if a == b:
            if not low <= a <= high:
                return None
        else:
            x, y = sorted(((low - a) / (b - a), (high - a) / (b - a)))
            first, last = max(first, x), min(last, y)
    return (first, last) if first < last else None


def clip_circle(start, end, center, km):
    lat, lon = center
    lon_scale = 111.195 * math.cos(math.radians(lat))
    x, y = (start[0] - lon) * lon_scale, (start[1] - lat) * 111.195
    dx, dy = (end[0] - start[0]) * lon_scale, (end[1] - start[1]) * 111.195
    a, b, c = dx*dx + dy*dy, x*dx + y*dy, x*x + y*y - km*km
    discriminant = b*b - a*c
    if a == 0 or discriminant <= 0:
        return None
    root = math.sqrt(discriminant)
    first, last = max(0., (-b - root) / a), min(1., (-b + root) / a)
    return (first, last) if first < last else None


def osm(pbf, regional=None):
    if pbf:
        import osmium
        if regional is not None:
            from regional_map import DETAIL, KETTERING
            regional_kind = {
                "secondary": (12, 24), "tertiary": (12, 48),
                **dict.fromkeys(("residential", "unclassified", "living_street", "service"), (13, 64)),
                **dict.fromkeys(("footway", "path", "pedestrian", "steps", "cycleway"), (14, 128)),
            }
        major = ("motorway", "trunk", "primary")
        processor = osmium.FileProcessor(str(pbf)).with_locations()
        if regional is None:
            processor.with_filter(osmium.filter.KeyFilter("highway", "place", "aeroway", "tourism"))
        else:
            processor.with_filter(osmium.filter.TagFilter(
                *(("highway", highway) for highway in regional_kind)))
        for obj in processor:
            if obj.is_node():
                f = osm_feature(obj.tags,[(obj.location.lon,obj.location.lat)],True)
            elif obj.is_way():
                highway = obj.tags.get("highway")
                detail = regional_kind.get(highway) if regional is not None else None
                if highway not in major and detail is None:
                    continue
                coords = [(n.lon,n.lat) for n in obj.nodes if n.location.valid()]
                if detail:
                    kind, zoom = detail
                    if kind == 12:
                        clip = lambda a, b: clip_rectangle(a, b, DETAIL)
                    else:
                        clip = lambda a, b: clip_circle(a, b, KETTERING, 10 if kind == 13 else 2)
                    regional.extend((kind, zoom, 0, simplify(path, .5))
                                    for path in clipped_paths(coords, clip, DETAIL))
                    continue
                f = osm_feature(obj.tags, coords, False)
            else:
                continue
            if f: yield f
    else:
        query = ('[out:json][timeout:240];area["ISO3166-2"="US-MI"]->.mi;'
                 '(way(area.mi)["highway"~"^(motorway|trunk|primary)$"];'
                 'node(area.mi)["place"~"^(city|town)$"];node(area.mi)["aeroway"="aerodrome"];'
                 'node(area.mi)["tourism"="attraction"];);out tags geom;')
        req = urllib.request.Request("https://overpass-api.de/api/interpreter",urlencode({"data":query}).encode(),
                                     headers={"User-Agent":"WeatherKit-map-builder/2"})
        from urllib.error import HTTPError
        import time
        for attempt in range(4):
            try:
                with urllib.request.urlopen(req,timeout=300) as r:
                    response=json.load(r)
                break
            except HTTPError as err:
                if attempt==3 or err.code not in (429,502,503,504): raise
                time.sleep(3*2**attempt)
        if response.get("remark"): raise RuntimeError(response["remark"])
        for obj in response["elements"]:
            pt = obj["type"]=="node"
            coords = [(p["lon"],p["lat"]) for p in ([obj] if pt else obj["geometry"])]
            f = osm_feature(obj["tags"],coords,pt)
            if f: yield f


def simplify(pts, tolerance):
    if len(pts)<3: return pts
    keep = {0,len(pts)-1}
    stack = [(0,len(pts)-1)]
    while stack:
        i,j = stack.pop()
        ax,ay = pts[i]
        dx,dy = pts[j][0]-ax,pts[j][1]-ay
        norm = max(1,dx*dx+dy*dy)
        far,k = tolerance,-1
        for n in range(i+1,j):
            x,y = pts[n][0]-ax,pts[n][1]-ay
            t = max(0,min(1,(x*dx+y*dy)/norm))
            d = math.hypot(x-t*dx,y-t*dy)
            if d>far: far,k = d,n
        if k>=0:
            keep.add(k)
            stack.extend(((i,k),(k,j)))
    return [pts[i] for i in sorted(keep)]


def merge_ways(grouped):
    """Join ways of the same type through endpoints with two incident ways."""
    for key, ways in grouped.items():
        ends = defaultdict(set)
        for i, way in enumerate(ways):
            ends[way[0]].add(i)
            ends[way[-1]].add(i)
        pending = set(range(len(ways)))
        while pending:
            i = pending.pop()
            path = list(ways[i])
            for _ in range(2):
                while len(ends[path[-1]]) == 2:
                    options = ends[path[-1]] & pending
                    if len(options) != 1:
                        break
                    j = options.pop()
                    pending.remove(j)
                    way = ways[j]
                    path.extend(way[1:] if way[0] == path[-1] else way[-2::-1])
                path.reverse()
            yield (*key, path)


def priority_regional_paths(regional):
    from regional_map import DETAIL, KETTERING

    hubs = (KETTERING, (43.4195, -83.9508), (42.3314, -83.0458))
    windows = []
    for lat, lon in hubs:
        km_lon = 111.195 * math.cos(math.radians(lat))
        left, top = quant(lon - 14 / km_lon, lat + .126, DETAIL)
        right, bottom = quant(lon + 14 / km_lon, lat - .126, DETAIL)
        windows.append((left, top, right, bottom))
    for entry in regional:
        kind, zoom, _, path = entry
        if (kind, zoom) != (12, 48):
            yield entry
            continue
        xs, ys = zip(*path)
        if any(min(xs) <= right and max(xs) >= left and min(ys) <= bottom and max(ys) >= top
               for left, top, right, bottom in windows):
            yield entry


def pack(features,tolerance,topo=(), topo_tolerance=1, regional=()):
    cells = [[] for _ in range(256)]
    records, vertices, lines = bytearray(), bytearray(), bytearray()
    for cls,zoom,name,pts in sorted(features,key=lambda f:f[:3]):
        if cls<4 and tolerance is not None:
            pts = simplify(pts,tolerance*(1+cls*.4))
            if len(pts)<2: continue
        xs,ys = zip(*pts)
        box = min(xs),min(ys),max(xs),max(ys)
        idx = len(records)//48
        for y in range(box[1]>>12,(box[3]>>12)+1):
            for x in range(box[0]>>12,(box[2]>>12)+1):
                cells[y*16+x].append(idx)
        label = name.encode()[:31].decode(errors="ignore").encode()
        records.extend(struct.pack("<BBHI4H32s",cls,zoom,len(pts),len(vertices)//4,*box,label))
        vertices.extend(b"".join(struct.pack("<HH",*p) for p in pts))
    from itertools import chain
    if regional:
        from regional_map import DETAIL
        south, north, west, east = DETAIL
    for kind, zoom, elevation, path in chain(topo, regional):
        pts = simplify(path, topo_tolerance) if topo_tolerance > 1 and 10 <= kind <= 11 else path
        if len(pts)<2 or (len(pts)<4 and pts[0]==pts[-1]): continue
        # Bounded chunks keep small viewports from decoding statewide lines.
        for start in range(0,len(pts)-1,95):
            part = pts[start:start+96]
            if 12 <= kind <= 14:
                xs, ys = zip(*(quant(west + x * (east - west) / 65535,
                                     north - y * (north - south) / 65535) for x, y in part))
                box = max(0, min(xs)-1), max(0, min(ys)-1), min(65535, max(xs)+1), min(65535, max(ys)+1)
            else:
                xs, ys = zip(*part)
                box = min(xs), min(ys), max(xs), max(ys)
            idx = len(records)//48 + len(lines)//18
            for y in range(box[1]>>12,(box[3]>>12)+1):
                for x in range(box[0]>>12,(box[2]>>12)+1):
                    cells[y*16+x].append(idx)
            lines.extend(struct.pack("<BBHI4Hh",kind,zoom,len(part),len(vertices)//4,*box,elevation))
            vertices.extend(b"".join(struct.pack("<HH",*p) for p in part))
    indices,grid = bytearray(),bytearray()
    for c in cells:
        grid.extend(struct.pack("<II",len(indices)//4,len(c)))
        indices.extend(b"".join(struct.pack("<I",idx) for idx in c))
    version = 3 if regional else 2
    header = struct.pack("<4sI4dHHIIII",b"WKVM",version,*BOUNDS,16,16,len(records)//48,len(indices)//4,len(vertices)//4,len(lines)//18)
    if regional:
        header += struct.pack("<4d", *DETAIL)
    return header+grid+indices+records+lines+vertices


def compress_vertices(archive):
    """Wrap a WKVM v3 archive in LZ4 after delta-coding its vertex table."""
    from lz4.block import compress

    if len(archive) > 4 * 1024 * 1024:
        raise ValueError("vector archive exceeds the 4 MiB expanded limit")
    records, refs, points, lines = struct.unpack_from("<4I", archive, 44)
    start = 92 + 256 * 8 + refs * 4 + records * 48 + lines * 18
    stop = start + points * 4
    low = bytearray()
    high = bytearray()
    previous = (0, 0)
    for point in struct.iter_unpack("<HH", memoryview(archive)[start:stop]):
        for value, last in zip(point, previous):
            delta = ((value - last + 32768) & 65535) - 32768
            zigzag = (delta << 1) ^ (delta >> 15)
            low.append(zigzag & 255)
            high.append(zigzag >> 8)
        previous = point
    packed = compress(bytes(archive[:start] + low + high + archive[stop:]),
                      mode="high_compression", compression=12, store_size=False)
    return struct.pack("<4sII", b"WKVZ", len(archive), len(packed)) + packed


def read_archive(archive):
    """Read source geometry so a contour upgrade leaves roads and places intact."""
    delta = archive[:4] == b"WKVZ"
    if delta:
        from lz4.block import decompress
        expanded, packed = struct.unpack_from("<II", archive, 4)
        if packed != len(archive) - 12 or expanded > 4 * 1024 * 1024:
            raise ValueError("invalid compressed vector archive size")
        archive = decompress(archive[12:], uncompressed_size=expanded)
    magic, version, *bounds = struct.unpack_from("<4sI4d", archive)
    if magic != b"WKVM" or version not in (2, 3) or tuple(bounds) != tuple(BOUNDS):
        raise ValueError("expected a Michigan WKVM v2 or v3 archive")
    records, refs, points, lines = struct.unpack_from("<4I", archive, 44)
    offset = (92 if version == 3 else 60) + 256 * 8 + 4 * refs
    start = offset + 48 * records + 18 * lines
    stop = start + 4 * points
    if stop + 4 != len(archive):
        raise ValueError("vector archive is truncated")
    if delta:
        view = memoryview(archive)
        coords = []
        previous = [0, 0]
        for i in range(2 * points):
            zz = view[start + i] | (view[start + 2 * points + i] << 8)
            axis = i % 2
            previous[axis] = (previous[axis] + ((zz >> 1) ^ -(zz & 1))) & 65535
            if axis == 1:
                coords.append(tuple(previous))
    else:
        coords = list(struct.iter_unpack("<HH", memoryview(archive)[start:stop]))
    features, paths = [], []
    for i in range(records + lines):
        at = offset + (48 * i if i < records else 48 * records + 18 * (i - records))
        kind, zoom, count, first = struct.unpack_from("<BBHI", archive, at)
        if count == 0 or count > len(coords) - first:
            raise ValueError("invalid vertex range in source archive")
        if i < records:
            label = archive[at + 16:at + 48].split(b"\0", 1)[0].decode("utf-8")
            features.append((kind, zoom, label, coords[first:first + count]))
        else:
            elevation, = struct.unpack_from("<h", archive, at + 16)
            paths.append((kind, zoom, elevation, coords[first:first + count]))
    return features, paths, archive[stop:]


def boundary_paths(state_zip=None, pbf=None, tolerance=10):
    """Extract statewide state lines (kind 15) and Michigan county lines (kind 16)."""
    import io
    from collections import Counter
    from zipfile import ZipFile

    results = []
    mi_outer = []
    if state_zip is not None and Path(state_zip).exists():
        import shapefile
        with ZipFile(state_zip) as zf:
            def member(ext):
                return io.BytesIO(zf.read(next(n for n in zf.namelist() if n.endswith(ext))))
            with shapefile.Reader(shp=member(".shp"), dbf=member(".dbf")) as reader:
                for sr in reader.iterShapeRecords():
                    b = sr.shape.bbox
                    if b[2] < BOUNDS[2] or b[0] > BOUNDS[3] or b[3] < BOUNDS[0] or b[1] > BOUNDS[1]:
                        continue
                    parts = list(sr.shape.parts) + [len(sr.shape.points)]
                    for a, c in zip(parts, parts[1:]):
                        for path in clipped_paths(sr.shape.points[a:c],
                                                  lambda p, q: clip_rectangle(p, q, BOUNDS), BOUNDS):
                            sp = simplify(path, tolerance)
                            if len(sp) >= 2:
                                results.append((15, 10, 0, sp))
                                if sr.record["STATEFP"] == "26":
                                    mi_outer.append((16, 10, 0, sp))
    if pbf is not None and Path(pbf).exists():
        import osmium
        c4, c6 = Counter(), Counter()
        for obj in (osmium.FileProcessor(str(pbf))
                    .with_filter(osmium.filter.EntityFilter(osmium.osm.RELATION))
                    .with_filter(osmium.filter.TagFilter(("boundary", "administrative")))):
            al = obj.tags.get("admin_level")
            is_mi = obj.tags.get("nist:state_fips") == "26" or "MI" in obj.tags.get("ISO3166-2", "")
            if al == "4":
                for m in obj.members:
                    if m.type == "w" and m.role != "subarea":
                        c4[m.ref] += 1
            elif al == "6" and is_mi:
                for m in obj.members:
                    if m.type == "w" and m.role != "subarea":
                        c6[m.ref] += 1
        wanted = {wid for wid, cnt in c6.items() if cnt >= 2 and wid not in c4}
        raw = []
        if wanted:
            for obj in (osmium.FileProcessor(str(pbf))
                        .with_locations()
                        .with_filter(osmium.filter.EntityFilter(osmium.osm.WAY))
                        .with_filter(osmium.filter.IdFilter(wanted))):
                coords = [(n.lon, n.lat) for n in obj.nodes if n.location.valid()]
                if len(coords) < 2:
                    continue
                for path in clipped_paths(coords, lambda p, q: clip_rectangle(p, q, BOUNDS), BOUNDS):
                    raw.append(path)
        for _, merged in merge_ways({("county",): raw}):
            sp = simplify(merged, tolerance)
            if len(sp) >= 2:
                results.append((16, 10, 0, sp))
        results.extend(mi_outer)
    return results


def restored_contours(base, source):
    features, paths, attribution = read_archive(base)
    _, original, _ = read_archive(source)
    contour_paths = [path for path in original if path[0] in (10, 11)]
    regional = [path for path in paths if 12 <= path[0] <= 14]
    if not regional or not contour_paths:
        raise ValueError("expected regional roads in the base and contours in the source")
    extra = [path for path in paths if path[0] in (8, 9, 15, 16)]
    data = compress_vertices(pack(features, None, extra + contour_paths, 1, regional) + attribution)
    if len(data) > 2 * 1024 * 1024:
        raise ValueError("restored contours exceed the 2 MiB map_vectors partition")
    return data


def with_boundaries(base, state_zip, pbf):
    features, paths, attribution = read_archive(base)
    regional = [path for path in paths if 12 <= path[0] <= 14]
    keep = [path for path in paths if path[0] in (8, 9, 10, 11)]
    boundaries = boundary_paths(state_zip, pbf)
    if not boundaries:
        raise ValueError("no state or county boundaries extracted")
    raw = pack(features, None, keep + boundaries, 1, regional) + attribution
    data = compress_vertices(raw) if regional else raw
    if len(data) > 2 * 1024 * 1024:
        raise ValueError("archive with boundaries exceeds the 2 MiB map_vectors partition")
    return data


if __name__=="__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    group = ap.add_mutually_exclusive_group()
    group.add_argument("--procedural",action="store_true")
    group.add_argument("--fetch-all",action="store_true")
    group.add_argument("--fetch-topo",action="store_true")
    ap.add_argument("--dem-cache",type=Path,help="Reuse downloaded 3DEP float TIFFs")
    group.add_argument("--fetch-osm",action="store_true")
    group.add_argument("--restore-contours", nargs=2, type=Path, metavar=("BASE", "SOURCE"),
                       help="Keep roads and places from BASE and restore contour geometry from SOURCE.")
    group.add_argument("--add-boundaries", type=Path, metavar="BASE",
                       help="Add state lines and Michigan county lines to an existing archive.")
    ap.add_argument("--state-boundary", type=Path,
                    default=Path(__file__).resolve().parents[1]/".build/cb_2024_us_state_500k.zip",
                    help="Census 500k state boundary ZIP for state lines.")
    ap.add_argument("--pbf",type=Path,help="Local OSM source, including with --fetch-all")
    ap.add_argument("--regional", action="store_true",
                    help="Include southeast Michigan streets and Kettering campus paths (requires --pbf).")
    ap.add_argument("--output",type=Path,default=DEFAULT)
    args = ap.parse_args()
    if args.add_boundaries:
        data = with_boundaries(args.add_boundaries.read_bytes(), args.state_boundary, args.pbf)
        args.output.parent.mkdir(parents=True, exist_ok=True)
        with tempfile.NamedTemporaryFile(dir=args.output.parent, delete=False) as tmp:
            tmp.write(data)
        try:
            os.replace(tmp.name, args.output)
        finally:
            Path(tmp.name).unlink(missing_ok=True)
        print(f"{args.output}: added state and county boundaries, {len(data):,} bytes")
        raise SystemExit(0)
    if args.restore_contours:
        base, source = args.restore_contours
        data = restored_contours(base.read_bytes(), source.read_bytes())
        args.output.parent.mkdir(parents=True, exist_ok=True)
        with tempfile.NamedTemporaryFile(dir=args.output.parent, delete=False) as tmp:
            tmp.write(data)
        try:
            os.replace(tmp.name, args.output)
        finally:
            Path(tmp.name).unlink(missing_ok=True)
        print(f"{args.output}: restored contours, {len(data):,} bytes")
        raise SystemExit(0)
    if args.procedural and args.pbf: ap.error("--procedural cannot use an OSM input")
    if args.regional and not args.pbf:
        ap.error("--regional requires --pbf")
    regional = [] if args.regional else None
    if args.regional:
        # Retain the existing statewide highway network and spend the vector
        # budget on local detail. The PBF is only needed for new regional ways.
        for _ in osm(args.pbf, regional):
            pass
        features = list(offline())
        print(f"Read {len(regional):,} regional street and path segments", flush=True)
    else:
        features = list(osm(args.pbf) if args.fetch_osm or args.fetch_all or args.pbf else offline())
    if not features: ap.error("source contained no features")
    if args.regional:
        from regional_map import KETTERING
        if not any(kind == 14 for kind, _, _, _ in regional):
            ap.error("OSM source contained no Kettering campus paths")
        features.append((7, 64, "Kettering University", [quant(*reversed(KETTERING))]))
    # Merge consecutive OSM ways of the same class/ref sharing an endpoint before packing.
    groups = defaultdict(list)
    points = []
    for cls,z,name,pts in features:
        if cls>=4: points.append((cls,z,name,pts))
        else: groups[(cls,z,name)].append(pts)
    features = points + list(merge_ways(groups))
    if regional:
        groups = defaultdict(list)
        for kind, zoom, elevation, path in regional:
            groups[(kind, zoom, elevation)].append(path)
        regional = list(merge_ways(groups))
    from topography import features as topo_features
    topo = list(topo_features(args.fetch_topo or args.fetch_all, args.dem_cache))
    topo.extend(boundary_paths(args.state_boundary, args.pbf))
    for tolerance in (1,3,8,20,50,100):
        if len(pack(features,tolerance)) <= LIMIT: break
    else: ap.error("road and place budget exceeded")
    source = b"OSM1" if args.fetch_osm or args.fetch_all or args.pbf else b"TIGR"
    detail_options = [regional or []]
    if regional:
        detail_options.append(list(priority_regional_paths(regional)))
        detail_options.append([entry for entry in regional if entry[:2] != (12, 48)])
    data = None
    for detail in detail_options:
        # Preserve water and all index contours. Thin intermediate elevation
        # bands only when the regional street network requires the space.
        contour_sets = [(topo, value, 1) for value in (1, 12, 20, 32, 48, 70, 100)]
        if detail:
            contour_sets.extend(([row for row in topo if row[0] != 11 or (row[2] // 15) % bands == 1],
                                 100, bands) for bands in (2, 3, 6))
            contour_sets.append(([row for row in topo if row[0] != 11], 100, 0))
        for contours, topo_tolerance, bands in contour_sets:
            candidate = pack(features, tolerance, contours, topo_tolerance, detail) + source
            if len(candidate) <= 2*1024*1024:
                data = candidate
                break
        if data is not None:
            print(f"{len(detail):,} regional streets and paths, contour tolerance {topo_tolerance}, "
                  f"intermediate elevation band stride {bands}")
            break
    if data is None:
        ap.error("geometry exceeds map_vectors partition")
    args.output.parent.mkdir(parents=True,exist_ok=True)
    with tempfile.NamedTemporaryFile(dir=args.output.parent, delete=False) as tmp:
        tmp.write(data)
    try:
        os.replace(tmp.name,args.output)
    finally:
        Path(tmp.name).unlink(missing_ok=True)
    count = struct.unpack_from("<I",data,44)[0]
    print(f"{args.output}: {count} roads/places, {struct.unpack_from('<I',data,56)[0]} compact paths, {len(data):,} bytes")
