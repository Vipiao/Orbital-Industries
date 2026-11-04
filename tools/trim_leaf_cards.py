"""Trims leaf cards to the opaque area of their texture.

    python3 -I tools/trim_leaf_cards.py <in.obj> <leaves.png> <out.obj> <outline.png>
                                        [maxVerts=24] [marginTexels=6]

Each leaf card is a quad mapping the whole leaf texture. It is replaced by a
polygon that hugs the texture's opaque area, so the alpha test discards fewer
fragments. Features thinner than about 24 texels (the bare stem) are left
outside. Every other object in the file is copied through, re-indexed.

UV v = 0 is the image's top row, as the engine loads it (stbi flip plus
Assimp's FlipUVs). outline.png shows the polygon in yellow, opaque texels it
keeps in green and opaque texels it cuts in red.

Pure Python and PIL, deterministic."""
import math
import sys

from PIL import Image, ImageDraw

k_cutoff = 128      # the engine's alpha test at 0.5
k_cell = 4          # analysis grid: one cell per 4x4 texels
k_closeRadius = 6   # cells; fills the gaps between leaflets
k_openRadius = 3    # cells; drops features thinner than about 2 * k_openRadius cells


# --- Raster morphology on a grid of booleans ------------------------------------------------

def disk(radius):
    return [(dx, dy) for dy in range(-radius, radius + 1) for dx in range(-radius, radius + 1)
            if dx * dx + dy * dy <= radius * radius]


def dilate(grid, w, h, radius):
    out = [[False] * w for _ in range(h)]
    offsets = disk(radius)
    for y in range(h):
        row = grid[y]
        for x in range(w):
            if row[x]:
                for dx, dy in offsets:
                    nx, ny = x + dx, y + dy
                    if 0 <= nx < w and 0 <= ny < h:
                        out[ny][nx] = True
    return out


def erode(grid, w, h, radius):
    inverse = [[not v for v in row] for row in grid]
    grown = dilate(inverse, w, h, radius)
    return [[not v for v in row] for row in grown]


def largest_component_filled(grid, w, h):
    seen = [[False] * w for _ in range(h)]
    best = []
    for y in range(h):
        for x in range(w):
            if grid[y][x] and not seen[y][x]:
                stack, component = [(x, y)], []
                seen[y][x] = True
                while stack:
                    cx, cy = stack.pop()
                    component.append((cx, cy))
                    for nx, ny in ((cx + 1, cy), (cx - 1, cy), (cx, cy + 1), (cx, cy - 1)):
                        if 0 <= nx < w and 0 <= ny < h and grid[ny][nx] and not seen[ny][nx]:
                            seen[ny][nx] = True
                            stack.append((nx, ny))
                if len(component) > len(best):
                    best = component
    out = [[False] * w for _ in range(h)]
    for x, y in best:
        out[y][x] = True
    # Holes are filled by flooding the outside in from the border
    outside = [[False] * w for _ in range(h)]
    stack = [(x, y) for x in range(w) for y in (0, h - 1)] + \
            [(x, y) for y in range(h) for x in (0, w - 1)]
    while stack:
        x, y = stack.pop()
        if 0 <= x < w and 0 <= y < h and not out[y][x] and not outside[y][x]:
            outside[y][x] = True
            stack += [(x + 1, y), (x - 1, y), (x, y + 1), (x, y - 1)]
    return [[not outside[y][x] for x in range(w)] for y in range(h)]


# --- Polygon from the grid ------------------------------------------------------------------

def trace_boundary(grid, w, h):
    """The outer boundary of one filled component, as grid-corner points."""
    def filled(x, y):
        return 0 <= x < w and 0 <= y < h and grid[y][x]
    # Directed edges with the filled cell on one fixed side
    edges = {}
    for y in range(h):
        for x in range(w):
            if not grid[y][x]:
                continue
            if not filled(x, y - 1):
                edges[(x + 1, y)] = (x, y)
            if not filled(x, y + 1):
                edges[(x, y + 1)] = (x + 1, y + 1)
            if not filled(x - 1, y):
                edges[(x, y)] = (x, y + 1)
            if not filled(x + 1, y):
                edges[(x + 1, y + 1)] = (x + 1, y)
    start = min(edges)
    loop, point = [start], edges[start]
    while point != start:
        loop.append(point)
        point = edges[point]
    return loop


def douglas_peucker(points, eps):
    def segment_distance(p, a, b):
        dx, dy = b[0] - a[0], b[1] - a[1]
        length2 = dx * dx + dy * dy
        if length2 == 0:
            return math.hypot(p[0] - a[0], p[1] - a[1])
        t = max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / length2))
        return math.hypot(p[0] - a[0] - t * dx, p[1] - a[1] - t * dy)

    def simplify(pts):
        if len(pts) < 3:
            return pts
        a, b = pts[0], pts[-1]
        index, worst = 0, -1.0
        for i in range(1, len(pts) - 1):
            d = segment_distance(pts[i], a, b)
            if d > worst:
                index, worst = i, d
        if worst <= eps:
            return [a, b]
        return simplify(pts[:index + 1])[:-1] + simplify(pts[index:])

    # The closed loop is split at the point farthest from its first
    far = max(range(len(points)), key=lambda i: math.dist(points[0], points[i]))
    first = simplify(points[:far + 1])
    second = simplify(points[far:] + [points[0]])
    return first[:-1] + second[:-1]


def area2(poly):
    return sum(poly[i][0] * poly[(i + 1) % len(poly)][1] -
               poly[(i + 1) % len(poly)][0] * poly[i][1] for i in range(len(poly)))


def segments_cross(a, b, c, d):
    def orient(p, q, r):
        return (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])
    return orient(a, b, c) * orient(a, b, d) < 0 and orient(c, d, a) * orient(c, d, b) < 0


def is_simple(poly):
    n = len(poly)
    for i in range(n):
        for j in range(i + 2, n):
            if i == 0 and j == n - 1:
                continue
            if segments_cross(poly[i], poly[(i + 1) % n], poly[j], poly[(j + 1) % n]):
                return False
    return True


def ear_clip(poly):
    """Triangles as index triples into poly, which must be simple."""
    ccw = area2(poly) > 0
    indices = list(range(len(poly)))
    triangles = []

    def convex(a, b, c):
        cross = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
        return cross > 0 if ccw else cross < 0

    def inside(p, a, b, c):
        def side(p1, p2, p3):
            return (p1[0] - p3[0]) * (p2[1] - p3[1]) - (p2[0] - p3[0]) * (p1[1] - p3[1])
        d1, d2, d3 = side(p, a, b), side(p, b, c), side(p, c, a)
        return not ((d1 < 0 or d2 < 0 or d3 < 0) and (d1 > 0 or d2 > 0 or d3 > 0))

    while len(indices) > 3:
        for k in range(len(indices)):
            i0, i1, i2 = indices[k - 1], indices[k], indices[(k + 1) % len(indices)]
            a, b, c = poly[i0], poly[i1], poly[i2]
            if not convex(a, b, c):
                continue
            if any(inside(poly[j], a, b, c) for j in indices if j not in (i0, i1, i2)):
                continue
            triangles.append((i0, i1, i2))
            indices.pop(k)
            break
        else:
            raise RuntimeError("ear clipping found no ear")
    triangles.append(tuple(indices))
    return triangles


def fit_polygon(alpha, size, max_verts, margin_texels):
    """The outline in UV, holding every opaque texel but the thin features, grown by the
    margin so coarser mips are not clipped."""
    w = h = size // k_cell
    px = alpha.load()
    mask = [[False] * w for _ in range(h)]
    for y in range(size):
        for x in range(size):
            if px[x, y] >= k_cutoff:
                mask[y // k_cell][x // k_cell] = True
    closed = erode(dilate(mask, w, h, k_closeRadius), w, h, k_closeRadius)
    opened = dilate(erode(closed, w, h, k_openRadius), w, h, k_openRadius)
    region = largest_component_filled(opened, w, h)

    # The region grows by eps before simplifying, so the polygon still holds it
    for eps_cells in [step * 0.5 for step in range(1, 80)]:
        grow = int(math.ceil(eps_cells + margin_texels / k_cell))
        grown = largest_component_filled(dilate(region, w, h, grow), w, h)
        poly = douglas_peucker(trace_boundary(grown, w, h), eps_cells)
        if len(poly) <= max_verts and is_simple(poly):
            return [(min(1.0, max(0.0, x * k_cell / size)),
                     min(1.0, max(0.0, y * k_cell / size))) for x, y in poly]
    raise RuntimeError("no simple polygon within the vertex budget")


def coverage_report(alpha, size, poly_uv, outline_path):
    poly_px = [(u * size, v * size) for u, v in poly_uv]
    inside_image = Image.new("L", (size, size), 0)
    ImageDraw.Draw(inside_image).polygon(poly_px, fill=255)
    inside = inside_image.load()
    px = alpha.load()
    opaque = lost = poly_area = 0
    outline = Image.new("RGB", (size, size), (0, 0, 0))
    op = outline.load()
    for y in range(size):
        for x in range(size):
            is_opaque, is_inside = px[x, y] >= k_cutoff, inside[x, y] > 0
            opaque += is_opaque
            poly_area += is_inside
            if is_opaque and not is_inside:
                lost += 1
                op[x, y] = (255, 0, 0)
            elif is_opaque:
                op[x, y] = (0, 200, 0)
            elif is_inside:
                op[x, y] = (40, 40, 90)
    ImageDraw.Draw(outline).line(poly_px + [poly_px[0]], fill=(255, 255, 0), width=2)
    outline.save(outline_path)
    print(f"polygon area {100.0 * poly_area / (size * size):.1f}% of the card, "
          f"opaque share inside {100.0 * (opaque - lost) / poly_area:.1f}% "
          f"(card {100.0 * opaque / (size * size):.1f}%), "
          f"opaque texels cut {100.0 * lost / opaque:.2f}%")


# --- OBJ ------------------------------------------------------------------------------------

def read_objects(path):
    """Header lines, then (name line, body lines) per object, in file order."""
    with open(path) as handle:
        lines = handle.read().rstrip("\n").split("\n")
    header, objects = [], []
    for line in lines:
        if line.startswith("o "):
            objects.append((line, []))
        elif objects:
            objects[-1][1].append(line)
        else:
            header.append(line)
    return header, objects


def is_leaf_object(body):
    return any(line.startswith("usemtl") and "leaves" in line for line in body)


def leaf_cards(body, positions, uvs, normals):
    """Per card, its corners keyed by UV. The faces come in pairs, a quad per card."""
    faces = [line.split()[1:] for line in body if line.startswith("f ")]
    cards = []
    for k in range(0, len(faces), 2):
        corners = {}
        for corner in faces[k] + faces[k + 1]:
            vi, ti, ni = (int(x) - 1 for x in corner.split("/"))
            corners[uvs[ti]] = (positions[vi], normals[ni])
        if len(corners) != 4:
            raise RuntimeError(f"card {k // 2} is not a quad over the whole texture")
        cards.append(corners)
    first_quad_uv = [uvs[int(c.split("/")[1]) - 1] for c in faces[0]]
    return cards, area2(first_quad_uv) > 0, len(faces)


def card_point(corners, u, v):
    def lerp(a, b, t):
        return tuple(a[i] + (b[i] - a[i]) * t for i in range(3))
    p00, n00 = corners[(0.0, 0.0)]
    p10, n10 = corners[(1.0, 0.0)]
    p01, n01 = corners[(0.0, 1.0)]
    p11, n11 = corners[(1.0, 1.0)]
    p = lerp(lerp(p00, p10, u), lerp(p01, p11, u), v)
    n = lerp(lerp(n00, n10, u), lerp(n01, n11, u), v)
    length = math.sqrt(sum(c * c for c in n)) or 1.0
    return p, tuple(c / length for c in n)


def trimmed_leaf_body(body, positions, uvs, normals, poly_uv, triangles, base):
    """The leaf object's lines with each card as the polygon; base holds the output's
    v, vt and vn counts before this object."""
    cards, quad_ccw, old_faces = leaf_cards(body, positions, uvs, normals)
    # The polygon's winding is matched to the quads', in UV
    if (area2(poly_uv) > 0) != quad_ccw:
        triangles = [(a, c, b) for a, b, c in triangles]
    material = next(line for line in body if line.startswith("usemtl"))
    smooth = next((line for line in body if line.startswith("s ")), "s 1")
    out_v, out_vn = [], []
    for corners in cards:
        for u, v in poly_uv:
            p, n = card_point(corners, u, v)
            out_v.append(f"v {p[0]:.6f} {p[1]:.6f} {p[2]:.6f}")
            out_vn.append(f"vn {n[0]:.4f} {n[1]:.4f} {n[2]:.4f}")
    out = [f"# Leaf cards trimmed to a {len(poly_uv)}-vertex outline by trim_leaf_cards.py"]
    out += out_v + out_vn + [f"vt {u:.6f} {v:.6f}" for u, v in poly_uv]
    out += [smooth, material]
    count = len(poly_uv)
    bv, bvt, bvn = base
    for card in range(len(cards)):
        for tri in triangles:
            out.append("f " + " ".join(
                f"{bv + card * count + i + 1}/{bvt + i + 1}/{bvn + card * count + i + 1}"
                for i in tri))
    print(f"{len(cards)} cards, {len(cards) * len(triangles)} leaf tris (was {old_faces})")
    return out, (len(out_v), len(poly_uv), len(out_vn))


def reindexed_body(body, delta):
    """The object's lines with face indices shifted by delta (v, vt, vn)."""
    out = []
    for line in body:
        if line.startswith("f "):
            corners = []
            for corner in line.split()[1:]:
                parts = corner.split("/")
                for slot, value in enumerate(parts):
                    if value:
                        parts[slot] = str(int(value) + delta[slot])
                corners.append("/".join(parts))
            line = "f " + " ".join(corners)
        out.append(line)
    return out


def count_attributes(body):
    return (sum(1 for l in body if l.startswith("v ")),
            sum(1 for l in body if l.startswith("vt ")),
            sum(1 for l in body if l.startswith("vn ")))


def main():
    in_obj, leaves_png, out_obj, outline_png = sys.argv[1:5]
    max_verts = int(sys.argv[5]) if len(sys.argv) > 5 else 24
    margin = float(sys.argv[6]) if len(sys.argv) > 6 else 6.0

    image = Image.open(leaves_png)
    size = image.size[0]
    alpha = image.getchannel("A")
    poly_uv = fit_polygon(alpha, size, max_verts, margin)
    triangles = ear_clip(poly_uv)
    print(f"polygon {len(poly_uv)} verts {len(triangles)} tris")
    coverage_report(alpha, size, poly_uv, outline_png)

    header, objects = read_objects(in_obj)
    positions, uvs, normals = [], [], []
    for _, body in objects:
        for line in body:
            parts = line.split()
            if parts and parts[0] == "v":
                positions.append(tuple(float(p) for p in parts[1:4]))
            elif parts and parts[0] == "vt":
                uvs.append(tuple(float(p) for p in parts[1:3]))
            elif parts and parts[0] == "vn":
                normals.append(tuple(float(p) for p in parts[1:4]))

    out = list(header)
    old_base, new_base = [0, 0, 0], [0, 0, 0]
    for name, body in objects:
        out.append(name)
        old_counts = count_attributes(body)
        if is_leaf_object(body):
            lines, new_counts = trimmed_leaf_body(body, positions, uvs, normals, poly_uv,
                                                  triangles, tuple(new_base))
        else:
            delta = [new_base[i] - old_base[i] for i in range(3)]
            lines, new_counts = reindexed_body(body, delta), old_counts
        out += lines
        for i in range(3):
            old_base[i] += old_counts[i]
            new_base[i] += new_counts[i]
    with open(out_obj, "w") as handle:
        handle.write("\n".join(out) + "\n")
    print(f"wrote {out_obj}")


main()
