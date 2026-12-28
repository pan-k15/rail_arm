"""Surroundings for world:=warehouse and world:=two_cells: walls, floor markings, racks, pallets and a packing table.

Only for looks: nothing here collides, and everything stands outside the warning field of the area scanner.
"""
import random

WALL, CONCRETE, DARK = (0.86, 0.87, 0.88), (0.52, 0.53, 0.54), (0.25, 0.27, 0.3)
YELLOW, WHITE, BLUE, ORANGE = (0.95, 0.75, 0.05), (0.92, 0.92, 0.92), (0.1, 0.25, 0.5), (0.9, 0.4, 0.08)
WOOD, CARTON = (0.7, 0.53, 0.33), ((0.72, 0.55, 0.36), (0.65, 0.48, 0.3), (0.78, 0.62, 0.43))
X0, X1, Y0, Y1 = -3.5, 6.5, -5.0, 3.5         # the hall around one cell, longer with more; open towards -Y, so the view from there stays free


def box(x, y, z, sx, sy, sz, color):
    """Centre in x and y, underside in z."""
    return 'box', (sx, sy, sz), (x, y, z + sz / 2), color


def rack(x, y, length, rng):
    """Pallet rack along X with three levels of cartons."""
    out, depth = [], 0.8
    bays = round(length / 2.0)
    for i in range(bays + 1):
        out += [box(x + i * 2.0, y + s * depth / 2, 0, 0.08, 0.08, 2.6, BLUE) for s in (-1, 1)]
    for level in (0.12, 0.95, 1.8):
        out += [box(x + bays, y + s * depth / 2, level, 2.0 * bays, 0.05, 0.1, ORANGE) for s in (-1, 1)]
        out.append(box(x + bays, y, level + 0.1, 2.0 * bays, depth, 0.02, WOOD))
        at = x + 0.1
        while at < x + 2.0 * bays - 0.6:
            w, h = rng.uniform(0.3, 0.55), rng.uniform(0.25, 0.6)
            if rng.random() < 0.8:
                out.append(box(at + w / 2, y, level + 0.12, w - 0.04, rng.uniform(0.45, 0.7), h, rng.choice(CARTON)))
            at += w
    return out


def pallet(x, y, layers, rng):
    out = [box(x, y + dy, 0, 1.2, 0.1, 0.1, WOOD) for dy in (-0.35, 0, 0.35)] + [box(x, y, 0.1, 1.2, 0.8, 0.03, WOOD)]
    for k in range(layers):
        out += [box(x + i * 0.39, y + j * 0.38, 0.13 + k * 0.3, 0.37, 0.36, 0.29, rng.choice(CARTON))
                for i in (-1, 0, 1) for j in (-0.5, 0.5)]
    return out


def marking(x0, y0, x1, y1, color, width=0.08):
    """Painted rectangle on the floor."""
    cx, cy, w, h = (x0 + x1) / 2, (y0 + y1) / 2, x1 - x0, y1 - y0
    return [box(cx, y, 0.001, w + width, width, 0.002, color) for y in (y0, y1)] + [
        box(x, cy, 0.001, width, h - width, 0.002, color) for x in (x0, x1)]


def painted(cells=(0.0,)):
    """Everything flat on the floor. cells: x of the origin of every cell."""
    more = max(cells)
    out = [p for x in cells for p in marking(x - 0.75, -1.35, x + 3.75, 1.15, YELLOW)]     # around the cells
    out += [box((X0 + X1 + more) / 2, y, 0.001, X1 + more - X0, 0.08, 0.002, WHITE) for y in (-3.6, -2.4)]    # walkway
    return out + marking(4.95 + more, -1.6, 6.35 + more, 0.0, YELLOW) + marking(-3.3, -1.6, -1.9, 0.0, YELLOW)


def standing(cells=(0.0,)):
    """Everything that rises from the floor, as (shape, size, centre, color)."""
    rng = random.Random(1)                    # the same hall at every start
    more = max(cells)
    x1 = X1 + more
    cx, cy = (X0 + x1) / 2, (Y0 + Y1) / 2
    out = [box(cx, Y1, 0, x1 - X0, 0.1, 3.2, WALL), box(cx, Y1 - 0.06, 0, x1 - X0, 0.02, 0.35, DARK)]
    for x, side in ((X0, 1), (x1, -1)):
        out += [box(x, cy, 0, 0.1, Y1 - Y0, 3.2, WALL), box(x + side * 0.06, cy, 0, 0.02, Y1 - Y0, 0.35, DARK)]
    out += [box(x, Y1 - 0.15, 0, 0.25, 0.25, 3.2, CONCRETE) for x in range(-1, int(x1), 3)]
    out += rack(-2.5, 2.75, 8.0 + more, rng)
    out += pallet(5.65 + more, -1.2, 3, rng) + pallet(5.65 + more, -0.35, 2, rng) + pallet(-2.6, -0.8, 3, rng)
    # Packing table
    out += [box(-2.9 + dx, 1.0 + dy, 0, 0.06, 0.06, 0.85, DARK) for dx in (-0.35, 0.35) for dy in (-0.7, 0.7)]
    out += [box(-2.9, 1.0, 0.85, 0.8, 1.5, 0.04, WOOD), box(-2.9, 1.3, 0.89, 0.4, 0.3, 0.25, CARTON[0])]
    return out
