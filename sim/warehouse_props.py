"""100% Local Realistic 3D Fulfillment Center Props Builder (Isaac Sim 6.2).

Builds a rich, industrial-grade warehouse environment with zero external
network downloads:
  - Concrete floor + yellow safety lane markings along all graph corridors
  - 3-Tier Steel Pallet Racks (blue uprights, orange cross-beams, wooden
    slatted pallets, and varied cardboard shipping boxes on every tier)
  - Inbound/Outbound Conveyor Stations (steel roller tables, overhead color
    zone gates, waiting pallets, and orange/white safety traffic cones)
  - Wall-Mounted Charging Docking Stations (cabinet + docking pad + LED)
  - Realistic Dynamic Worker + Hand-Cart obstacle patrolling the central aisle
"""

from __future__ import annotations

import math
import random


def _box(
    stage,
    path: str,
    center: tuple[float, float, float],
    size: tuple[float, float, float],
    color: tuple[float, float, float],
    collide: bool = False,
):
    from pxr import Gf, UsdGeom, UsdPhysics

    c = UsdGeom.Cube.Define(stage, path)
    c.CreateSizeAttr(1.0)
    c.CreateDisplayColorAttr([Gf.Vec3f(*color)])
    xf = UsdGeom.Xformable(c.GetPrim())
    xf.ClearXformOpOrder()
    xf.AddTranslateOp().Set(Gf.Vec3d(*center))
    xf.AddScaleOp().Set(Gf.Vec3f(*size))
    if collide:
        UsdPhysics.CollisionAPI.Apply(c.GetPrim())
    return c.GetPrim()


def _cyl(
    stage,
    path: str,
    center: tuple[float, float, float],
    radius: float,
    height: float,
    color: tuple[float, float, float],
    axis: str = "Z",
    collide: bool = False,
):
    from pxr import Gf, UsdGeom, UsdPhysics

    c = UsdGeom.Cylinder.Define(stage, path)
    c.CreateRadiusAttr(radius)
    c.CreateHeightAttr(height)
    c.CreateAxisAttr(axis)
    c.CreateDisplayColorAttr([Gf.Vec3f(*color)])
    xf = UsdGeom.Xformable(c.GetPrim())
    xf.ClearXformOpOrder()
    xf.AddTranslateOp().Set(Gf.Vec3d(*center))
    if collide:
        UsdPhysics.CollisionAPI.Apply(c.GetPrim())
    return c.GetPrim()


def _cone(
    stage,
    path: str,
    center: tuple[float, float, float],
    radius: float,
    height: float,
    color: tuple[float, float, float],
):
    from pxr import Gf, UsdGeom

    c = UsdGeom.Cone.Define(stage, path)
    c.CreateRadiusAttr(radius)
    c.CreateHeightAttr(height)
    c.CreateAxisAttr("Z")
    c.CreateDisplayColorAttr([Gf.Vec3f(*color)])
    xf = UsdGeom.Xformable(c.GetPrim())
    xf.ClearXformOpOrder()
    xf.AddTranslateOp().Set(Gf.Vec3d(*center))
    return c.GetPrim()


def build_steel_pallet_rack(
    stage,
    root_path: str,
    cx: float,
    cy: float,
    sx: float,
    sy: float,
    sz: float,
    seed: int = 0,
) -> None:
    """Build a realistic 3-tier industrial steel pallet rack loaded with pallets & boxes."""
    from pxr import UsdGeom

    UsdGeom.Xform.Define(stage, root_path)
    rng = random.Random(seed)

    steel_blue = (0.12, 0.30, 0.56)
    beam_orange = (0.90, 0.42, 0.08)
    wood_pallet = (0.64, 0.48, 0.28)
    box_colors = [
        (0.76, 0.59, 0.38),
        (0.68, 0.52, 0.33),
        (0.82, 0.67, 0.46),
        (0.58, 0.44, 0.29),
    ]

    # Single invisible bounding collider at lower level for fast PhysX collision
    _box(stage, f"{root_path}/collider", (cx, cy, 0.5), (sx, sy, 1.0), steel_blue, collide=True)
    UsdGeom.Imageable(stage.GetPrimAtPath(f"{root_path}/collider")).MakeInvisible()

    # 6 vertical blue steel upright posts (3 along X x 2 along Y)
    post_t = 0.09
    hx, hy = sx / 2.0 - post_t / 2.0, sy / 2.0 - post_t / 2.0
    for ix, px in enumerate((-hx, 0.0, hx)):
        for iy, py in enumerate((-hy, hy)):
            _box(stage, f"{root_path}/Post_{ix}_{iy}", (cx + px, cy + py, sz / 2.0), (post_t, post_t, sz), steel_blue)
        # Side cross braces
        _box(stage, f"{root_path}/Brace_{ix}_L", (cx + px, cy, sz * 0.35), (0.05, sy - 0.1, 0.06), steel_blue)
        _box(stage, f"{root_path}/Brace_{ix}_U", (cx + px, cy, sz * 0.72), (0.05, sy - 0.1, 0.06), steel_blue)

    # 3 shelf tiers with orange beams + wooden pallets + stacked cardboard boxes
    tiers = (0.18, sz * 0.42, sz * 0.76)
    for ti, tz in enumerate(tiers):
        # Front & back orange horizontal beams
        _box(stage, f"{root_path}/Beam_{ti}_F", (cx, cy - hy, tz), (sx, 0.08, 0.10), beam_orange)
        _box(stage, f"{root_path}/Beam_{ti}_B", (cx, cy + hy, tz), (sx, 0.08, 0.10), beam_orange)
        # Decking slats
        _box(stage, f"{root_path}/Deck_{ti}", (cx, cy, tz + 0.04), (sx - 0.12, sy - 0.14, 0.03), (0.45, 0.48, 0.52))

        # 2x2 wooden pallets per tier
        for bx_i, bx_off in enumerate((-sx * 0.23, sx * 0.23)):
            for by_i, by_off in enumerate((-sy * 0.24, sy * 0.24)):
                px, py = cx + bx_off, cy + by_off
                pw, pd = sx * 0.40, sy * 0.42
                _box(stage, f"{root_path}/Pal_{ti}_{bx_i}_{by_i}", (px, py, tz + 0.10), (pw, pd, 0.09), wood_pallet)

                # 2~3 cardboard boxes on each pallet
                bh1 = rng.uniform(0.32, 0.52)
                bw1 = pw * rng.uniform(0.75, 0.92)
                bd1 = pd * rng.uniform(0.75, 0.92)
                col1 = rng.choice(box_colors)
                _box(stage, f"{root_path}/Box_{ti}_{bx_i}_{by_i}_A", (px, py, tz + 0.15 + bh1 / 2.0), (bw1, bd1, bh1), col1)
                if rng.random() < 0.65:
                    bh2 = rng.uniform(0.18, 0.28)
                    _box(
                        stage,
                        f"{root_path}/Box_{ti}_{bx_i}_{by_i}_B",
                        (px + rng.uniform(-0.08, 0.08), py + rng.uniform(-0.08, 0.08), tz + 0.15 + bh1 + bh2 / 2.0),
                        (bw1 * 0.62, bd1 * 0.62, bh2),
                        rng.choice(box_colors),
                    )


def build_conveyor_station(stage, root_path: str, x: float, y: float, is_pickup: bool) -> None:
    """Build an Inbound (Pickup) or Outbound (Dropoff) roller conveyor & safety gate."""
    from pxr import UsdGeom

    UsdGeom.Xform.Define(stage, root_path)
    zone_col = (0.15, 0.52, 0.96) if is_pickup else (0.16, 0.78, 0.44)
    # Place conveyor table right beside the robot stop point (west of P, east of D)
    side_x = x - 1.15 if is_pickup else x + 1.15

    # Floor zone pad + safety border
    _box(stage, f"{root_path}/FloorPad", (x, y, 0.004), (1.15, 1.15, 0.008), zone_col)
    _box(stage, f"{root_path}/FloorInner", (x, y, 0.006), (0.95, 0.95, 0.008), (0.20, 0.23, 0.27))

    # Roller conveyor table beside station
    _box(stage, f"{root_path}/ConvFrame", (side_x, y, 0.52), (0.85, 1.85, 0.10), (0.28, 0.32, 0.38), collide=True)
    for lx in (-0.36, 0.36):
        for ly in (-0.82, 0.82):
            _box(stage, f"{root_path}/Leg_{lx:.1f}_{ly:.1f}".replace("-", "m").replace(".", "_"), (side_x + lx, y + ly, 0.24), (0.07, 0.07, 0.48), (0.22, 0.25, 0.30))
    # Metallic rollers
    for ri in range(7):
        ry = y - 0.75 + ri * 0.25
        _cyl(stage, f"{root_path}/Roller_{ri}", (side_x, ry, 0.58), 0.032, 0.74, (0.72, 0.76, 0.80), axis="X")
    # Dynamic cargo slots on the conveyor (4 slots, toggled live by FMS order state!)
    for si, sy_off in enumerate((-0.63, -0.21, 0.21, 0.63)):
        slot_prim = _box(
            stage,
            f"{root_path}/CargoSlot_{si}",
            (side_x, y + sy_off, 0.77),
            (0.46, 0.36, 0.34),
            (0.86, 0.66, 0.36),
        )
        UsdGeom.Imageable(slot_prim).GetVisibilityAttr().Set(UsdGeom.Tokens.invisible)

    # Overhead colored zone sign arch + live order status beacon
    _box(stage, f"{root_path}/SignPost1", (side_x, y - 0.98, 1.1), (0.08, 0.08, 2.2), zone_col)
    _box(stage, f"{root_path}/SignPost2", (side_x, y + 0.98, 1.1), (0.08, 0.08, 2.2), zone_col)
    _box(stage, f"{root_path}/SignBeam", (side_x, y, 2.15), (0.14, 2.04, 0.24), zone_col)
    _box(stage, f"{root_path}/StatusBeacon", (side_x, y, 2.40), (0.24, 0.70, 0.22), (0.28, 0.32, 0.38))

    # Safety traffic cones flanking the bay
    _cone(stage, f"{root_path}/Cone1", (x - 0.62 if is_pickup else x + 0.62, y - 0.72, 0.22), 0.12, 0.44, (0.98, 0.40, 0.05))
    _cone(stage, f"{root_path}/Cone2", (x - 0.62 if is_pickup else x + 0.62, y + 0.72, 0.22), 0.12, 0.44, (0.98, 0.40, 0.05))


def build_charging_station(stage, root_path: str, x: float, y: float) -> None:
    """Build a wall-mounted AMR charging docking station."""
    from pxr import UsdGeom

    UsdGeom.Xform.Define(stage, root_path)
    # Yellow floor docking bay
    _box(stage, f"{root_path}/Pad", (x, y, 0.004), (1.05, 0.95, 0.008), (0.92, 0.74, 0.14))
    _box(stage, f"{root_path}/PadInner", (x, y, 0.006), (0.86, 0.76, 0.008), (0.22, 0.24, 0.28))
    # Wall charger cabinet behind robot (west side)
    cx = max(0.35, x - 1.1)
    _box(stage, f"{root_path}/Cabinet", (cx, y, 0.55), (0.38, 0.62, 1.10), (0.24, 0.28, 0.34), collide=True)
    _box(stage, f"{root_path}/Stripe", (cx + 0.195, y, 0.82), (0.02, 0.54, 0.16), (0.95, 0.76, 0.12))
    _box(stage, f"{root_path}/LED", (cx + 0.195, y, 0.98), (0.02, 0.18, 0.06), (0.18, 0.95, 0.45))


def build_worker_obstacle(stage, root_path: str, x: float, y: float):
    """Build a recognizable safety-vest warehouse worker pushing a hand-cart."""
    from pxr import Gf, UsdGeom

    xf = UsdGeom.Xform.Define(stage, root_path)
    xform = UsdGeom.Xformable(xf.GetPrim())
    xform.ClearXformOpOrder()
    xform.AddTranslateOp().Set(Gf.Vec3d(x, y, 0.0))

    # Worker silhouette (dark trousers, neon-yellow safety vest, hard hat)
    _cyl(stage, f"{root_path}/Legs", (0.0, -0.10, 0.42), 0.13, 0.84, (0.16, 0.20, 0.28), collide=True)
    _cyl(stage, f"{root_path}/Vest", (0.0, -0.10, 1.05), 0.18, 0.52, (0.95, 0.88, 0.10))
    _cyl(stage, f"{root_path}/Head", (0.0, -0.10, 1.46), 0.12, 0.22, (0.92, 0.78, 0.66))
    _cyl(stage, f"{root_path}/Helmet", (0.0, -0.10, 1.56), 0.145, 0.10, (0.96, 0.96, 0.98))
    # Hand-cart with box in front
    _box(stage, f"{root_path}/CartDeck", (0.0, 0.38, 0.16), (0.44, 0.62, 0.06), (0.20, 0.42, 0.75), collide=True)
    _box(stage, f"{root_path}/CartBox", (0.0, 0.40, 0.38), (0.38, 0.46, 0.36), (0.76, 0.58, 0.36))
    return xf.GetPrim()


def _add_floor_strip(
    stage,
    path: str,
    x1: float,
    y1: float,
    x2: float,
    y2: float,
    width: float,
    color: tuple[float, float, float],
    z: float = 0.003,
) -> None:
    """Draw a flat rotated floor lane strip from (x1, y1) to (x2, y2)."""
    from pxr import Gf, UsdGeom

    dx, dy = x2 - x1, y2 - y1
    length = math.hypot(dx, dy)
    if length < 1e-3:
        return
    yaw_deg = math.degrees(math.atan2(dy, dx))
    c = UsdGeom.Cube.Define(stage, path)
    c.CreateSizeAttr(1.0)
    c.CreateDisplayColorAttr([Gf.Vec3f(*color)])
    xf = UsdGeom.Xformable(c.GetPrim())
    xf.ClearXformOpOrder()
    xf.AddTranslateOp().Set(Gf.Vec3d((x1 + x2) / 2.0, (y1 + y2) / 2.0, z))
    xf.AddRotateZOp().Set(yaw_deg)
    xf.AddScaleOp().Set(Gf.Vec3f(length, width, 0.004))


def _add_floor_arrow(
    stage,
    root_path: str,
    cx: float,
    cy: float,
    yaw_deg: float,
    color: tuple[float, float, float] = (0.20, 0.82, 1.0),
    z: float = 0.006,
) -> None:
    """Paint a crisp chevron directional arrow ('>') on the warehouse floor."""
    from pxr import Gf, UsdGeom

    parent = UsdGeom.Xform.Define(stage, root_path)
    pxf = UsdGeom.Xformable(parent.GetPrim())
    pxf.ClearXformOpOrder()
    pxf.AddTranslateOp().Set(Gf.Vec3d(cx, cy, z))
    pxf.AddRotateZOp().Set(yaw_deg)

    # Left & right chevron wings pointing along +X in local frame
    for name, ang_deg, y_off in (("WingL", -38.0, 0.14), ("WingR", 38.0, -0.14)):
        w = UsdGeom.Cube.Define(stage, f"{root_path}/{name}")
        w.CreateSizeAttr(1.0)
        w.CreateDisplayColorAttr([Gf.Vec3f(*color)])
        wxf = UsdGeom.Xformable(w.GetPrim())
        wxf.ClearXformOpOrder()
        wxf.AddTranslateOp().Set(Gf.Vec3d(-0.06, y_off, 0.0))
        wxf.AddRotateZOp().Set(ang_deg)
        wxf.AddScaleOp().Set(Gf.Vec3f(0.46, 0.09, 0.005))


def build_realistic_warehouse(stage, graph) -> None:
    """Populate the USD stage with a complete industrial fulfillment center."""
    from pxr import UsdGeom

    UsdGeom.Xform.Define(stage, "/World/Warehouse")
    w, h = graph.width, graph.height

    # Concrete warehouse floor slab (visual)
    _box(stage, "/World/Warehouse/ConcreteFloor", (w / 2.0, h / 2.0, -0.02), (w + 1.0, h + 1.0, 0.04), (0.34, 0.36, 0.39))

    # High-bay exterior walls (3.6m tall) with industrial trim
    wh, t = 3.6, 0.22
    wall_col = (0.58, 0.62, 0.67)
    trim_col = (0.26, 0.30, 0.36)
    _box(stage, "/World/Warehouse/Wall_S", (w / 2, 0.0, wh / 2), (w + t, t, wh), wall_col, collide=True)
    _box(stage, "/World/Warehouse/Wall_N", (w / 2, h, wh / 2), (w + t, t, wh), wall_col, collide=True)
    _box(stage, "/World/Warehouse/Wall_W", (0.0, h / 2, wh / 2), (t, h, wh), wall_col, collide=True)
    _box(stage, "/World/Warehouse/Wall_E", (w, h / 2, wh / 2), (t, h, wh), wall_col, collide=True)
    # Lower dado safety stripe along walls
    _box(stage, "/World/Warehouse/Trim_N", (w / 2, h - 0.12, 0.45), (w, 0.04, 0.9), trim_col)
    _box(stage, "/World/Warehouse/Trim_W", (0.12, h / 2, 0.45), (0.04, h, 0.9), trim_col)

    # Overhead steel roof trusses (adds huge 3D depth in viewport!)
    for idx, tx in enumerate((4.0, 10.0, 16.0)):
        _box(stage, f"/World/Warehouse/Truss_{idx}", (tx, h / 2.0, 3.45), (0.18, h, 0.22), (0.32, 0.36, 0.42))

    # Yellow floor safety lane lines along all corridors + cyan chevron arrows on ONE-WAY corridors
    lane_col = (0.94, 0.78, 0.14)
    oneway_arrow_col = (0.20, 0.82, 1.0)
    dir_set = set(graph.directed_edges)

    for ei, (u, v) in enumerate(graph.edges):
        nu, nv = graph.nodes[u], graph.nodes[v]
        _add_floor_strip(stage, f"/World/Warehouse/LaneBi_{ei}", nu.x, nu.y, nv.x, nv.y, 0.07, lane_col)

    for ei, (u, v) in enumerate(graph.directed_edges):
        nu, nv = graph.nodes[u], graph.nodes[v]
        _add_floor_strip(stage, f"/World/Warehouse/LaneDir_{ei}", nu.x, nu.y, nv.x, nv.y, 0.07, lane_col)
        # Paint directional chevron arrows only on true one-way edges
        if (v, u) not in dir_set:
            dx, dy = nv.x - nu.x, nv.y - nu.y
            length = math.hypot(dx, dy)
            yaw_deg = math.degrees(math.atan2(dy, dx))
            fracs = (0.35, 0.65) if length >= 3.8 else (0.50,)
            for ai, frac in enumerate(fracs):
                _add_floor_arrow(
                    stage,
                    f"/World/Warehouse/OneWayArrow_{ei}_{ai}",
                    nu.x + dx * frac,
                    nu.y + dy * frac,
                    yaw_deg,
                    color=oneway_arrow_col,
                )

    # 3-Tier Steel Pallet Racks loaded with pallets & boxes
    for ri, r in enumerate(graph.racks):
        build_steel_pallet_rack(
            stage,
            f"/World/Warehouse/{r['name']}",
            float(r["cx"]),
            float(r["cy"]),
            float(r["sx"]),
            float(r["sy"]),
            float(r["sz"]),
            seed=100 + ri * 17,
        )

    # Inbound/Outbound Conveyors & Charging Docking Stations
    for nid, node in graph.nodes.items():
        if node.node_type == "pickup":
            build_conveyor_station(stage, f"/World/Warehouse/Station_{nid}", node.x, node.y, is_pickup=True)
        elif node.node_type == "dropoff":
            build_conveyor_station(stage, f"/World/Warehouse/Station_{nid}", node.x, node.y, is_pickup=False)
        elif node.node_type == "charger":
            build_charging_station(stage, f"/World/Warehouse/Charger_{nid}", node.x, node.y)
