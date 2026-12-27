"""100% Local Industrial Lift AMR (MiR / Kiva style) PhysX Articulation Builder.

Dimensions:
  - Footprint: 0.78m (L) x 0.56m (W) x 0.24m (H) — real low-profile warehouse AMR!
  - Differential drive: wheel_radius = 0.085m, wheel_base = 0.48m
  - Front & rear zero-friction casters for smooth, slip-free turning
  - Visual details:
      * Dark-slate industrial chassis + brushed-silver top lift deck
      * Recessed front 2D safety LiDAR scanner window + rear warning bumper
      * Per-robot glowing color LED light strip (blue / green / yellow / pink / purple)
      * Toggleable cargo box + mini pallet on top (shown automatically when carrying!)
"""

from __future__ import annotations

AMR_WHEEL_RADIUS = 0.085
AMR_WHEEL_BASE = 0.48

ROBOT_ACCENT_COLORS = [
    (0.18, 0.72, 0.98),  # robot_1: sky blue
    (0.20, 0.85, 0.55),  # robot_2: emerald
    (0.98, 0.76, 0.16),  # robot_3: amber
    (0.96, 0.44, 0.72),  # robot_4: pink
    (0.68, 0.54, 0.98),  # robot_5: purple
]


def _make_box(
    stage,
    path: str,
    pos: tuple[float, float, float],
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
    xf.AddTranslateOp().Set(Gf.Vec3d(*pos))
    xf.AddScaleOp().Set(Gf.Vec3f(*size))
    if collide:
        UsdPhysics.CollisionAPI.Apply(c.GetPrim())
    return c.GetPrim()


def _make_cylinder(
    stage,
    path: str,
    pos: tuple[float, float, float],
    radius: float,
    height: float,
    axis: str,
    color: tuple[float, float, float],
    collide: bool = False,
):
    from pxr import Gf, UsdGeom, UsdPhysics

    cyl = UsdGeom.Cylinder.Define(stage, path)
    cyl.CreateRadiusAttr(radius)
    cyl.CreateHeightAttr(height)
    cyl.CreateAxisAttr(axis)
    cyl.CreateDisplayColorAttr([Gf.Vec3f(*color)])
    xf = UsdGeom.Xformable(cyl.GetPrim())
    xf.ClearXformOpOrder()
    xf.AddTranslateOp().Set(Gf.Vec3d(*pos))
    if collide:
        UsdPhysics.CollisionAPI.Apply(cyl.GetPrim())
    return cyl.GetPrim()


def _bind_friction(stage, prim, mat_path: str, mu: float) -> None:
    from pxr import UsdPhysics, UsdShade

    mat = UsdShade.Material.Define(stage, mat_path)
    pm = UsdPhysics.MaterialAPI.Apply(mat.GetPrim())
    pm.CreateStaticFrictionAttr(mu)
    pm.CreateDynamicFrictionAttr(mu)
    pm.CreateRestitutionAttr(0.0)
    UsdShade.MaterialBindingAPI.Apply(prim).Bind(mat, UsdShade.Tokens.weakerThanDescendants, "physics")


def build_industrial_amr(
    stage,
    root_path: str,
    spawn_xy: tuple[float, float],
    robot_index: int = 0,
) -> tuple[str, str]:
    """Build a PhysX differential-drive Industrial Lift AMR at root_path.

    Returns:
        (articulation_root_path, cargo_prim_path)
    """
    from pxr import Gf, Sdf, UsdGeom, UsdPhysics

    accent = ROBOT_ACCENT_COLORS[robot_index % len(ROBOT_ACCENT_COLORS)]
    body_dark = (0.14, 0.17, 0.21)
    deck_silver = (0.68, 0.72, 0.76)
    tire_black = (0.07, 0.07, 0.08)
    lidar_glass = (0.04, 0.08, 0.14)
    bumper_warn = (0.92, 0.65, 0.10)

    root = UsdGeom.Xform.Define(stage, root_path)
    r_xf = UsdGeom.Xformable(root.GetPrim())
    r_xf.ClearXformOpOrder()
    r_xf.AddTranslateOp().Set(Gf.Vec3d(spawn_xy[0], spawn_xy[1], 0.0))

    # --- Base Link (Articulation Root + RigidBody) ---
    base_path = f"{root_path}/base_link"
    base_xf = UsdGeom.Xform.Define(stage, base_path)
    b_xf = UsdGeom.Xformable(base_xf.GetPrim())
    b_xf.ClearXformOpOrder()
    b_xf.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, AMR_WHEEL_RADIUS))

    base_prim = base_xf.GetPrim()
    UsdPhysics.RigidBodyAPI.Apply(base_prim)
    UsdPhysics.ArticulationRootAPI.Apply(base_prim)
    mass_api = UsdPhysics.MassAPI.Apply(base_prim)
    mass_api.CreateMassAttr(18.0)

    # Main chassis collision + visual
    _make_box(stage, f"{base_path}/chassis_lower", (0.0, 0.0, 0.07), (0.76, 0.54, 0.13), body_dark, collide=True)
    # Brushed-silver lift deck on top
    _make_box(stage, f"{base_path}/lift_deck", (0.0, 0.0, 0.155), (0.68, 0.48, 0.035), deck_silver, collide=False)
    # Glowing LED status light strip around mid-body (color-coded per robot!)
    _make_box(stage, f"{base_path}/led_strip_L", (0.0, 0.275, 0.11), (0.68, 0.015, 0.025), accent, collide=False)
    _make_box(stage, f"{base_path}/led_strip_R", (0.0, -0.275, 0.11), (0.68, 0.015, 0.025), accent, collide=False)
    _make_box(stage, f"{base_path}/led_strip_F", (0.382, 0.0, 0.11), (0.015, 0.48, 0.025), accent, collide=False)
    # Front 2D safety LiDAR recess + rear yellow safety bumper
    _make_box(stage, f"{base_path}/front_lidar_bay", (0.365, 0.0, 0.045), (0.05, 0.18, 0.055), lidar_glass, collide=False)
    _make_cylinder(stage, f"{base_path}/front_lidar_head", (0.37, 0.0, 0.048), 0.032, 0.042, "Z", (0.05, 0.45, 0.85), collide=False)
    _make_box(stage, f"{base_path}/rear_bumper", (-0.385, 0.0, 0.045), (0.025, 0.50, 0.04), bumper_warn, collide=False)

    # Front & rear zero-friction spherical support casters (touch ground at z = -AMR_WHEEL_RADIUS)
    for cname, cx in (("caster_front", 0.30), ("caster_rear", -0.30)):
        c_prim = _make_cylinder(
            stage,
            f"{base_path}/{cname}",
            (cx, 0.0, -AMR_WHEEL_RADIUS + 0.026),
            0.025,
            0.05,
            "Z",
            (0.25, 0.25, 0.28),
            collide=True,
        )
        _bind_friction(stage, c_prim, f"{root_path}/Mat_Zero_{cname}", 0.0)

    # Toggleable Cargo Box + Mini-Pallet on top of the lift deck (initially hidden!)
    cargo_path = f"{base_path}/cargo_payload"
    cargo_xf = UsdGeom.Xform.Define(stage, cargo_path)
    UsdGeom.Xformable(cargo_xf.GetPrim()).AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, 0.175))
    # Mini wooden pallet
    _make_box(stage, f"{cargo_path}/pallet", (0.0, 0.0, 0.025), (0.56, 0.44, 0.05), (0.62, 0.46, 0.26), collide=False)
    # Cardboard shipping box + packing tape stripe
    _make_box(stage, f"{cargo_path}/box", (0.0, 0.0, 0.20), (0.48, 0.38, 0.30), (0.76, 0.58, 0.36), collide=False)
    _make_box(stage, f"{cargo_path}/tape", (0.0, 0.0, 0.352), (0.49, 0.06, 0.008), (0.88, 0.82, 0.68), collide=False)
    UsdGeom.Imageable(cargo_xf.GetPrim()).MakeInvisible()

    # --- Left & Right Drive Wheels + Revolute Joints ---
    half_wb = AMR_WHEEL_BASE / 2.0
    for jname, wname, wy in (
        ("wheel_left_joint", "wheel_left_link", half_wb),
        ("wheel_right_joint", "wheel_right_link", -half_wb),
    ):
        w_path = f"{root_path}/{wname}"
        w_xf = UsdGeom.Xform.Define(stage, w_path)
        w_xform = UsdGeom.Xformable(w_xf.GetPrim())
        w_xform.ClearXformOpOrder()
        w_xform.AddTranslateOp().Set(Gf.Vec3d(0.0, wy, AMR_WHEEL_RADIUS))

        w_prim = w_xf.GetPrim()
        UsdPhysics.RigidBodyAPI.Apply(w_prim)
        w_mass = UsdPhysics.MassAPI.Apply(w_prim)
        w_mass.CreateMassAttr(1.2)

        tire = _make_cylinder(stage, f"{w_path}/tire", (0.0, 0.0, 0.0), AMR_WHEEL_RADIUS, 0.055, "Y", tire_black, collide=True)
        _bind_friction(stage, tire, f"{root_path}/Mat_Grip_{wname}", 1.4)
        # Hubcap visual
        _make_cylinder(stage, f"{w_path}/hub", (0.0, 0.0, 0.0), AMR_WHEEL_RADIUS * 0.52, 0.060, "Y", accent, collide=False)

        # Revolute joint rotating around +Y (so +omega rolls wheel forward along +X!)
        j_path = f"{root_path}/{jname}"
        joint = UsdPhysics.RevoluteJoint.Define(stage, j_path)
        joint.CreateAxisAttr("Y")
        joint.CreateBody0Rel().SetTargets([Sdf.Path(base_path)])
        joint.CreateBody1Rel().SetTargets([Sdf.Path(w_path)])
        joint.CreateLocalPos0Attr().Set(Gf.Vec3f(0.0, wy, 0.0))
        joint.CreateLocalPos1Attr().Set(Gf.Vec3f(0.0, 0.0, 0.0))
        joint.CreateLocalRot0Attr().Set(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
        joint.CreateLocalRot1Attr().Set(Gf.Quatf(1.0, 0.0, 0.0, 0.0))

        drive = UsdPhysics.DriveAPI.Apply(joint.GetPrim(), "angular")
        drive.CreateTypeAttr("acceleration")
        drive.CreateStiffnessAttr(0.0)
        drive.CreateDampingAttr(40.0)

    return base_path, cargo_path
