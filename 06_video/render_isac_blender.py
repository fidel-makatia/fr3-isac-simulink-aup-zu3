"""
Stage 6b — Photorealistic 10.0 s (240 frames, 1920x1080 @ 24 fps) Blender 5.2 Cycles OptiX Film:
6G FR3 (7.50 GHz) Dual-Aperture ISAC Transceiver, Quadcopter Micro-Doppler Rotor Tracking &
Simultaneous 100 MHz 64-QAM Connected Vehicle Comms on Live AUP-ZU3 Silicon in Downtown Austin.

STRICT LOW-RAM / PURE NVIDIA RTX 4070 VRAM ARCHITECTURE:
  - Enables ONLY `OPTIX` on `NVIDIA GeForce RTX 4070 Laptop GPU` (`Intel Arc ONEAPI` & CPU disabled).
  - `sc.cycles.denoiser = "OPTIX"`, `use_persistent_data = False`, `tile_size = 2048`,
    `use_auto_tile = False`, `threads = 2`, `transparent_max_bounces = 24`.
  - Merges all static Downtown Austin buildings into 2 single `bmesh` objects (< 1.0 GB host RAM).
"""

from __future__ import annotations

import json
import math
import os
import sys
from pathlib import Path

HERE_EARLY = Path(__file__).resolve().parent
os.environ.setdefault("OPTIX_CACHE_PATH", str(HERE_EARLY / "renders" / "optix_cache"))
os.environ.setdefault("OMP_NUM_THREADS", "2")

import bmesh
import bpy
from mathutils import Vector
from mathutils.geometry import tessellate_polygon

HERE = Path(__file__).resolve().parent
DATA = json.loads((HERE / "video_data.json").read_text(encoding="utf-8"))

ARGS = sys.argv[sys.argv.index("--") + 1 :] if "--" in sys.argv else []
STILL = int(ARGS[ARGS.index("--still") + 1]) if "--still" in ARGS else None
SAMPLES = int(ARGS[ARGS.index("--samples") + 1]) if "--samples" in ARGS else 12
FSTART = int(ARGS[ARGS.index("--fstart") + 1]) if "--fstart" in ARGS else 1
FEND = int(ARGS[ARGS.index("--fend") + 1]) if "--fend" in ARGS else 576

RENDERS = HERE / "renders"
RENDERS.mkdir(parents=True, exist_ok=True)
FPS, N_FRAMES = 24, 576  # Full 24.0-second unhurried 4-Act 1920x1080 @ 24 fps film!


def set_interp(obj, mode: str = "BEZIER") -> None:
    if obj and obj.animation_data and obj.animation_data.action:
        fcs = getattr(obj.animation_data.action, "fcurves", None)
        if fcs:
            for fc in fcs:
                for kp in fc.keyframe_points:
                    kp.interpolation = mode


def principled_mat(name: str, color, rough: float = 0.5, metallic: float = 0.0, emit: float = 0.0):
    m = bpy.data.materials.new(name)
    m.use_nodes = True
    bsdf = m.node_tree.nodes["Principled BSDF"]
    bsdf.inputs["Base Color"].default_value = (*color, 1.0)
    bsdf.inputs["Roughness"].default_value = rough
    bsdf.inputs["Metallic"].default_value = metallic
    if emit > 0.0:
        bsdf.inputs["Emission Color"].default_value = (*color, 1.0)
        bsdf.inputs["Emission Strength"].default_value = emit
    return m


def curtain_glass_mat():
    m = bpy.data.materials.new("AustinCurtainGlassISAC")
    m.use_nodes = True
    nt = m.node_tree
    nt.nodes.clear()

    out = nt.nodes.new("ShaderNodeOutputMaterial")
    bsdf = nt.nodes.new("ShaderNodeBsdfPrincipled")
    bsdf.inputs["Roughness"].default_value = 0.07

    tc = nt.nodes.new("ShaderNodeTexCoord")
    sep = nt.nodes.new("ShaderNodeSeparateXYZ")
    nt.links.new(tc.outputs["Object"], sep.inputs["Vector"])

    add_xy = nt.nodes.new("ShaderNodeMath")
    add_xy.operation = "ADD"
    nt.links.new(sep.outputs["X"], add_xy.inputs[0])
    nt.links.new(sep.outputs["Y"], add_xy.inputs[1])

    comb = nt.nodes.new("ShaderNodeCombineXYZ")
    nt.links.new(add_xy.outputs[0], comb.inputs["X"])
    nt.links.new(sep.outputs["Z"], comb.inputs["Y"])

    brick = nt.nodes.new("ShaderNodeTexBrick")
    brick.offset = 0.0
    brick.inputs["Scale"].default_value = 1.0
    brick.inputs["Mortar Size"].default_value = 0.035
    brick.inputs["Mortar Smooth"].default_value = 0.01
    brick.inputs["Color1"].default_value = (0.05, 0.14, 0.24, 1.0)
    brick.inputs["Color2"].default_value = (0.09, 0.22, 0.34, 1.0)
    brick.inputs["Mortar"].default_value = (0.58, 0.56, 0.52, 1.0)
    brick.inputs["Brick Width"].default_value = 2.6
    brick.inputs["Row Height"].default_value = 3.6
    nt.links.new(comb.outputs["Vector"], brick.inputs["Vector"])
    nt.links.new(brick.outputs["Color"], bsdf.inputs["Base Color"])

    inv = nt.nodes.new("ShaderNodeMath")
    inv.operation = "SUBTRACT"
    inv.inputs[0].default_value = 1.0
    nt.links.new(brick.outputs["Fac"], inv.inputs[1])
    nt.links.new(inv.outputs[0], bsdf.inputs["Metallic"])

    nt.links.new(bsdf.outputs["BSDF"], out.inputs["Surface"])
    return m


def emission_beam_mat(name: str, rgb, strength: float = 9.0, alpha: float = 0.42):
    m = bpy.data.materials.new(name)
    m.use_nodes = True
    nt = m.node_tree
    nt.nodes.clear()
    out = nt.nodes.new("ShaderNodeOutputMaterial")
    mix = nt.nodes.new("ShaderNodeMixShader")
    tr = nt.nodes.new("ShaderNodeBsdfTransparent")
    em = nt.nodes.new("ShaderNodeEmission")
    em.inputs["Color"].default_value = (*rgb, 1.0)
    em.inputs["Strength"].default_value = strength
    lw = nt.nodes.new("ShaderNodeLayerWeight")
    lw.inputs["Blend"].default_value = 0.35
    mul = nt.nodes.new("ShaderNodeMath")
    mul.operation = "MULTIPLY"
    mul.inputs[0].default_value = alpha
    inv = nt.nodes.new("ShaderNodeMath")
    inv.operation = "SUBTRACT"
    inv.inputs[0].default_value = 1.0
    nt.links.new(lw.outputs["Facing"], inv.inputs[1])
    nt.links.new(inv.outputs[0], mul.inputs[1])
    nt.links.new(mul.outputs[0], mix.inputs["Fac"])
    nt.links.new(tr.outputs["BSDF"], mix.inputs[1])
    nt.links.new(em.outputs["Emission"], mix.inputs[2])
    nt.links.new(mix.outputs["Shader"], out.inputs["Surface"])
    return m


def setup_cycles_rtx4070_only():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    sc = bpy.context.scene
    sc.render.engine = "CYCLES"

    prefs = bpy.context.preferences.addons["cycles"].preferences
    prefs.compute_device_type = "OPTIX"
    if hasattr(prefs, "refresh_devices"):
        prefs.refresh_devices()
    used_optix = False
    for d_ in prefs.devices:
        is_nv = (d_.type == "OPTIX" and "NVIDIA" in d_.name.upper())
        d_.use = is_nv
        if is_nv:
            used_optix = True
    if not used_optix:
        prefs.compute_device_type = "CUDA"
        if hasattr(prefs, "refresh_devices"):
            prefs.refresh_devices()
        for d_ in prefs.devices:
            d_.use = (d_.type == "CUDA" and "NVIDIA" in d_.name.upper())

    sc.cycles.device = "GPU"
    sc.cycles.samples = SAMPLES
    sc.cycles.use_adaptive_sampling = True
    sc.cycles.adaptive_threshold = 0.06
    sc.cycles.use_denoising = True
    sc.cycles.denoiser = "OPTIX" if used_optix else "OPENIMAGEDENOISE"
    if hasattr(sc.cycles, "denoising_use_gpu"):
        sc.cycles.denoising_use_gpu = True

    sc.cycles.max_bounces = 2
    sc.cycles.diffuse_bounces = 1
    sc.cycles.glossy_bounces = 1
    sc.cycles.transparent_max_bounces = 24
    sc.cycles.caustics_reflective = False
    sc.cycles.caustics_refractive = False
    sc.cycles.use_auto_tile = False
    sc.cycles.tile_size = 2048

    sc.render.use_persistent_data = False
    sc.render.threads_mode = "FIXED"
    sc.render.threads = 2
    sc.render.resolution_x, sc.render.resolution_y = 1920, 1080
    sc.render.fps = FPS
    sc.frame_start, sc.frame_end = FSTART, FEND

    sc.view_settings.view_transform = "AgX"
    try:
        sc.view_settings.look = "AgX - Medium High Contrast"
    except Exception:
        pass
    sc.view_settings.exposure = -0.80

    world = bpy.data.worlds.new("AustinISACSky")
    sc.world = world
    world.use_nodes = True
    bg = world.node_tree.nodes["Background"]
    sky = world.node_tree.nodes.new("ShaderNodeTexSky")
    for st_ in ("MULTIPLE_SCATTERING", "NISHITA", "SINGLE_SCATTERING"):
        try:
            sky.sky_type = st_
            break
        except Exception:
            continue
    try:
        sky.sun_elevation = math.radians(24.0)
        sky.sun_rotation = math.radians(220.0)
    except Exception:
        pass
    world.node_tree.links.new(sky.outputs["Color"], bg.inputs["Color"])
    bg.inputs["Strength"].default_value = 0.38

    sun = bpy.data.objects.new("SunKey", bpy.data.lights.new("SunKey", "SUN"))
    sun.data.energy = 2.9
    sun.data.angle = math.radians(0.85)
    sun.data.color = (1.0, 0.86, 0.68)
    sun.rotation_euler = (math.radians(66.0), 0.0, math.radians(45.0))
    sc.collection.objects.link(sun)

    fill = bpy.data.objects.new("SkyFill", bpy.data.lights.new("SkyFill", "SUN"))
    fill.data.energy = 0.32
    fill.data.color = (0.62, 0.80, 1.0)
    fill.rotation_euler = (math.radians(50.0), 0.0, math.radians(-135.0))
    sc.collection.objects.link(fill)
    return sc


def build_austin_city(sc):
    bpy.ops.mesh.primitive_plane_add(size=24000.0, location=(20.0, 60.0, 0.0))
    gnd = bpy.context.active_object
    gnd.name = "AustinHorizonGround"
    gnd.data.materials.append(principled_mat("UrbanGround", (0.09, 0.10, 0.115), rough=0.86))

    bm_road = bmesh.new()
    bm_mark = bmesh.new()
    for pts in DATA["streets"]:
        for i in range(len(pts) - 1):
            p0 = Vector((pts[i][0], pts[i][1], 0.03))
            p1 = Vector((pts[i + 1][0], pts[i + 1][1], 0.03))
            dv = p1 - p0
            L = dv.length
            if L < 1.0:
                continue
            tang = dv / L
            perp = Vector((-tang.y, tang.x, 0.0)) * 7.2
            v0 = bm_road.verts.new(p0 - perp)
            v1 = bm_road.verts.new(p0 + perp)
            v2 = bm_road.verts.new(p1 + perp)
            v3 = bm_road.verts.new(p1 - perp)
            try:
                bm_road.faces.new((v0, v1, v2, v3))
            except ValueError:
                pass
            n_d = int(L // 6.0)
            p_m = Vector((-tang.y, tang.x, 0.0)) * 0.14
            for k in range(n_d):
                a0 = p0 + tang * (k * 6.0 + 1.0) + Vector((0, 0, 0.015))
                a1 = p0 + tang * (k * 6.0 + 3.6) + Vector((0, 0, 0.015))
                m0 = bm_mark.verts.new(a0 - p_m)
                m1 = bm_mark.verts.new(a0 + p_m)
                m2 = bm_mark.verts.new(a1 + p_m)
                m3 = bm_mark.verts.new(a1 - p_m)
                try:
                    bm_mark.faces.new((m0, m1, m2, m3))
                except ValueError:
                    pass

    for nm, bm, mat in [
        ("RoadSurface", bm_road, principled_mat("RoadwayMat", (0.055, 0.06, 0.07), rough=0.76)),
        ("LaneMarks", bm_mark, principled_mat("LaneYellow", (0.85, 0.68, 0.18), rough=0.5, emit=0.3)),
    ]:
        me = bpy.data.meshes.new(nm)
        bm.to_mesh(me)
        bm.free()
        ob = bpy.data.objects.new(nm, me)
        ob.data.materials.append(mat)
        sc.collection.objects.link(ob)

    bm_glass = bmesh.new()
    bm_conc = bmesh.new()
    for b in DATA["buildings"]:
        pts2d = [Vector((p[0], p[1])) for p in b["pts"]]
        h = float(b["h"])
        bm = bm_glass if b["is_glass"] else bm_conc
        tris = tessellate_polygon([pts2d])
        bot_v = [bm.verts.new((p.x, p.y, 0.0)) for p in pts2d]
        top_v = [bm.verts.new((p.x, p.y, h)) for p in pts2d]
        n_v = len(pts2d)
        for i in range(n_v):
            j = (i + 1) % n_v
            try:
                bm.faces.new((bot_v[i], bot_v[j], top_v[j], top_v[i]))
            except ValueError:
                pass
        for t0, t1, t2 in tris:
            if t0 < n_v and t1 < n_v and t2 < n_v and len({t0, t1, t2}) == 3:
                try:
                    bm.faces.new((top_v[t0], top_v[t1], top_v[t2]))
                except ValueError:
                    pass

    for name, bm, mat in [
        ("AustinGlassTowers", bm_glass, curtain_glass_mat()),
        ("AustinStoneBuildings", bm_conc, principled_mat("AustinLimestone", (0.42, 0.40, 0.37), rough=0.68)),
    ]:
        bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
        me = bpy.data.meshes.new(name + "Mesh")
        bm.to_mesh(me)
        bm.free()
        ob = bpy.data.objects.new(name, me)
        ob.data.materials.append(mat)
        sc.collection.objects.link(ob)


def build_isac_bs(sc, bs_pos: Vector):
    root = bpy.data.objects.new("ISAC_BS_Root", None)
    root.location = bs_pos
    sc.collection.objects.link(root)

    # Mast pole + Dual-Aperture Rogers RO4350B TX/RX Array with Via-Wall/EBG Choke Baffle + AUP-ZU3 Box
    bpy.ops.mesh.primitive_cylinder_add(radius=0.14, depth=bs_pos.z, location=(0, 0, -bs_pos.z / 2.0))
    pole = bpy.context.active_object
    pole.parent = root
    pole.data.materials.append(principled_mat("SteelPole", (0.22, 0.25, 0.28), rough=0.35, metallic=0.85))

    bpy.ops.mesh.primitive_cube_add(size=1.0, location=(0.25, 0.0, 0.0))
    sub = bpy.context.active_object
    sub.parent = root
    sub.scale = (0.16, 1.45, 0.95)
    sub.rotation_euler = (0.0, 0.0, math.radians(-22.0))
    sub.data.materials.append(principled_mat("RO4350B_Board", (0.82, 0.79, 0.72), rough=0.45))

    # Copper TX & RX subarrays separated by copper Via-Wall / Choke Baffle fin
    cu_mat = principled_mat("CopperISAC", (0.88, 0.52, 0.24), rough=0.22, metallic=0.96)
    ebg_mat = principled_mat("EBG_Decoupler_Glow", (0.15, 0.92, 0.78), rough=0.25, metallic=0.8, emit=2.5)
    for dy in (-0.38, +0.38):
        bpy.ops.mesh.primitive_cube_add(size=1.0, location=(0.34, dy, 0.0))
        arr = bpy.context.active_object
        arr.parent = root
        arr.scale = (0.04, 0.46, 0.68)
        arr.data.materials.append(cu_mat)

    bpy.ops.mesh.primitive_cube_add(size=1.0, location=(0.38, 0.0, 0.0))
    baffle = bpy.context.active_object
    baffle.parent = root
    baffle.scale = (0.12, 0.07, 0.82)
    baffle.data.materials.append(ebg_mat)

    # AUP-ZU3 enclosure with 4 glowing Bank-65 LEDs
    bpy.ops.mesh.primitive_cube_add(size=1.0, location=(-0.18, 0.0, -0.55))
    zu3 = bpy.context.active_object
    zu3.parent = root
    zu3.scale = (0.30, 0.52, 0.36)
    zu3.data.materials.append(principled_mat("ZU3_Enclosure", (0.07, 0.09, 0.12), rough=0.35, metallic=0.8))


def build_vehicle(sc):
    car = bpy.data.objects.new("ConnectedVehicle", None)
    sc.collection.objects.link(car)

    body_mat = principled_mat("CarMetallic", (0.10, 0.36, 0.58), rough=0.22, metallic=0.82)
    glass_mat = principled_mat("CarCabin", (0.05, 0.08, 0.12), rough=0.08, metallic=0.3)
    dome_mat = principled_mat("FR3_Roof_Antenna", (0.15, 0.95, 0.85), rough=0.2, emit=4.0)

    bpy.ops.mesh.primitive_cube_add(size=1.0, location=(0.0, 0.0, 0.62))
    chassis = bpy.context.active_object
    chassis.parent = car
    chassis.scale = (4.4, 1.90, 0.72)
    chassis.data.materials.append(body_mat)

    bpy.ops.mesh.primitive_cube_add(size=1.0, location=(-0.2, 0.0, 1.18))
    cabin = bpy.context.active_object
    cabin.parent = car
    cabin.scale = (2.3, 1.62, 0.56)
    cabin.data.materials.append(glass_mat)

    bpy.ops.mesh.primitive_uv_sphere_add(radius=0.22, location=(-0.1, 0.0, 1.50))
    dome = bpy.context.active_object
    dome.parent = car
    dome.scale = (1.3, 0.9, 0.5)
    dome.data.materials.append(dome_mat)
    return car


def build_quadcopter_uav(sc) -> tuple:
    """Build detailed 4-arm carbon-fiber Quadcopter Delivery UAV with 4 animatable spinning rotor hubs."""
    uav = bpy.data.objects.new("Quadcopter_UAV", None)
    sc.collection.objects.link(uav)

    cf_mat = principled_mat("CarbonFiber", (0.08, 0.09, 0.11), rough=0.32, metallic=0.45)
    pod_mat = principled_mat("UAV_Avionics_Pod", (0.92, 0.26, 0.18), rough=0.28, metallic=0.35)
    blade_mat = principled_mat("HFSS_Rotor_Blade", (0.82, 0.86, 0.90), rough=0.22, metallic=0.88, emit=0.35)
    led_mat = principled_mat("UAV_Strobe", (1.0, 0.25, 0.30), rough=0.15, emit=8.0)

    # Scaled slightly (1.9x physical) so 4 spinning rotor blades are clearly readable in urban shots!
    bpy.ops.mesh.primitive_uv_sphere_add(radius=0.58, location=(0.0, 0.0, 0.0))
    hub = bpy.context.active_object
    bpy.ops.object.shade_smooth()
    hub.parent = uav
    hub.scale = (1.35, 0.95, 0.52)
    hub.data.materials.append(pod_mat)

    bpy.ops.mesh.primitive_ico_sphere_add(subdivisions=1, radius=0.14, location=(0.0, 0.0, 0.34))
    strobe = bpy.context.active_object
    strobe.parent = uav
    strobe.data.materials.append(led_mat)

    rotors = []
    arm_offsets = [(+1.05, +1.05), (+1.05, -1.05), (-1.05, +1.05), (-1.05, -1.05)]
    for idx, (ax, ay) in enumerate(arm_offsets):
        # Diagonal carbon-fiber boom
        bpy.ops.mesh.primitive_cylinder_add(radius=0.06, depth=1.52, location=(ax * 0.5, ay * 0.5, 0.0))
        arm = bpy.context.active_object
        arm.parent = uav
        arm.rotation_euler = (0.0, math.radians(90.0), math.atan2(ay, ax))
        arm.data.materials.append(cf_mat)

        # Spinning Rotor Pivot Empty + 2-Blade Carbon Paddle
        r_piv = bpy.data.objects.new(f"RotorPivot_{idx}", None)
        r_piv.parent = uav
        r_piv.location = (ax, ay, 0.16)
        sc.collection.objects.link(r_piv)

        bpy.ops.mesh.primitive_cube_add(size=1.0, location=(0.0, 0.0, 0.02))
        blade = bpy.context.active_object
        blade.parent = r_piv
        blade.scale = (1.28, 0.16, 0.025)
        blade.data.materials.append(blade_mat)
        rotors.append(r_piv)

    return uav, rotors


def create_beam_cone(name: str, mat, r_start: float = 0.16, r_end: float = 0.85):
    bpy.ops.mesh.primitive_cone_add(vertices=40, radius1=r_start, radius2=r_end, depth=1.0, location=(0.0, 0.0, 0.5))
    cone = bpy.context.active_object
    cone.name = name
    bpy.ops.object.shade_smooth()
    bpy.ops.object.transform_apply(location=True, rotation=False, scale=False)
    cone.visible_shadow = False
    cone.data.materials.append(mat)
    return cone


def aim_beam(beam_ob, p_start: Vector, p_end: Vector, frame: int) -> None:
    dv = p_end - p_start
    dist = max(dv.length, 0.05)
    beam_ob.location = p_start
    beam_ob.rotation_mode = "QUATERNION"
    beam_ob.rotation_quaternion = dv.normalized().to_track_quat("Z", "Y")
    beam_ob.scale = (1.0, 1.0, dist)
    beam_ob.keyframe_insert(data_path="location", frame=frame)
    beam_ob.keyframe_insert(data_path="rotation_quaternion", frame=frame)
    beam_ob.keyframe_insert(data_path="scale", frame=frame)


def build_trajectory_ribbons(sc, uav_pts: list[Vector], veh_pts: list[Vector]) -> list:
    obs = []
    for name, pts, col in [
        ("UAV_Track_Ribbon", uav_pts, (1.0, 0.25, 0.32)),
        ("Veh_Track_Ribbon", [p + Vector((0, 0, 1.6)) for p in veh_pts], (0.12, 0.85, 1.0)),
    ]:
        cu = bpy.data.curves.new(name + "Curve", "CURVE")
        cu.dimensions = "3D"
        cu.bevel_depth = 0.14
        sp = cu.splines.new("POLY")
        sp.points.add(len(pts) - 1)
        for i, p in enumerate(pts):
            sp.points[i].co = (p.x, p.y, p.z, 1.0)
        ob = bpy.data.objects.new(name, cu)
        ob.visible_shadow = False
        ob.data.materials.append(principled_mat(name + "Mat", col, rough=0.3, emit=4.0))
        # Only display 3D trajectory ribbons during Act 4 bird's-eye overview (frames 433..576)
        ob.hide_render = True
        ob.keyframe_insert(data_path="hide_render", frame=1)
        ob.hide_render = False
        ob.keyframe_insert(data_path="hide_render", frame=433)
        sc.collection.objects.link(ob)
        obs.append(ob)
    return obs


def main() -> None:
    sc = setup_cycles_rtx4070_only()
    build_austin_city(sc)

    bs_p = Vector(DATA["bs_pos"])
    veh_pts = [Vector(p) for p in DATA["veh_pos"]]
    uav_pts = [Vector(p) for p in DATA["uav_pos"]]

    build_isac_bs(sc, bs_p)
    car = build_vehicle(sc)
    uav, rotors = build_quadcopter_uav(sc)
    build_trajectory_ribbons(sc, uav_pts, veh_pts)

    beam_uav = create_beam_cone("ISAC_UAV_RadarBeam", emission_beam_mat("UAVBeamMat", (1.0, 0.28, 0.38), strength=4.2, alpha=0.22), r_start=0.14, r_end=0.52)
    beam_veh = create_beam_cone("ISAC_Veh_CommsRadarBeam", emission_beam_mat("VehBeamMat", (0.10, 0.88, 1.0), strength=4.5, alpha=0.24), r_start=0.14, r_end=0.68)

    bs_ap = bs_p + Vector((0.35, 0.0, 0.0))

    for f in range(1, N_FRAMES + 1, 2):
        u = (f - 1) / float(N_FRAMES - 1) * 31.0
        i0 = int(math.floor(min(max(u, 0.0), 30.0)))
        fr = min(max(u - i0, 0.0), 1.0)

        pv = veh_pts[i0].lerp(veh_pts[i0 + 1], fr)
        tv = (veh_pts[min(i0 + 1, 31)] - veh_pts[max(i0, 0)]).normalized()
        car.location = (pv.x, pv.y, 0.03)
        car.rotation_euler = (0.0, 0.0, math.atan2(tv.y, tv.x))
        car.keyframe_insert(data_path="location", frame=f)
        car.keyframe_insert(data_path="rotation_euler", frame=f)

        pu = uav_pts[i0].lerp(uav_pts[i0 + 1], fr)
        tu = (uav_pts[min(i0 + 1, 31)] - uav_pts[max(i0, 0)]).normalized()
        # Slight aerodynamic forward pitch on quadcopter
        uav.location = pu
        uav.rotation_euler = (math.radians(5.0), math.radians(7.0), math.atan2(tu.y, tu.x))
        uav.keyframe_insert(data_path="location", frame=f)
        uav.keyframe_insert(data_path="rotation_euler", frame=f)

        for r_i, rp in enumerate(rotors):
            spin_dir = 1.0 if (r_i % 2 == 0) else -1.0
            rp.rotation_euler = (0.0, 0.0, spin_dir * f * 1.15 + r_i * 0.8)
            rp.keyframe_insert(data_path="rotation_euler", frame=f)

        # Terminate sensing beam 1.4 m before UAV hub so all 4 spinning carbon rotors remain crisp & unobstructed
        uav_dir = (pu - bs_ap).normalized()
        aim_beam(beam_uav, bs_ap, pu - uav_dir * 1.4, f)
        aim_beam(beam_veh, bs_ap, Vector((pv.x, pv.y, 1.45)), f)

    # 3-Act Collision-Free Cinematic Camera Choreography down Congress Ave & East 4th St centerlines
    cam_data = bpy.data.cameras.new("ISAC_CinemaCam")
    cam_data.lens = 30.0
    cam_data.clip_end = 4000.0
    cam = bpy.data.objects.new("ISAC_CinemaCam", cam_data)
    sc.collection.objects.link(cam)
    sc.camera = cam

    tgt = bpy.data.objects.new("ISAC_CamTarget", None)
    sc.collection.objects.link(tgt)
    trk = cam.constraints.new(type="TRACK_TO")
    trk.target = tgt
    trk.track_axis = "TRACK_NEGATIVE_Z"
    trk.up_axis = "UP_Y"

    u_e4 = Vector((0.9546, -0.2980, 0.0)).normalized()
    u_cg = Vector((0.2980,  0.9546, 0.0)).normalized()
    cam_keys = [
        # Act 1 (1..132, 5.5 s): Unhurried macro orbit of Dual-Aperture ISAC Base Station + EBG Decoupler + AUP-ZU3
        (1,   Vector((-2.4, 72.2, 16.2)), bs_p + Vector((0.2, 0.0, -0.1))),
        (120, Vector((2.8,  75.0, 19.8)), bs_p + Vector((0.2, -1.5, -0.5))),
        # Act 2 (133..264, 5.5 s): Congress Ave tracking dolly following Connected 64-QAM Vehicle driving North
        (156, veh_pts[7]  + u_cg * 11.0 + Vector((4.5, 0.0, 4.8)), veh_pts[8]  + Vector((0.0, 0.0, 1.4))),
        (254, veh_pts[14] + u_cg * 10.5 + Vector((4.2, 0.0, 5.2)), veh_pts[15] + Vector((0.0, 0.0, 1.4))),
        # Act 3 (265..432, 7.0 s): Open East 4th St canyon aerial chase behind 4-rotor Quadcopter Delivery UAV
        (292, uav_pts[15] - u_e4 * 9.5  + Vector((-0.8, 2.2, 2.8)), uav_pts[16] + u_e4 * 4.0 - Vector((0, 0, 1.2))),
        (422, uav_pts[24] - u_e4 * 10.5 + Vector((-1.0, 2.5, 3.2)), uav_pts[25] + u_e4 * 4.0 - Vector((0, 0, 1.5))),
        # Act 4 (433..576, 6.0 s): Unhurried NW-intersection aerial overview of Congress Ave & East 4th St silicon tracks
        (468, Vector((-14.0, 106.0, 96.0)),  Vector((10.0, 56.0, 10.0))),
        (576, Vector((-8.0,  115.0, 114.0)), Vector((14.0, 54.0, 10.0))),
    ]
    for fk, cp, tp in cam_keys:
        cam.location = cp
        tgt.location = tp
        cam.keyframe_insert(data_path="location", frame=fk)
        tgt.keyframe_insert(data_path="location", frame=fk)

    set_interp(cam, "BEZIER")
    set_interp(tgt, "BEZIER")

    if STILL is not None:
        sc.frame_set(STILL)
        sc.render.filepath = str(RENDERS / f"still_{STILL:04d}.png")
        bpy.ops.render.render(write_still=True)
    else:
        for f in range(FSTART, FEND + 1):
            sc.frame_set(f)
            sc.render.filepath = str(RENDERS / f"frame_{f:04d}.png")
            bpy.ops.render.render(write_still=True)


if __name__ == "__main__":
    main()
