import os
import json
import trimesh
import numpy as np

WORKSPACE = "/Users/l/.t3/projects/abb-virtual-lab"
RAW_GLB = os.path.join(WORKSPACE, "scripts", "pipeline", "workstation_raw.glb")
CLEAN_GLB = os.path.join(WORKSPACE, "scripts", "pipeline", "workstation_clean.glb")
META_JSON = os.path.join(WORKSPACE, "src", "assets", "scene-meta.json")
os.makedirs(os.path.dirname(META_JSON), exist_ok=True)

scene = trimesh.load(RAW_GLB)

# Exact Robot Base world transform (from IRB120_3-58_IRC5_Base_rev0):
# p_world = R_base @ p_robot + t_base
R_BASE = np.array([
    [0.0, 1.0, 0.0],
    [0.0, 0.0, 1.0],
    [1.0, 0.0, 0.0],
], dtype=np.float64)
T_BASE = np.array([0.1395, 0.7165, -0.1195], dtype=np.float64)

M_BASE = np.eye(4, dtype=np.float64)
M_BASE[:3, :3] = R_BASE
M_BASE[:3, 3] = T_BASE

# Find exact Link6 world matrix so we can attach the 6kg12 master flange & adapter to Link6 local frame!
M_LINK6_WORLD = None
for node_name in scene.graph.nodes_geometry:
    mat, geom_name = scene.graph[node_name]
    if geom_name == "IRB120_3-58_IRC5_Link6_rev0":
        M_LINK6_WORLD = mat.copy()
        break

M_LINK6_INV = np.linalg.inv(M_LINK6_WORLD) if M_LINK6_WORLD is not None else np.eye(4)

# Skip internal electrical cabinet junk (below tabletop Y < 0.70, not visible or huge polycount)
SKIP_SUBSTRINGS = [
    "LRS-50-24",
    "PLCFX2N",
    "LC1D",
    "GA300T",
    "GAFC300",
    "GAFR300",
    "GAL300",
    "00012a1200",
    "00012a1800",
    "00012-1",
    "00013_",
    "0001-1",
    "4V210",
    "4V220",
    "4V230",
    "DMSG_GN",
    "KCM12",
    "ACA-0806",
    "PC401",
    "PC601",
    "PC602",
    "PL401",
    "PMF4-M5",
    "276-94",
    "Jian pan",
]

def get_rgba(mesh):
    try:
        vis = mesh.visual
        if hasattr(vis, "material") and hasattr(vis.material, "baseColorFactor") and vis.material.baseColorFactor is not None:
            c = np.array(vis.material.baseColorFactor, dtype=float)
            if c.max() > 1.0:
                c = c / 255.0
            return tuple(np.round(c[:3] * 12) / 12)
        if hasattr(vis, "main_color") and vis.main_color is not None:
            c = np.array(vis.main_color[:3], dtype=float) / 255.0
            return tuple(np.round(c * 12) / 12)
    except Exception:
        pass
    return (0.75, 0.75, 0.78)

# Collect grouped meshes:
# - robot_base, robot_link1..6 (in Robot Base zero-pose frame!)
# - workstation_static (in glTF World frame)
# - hide original movable pallet workpieces on the pallet table? Keep chute workpieces or replace with interactive ones!
buckets = {}  # (group_name, rgb_tuple) -> list of trimesh.Trimesh

skipped = 0
kept = 0

def add_to_bucket(group, mesh, transform_mat):
    m = mesh.copy()
    m.apply_transform(transform_mat)
    # Remove unused attributes for clean concatenation
    rgb = get_rgba(mesh)
    key = (group, rgb)
    buckets.setdefault(key, []).append(m)

for node_name in scene.graph.nodes_geometry:
    mat, geom_name = scene.graph[node_name]
    geom = scene.geometry[geom_name]
    if len(geom.faces) == 0:
        continue

    # 1. IRB 120 Links (already in exact Robot Base zero-pose local coords!)
    if "IRB120_3-58_IRC5_Base_rev0" in geom_name:
        add_to_bucket("robot_base", geom, np.eye(4))
        kept += 1
        continue
    matched_link = None
    for idx in range(1, 7):
        if f"IRB120_3-58_IRC5_Link{idx}_rev0" in geom_name:
            matched_link = f"robot_link{idx}"
            break
    if matched_link:
        # Keep in exact Robot Base zero-pose local coords (identity transform!)
        add_to_bucket(matched_link, geom, np.eye(4))
        kept += 1
        continue

    # Master quick-change flange & finger cylinder adapter mounted on Link6 -> transform into Link6 local frame!
    if "RKH01-01-01" in geom_name or ("6kg12" in geom_name and mat[1, 3] > 1.05):
        rel_mat = M_LINK6_INV @ mat
        add_to_bucket("robot_link6", geom, rel_mat)
        kept += 1
        continue

    # Skip solenoid valve mounted on arm in bent pose (RKH01-01-04) so it doesn't float when robot moves
    if "RKH01-01-04" in geom_name or "RKH01-01-03" in geom_name:
        skipped += 1
        continue

    # Skip pallet workpieces on the pallet table (we spawn interactive controllable workpieces at exact positions!)
    if "RKH01-04-09" in geom_name:
        # Only skip the ones inside the palletizing station (X_w < 0.0)
        corners = trimesh.transformations.transform_points(trimesh.bounds.corners(geom.bounds), mat)
        if corners[:, 0].mean() < 0.0:
            skipped += 1
            continue

    # Skip internal electrical cabinet junk
    if any(s in geom_name for s in SKIP_SUBSTRINGS):
        skipped += 1
        continue

    # Also skip anything strictly inside the closed lower electrical cabinet (Y_max < 0.66 and X between -0.35 and 0.65 and Z between -0.45 and 0.45)
    corners = trimesh.transformations.transform_points(trimesh.bounds.corners(geom.bounds), mat)
    wmin, wmax = corners.min(axis=0), corners.max(axis=0)
    if wmax[1] < 0.65 and wmin[1] > 0.12 and wmin[0] > -0.65 and wmax[0] < 0.75 and wmin[2] > -0.48 and wmax[2] < 0.48:
        # Keep big structural panels (size > 0.4m), skip small internal DIN components
        size = wmax - wmin
        if size.max() < 0.35:
            skipped += 1
            continue

    add_to_bucket("workstation_static", geom, mat)
    kept += 1

print(f"Kept {kept} nodes, skipped {skipped} internal/redundant nodes. Buckets: {len(buckets)}")

# Build clean trimesh.Scene with proper PBR materials
out_scene = trimesh.Scene()
total_faces = 0

# Group color overrides for crisp ABB industrial look
for (group, rgb), mesh_list in sorted(buckets.items()):
    merged = trimesh.util.concatenate(mesh_list)
    # Remove duplicate vertices slightly and fix normals
    merged.merge_vertices(merge_tex=False, merge_norm=False)
    total_faces += len(merged.faces)

    r, g, b = rgb
    # Make ABB IRB 120 body clean ABB Graphite White / Orange accents if default grey
    if group.startswith("robot_"):
        mat_pbr = trimesh.visual.material.PBRMaterial(
            name=f"mat_{group}_{int(r*255)}_{int(g*255)}_{int(b*255)}",
            baseColorFactor=[int(r * 255), int(g * 255), int(b * 255), 255],
            metallicFactor=0.22,
            roughnessFactor=0.38,
        )
    else:
        mat_pbr = trimesh.visual.material.PBRMaterial(
            name=f"mat_{group}_{int(r*255)}_{int(g*255)}_{int(b*255)}",
            baseColorFactor=[int(r * 255), int(g * 255), int(b * 255), 255],
            metallicFactor=0.32,
            roughnessFactor=0.52,
        )
    merged.visual = trimesh.visual.TextureVisuals(material=mat_pbr)
    node_name = f"{group}__{int(r*100)}_{int(g*100)}_{int(b*100)}"
    out_scene.add_geometry(merged, node_name=node_name, geom_name=node_name)

print(f"Total merged faces before Draco: {total_faces}")
out_scene.export(CLEAN_GLB)
print(f"Exported clean GLB: {CLEAN_GLB} ({os.path.getsize(CLEAN_GLB)/1024/1024:.2f} MB)")

# Compute exact calibrated station coordinates in Robot Base frame (mm)
def world_to_robot_mm(w):
    p_r = R_BASE.T @ (np.array(w, dtype=float) - T_BASE)
    return [round(float(v * 1000.0), 1) for v in p_r]

# Measure exact board, needle, pallet table, chute from raw scene
def measure_world_bounds(prefix):
    pts = []
    for node_name in scene.graph.nodes_geometry:
        mat, geom_name = scene.graph[node_name]
        if prefix in geom_name:
            geom = scene.geometry[geom_name]
            wc = trimesh.transformations.transform_points(trimesh.bounds.corners(geom.bounds), mat)
            pts.append(wc)
    if not pts:
        return None
    allp = np.vstack(pts)
    return allp.min(axis=0), allp.max(axis=0)

board_min, board_max = measure_world_bounds("RKH01-03-01")
needle_min, needle_max = measure_world_bounds("RKH01-03-02")
ptable_min, ptable_max = measure_world_bounds("RKH01-04-03")
pchute_min, pchute_max = measure_world_bounds("RKH01-04-07")

# Pick a comfortable reachable center on the programming learning board (inner half toward robot!)
# Board world X in [0.3744, 0.7744], Z in [-0.295, -0.045], top Y = 0.8485
# Use X_w = 0.50 (y_r = +360.5 mm), Z_w = -0.17 (x_r = -50.5 mm), Y_w = 0.8485 (z_r = 132.0 mm)
board_center_w = [0.505, float(board_max[1]), float((board_min[2] + board_max[2]) / 2)]
needle_tip_w = [float((needle_min[0] + needle_max[0]) / 2), float(needle_max[1]), float((needle_min[2] + needle_max[2]) / 2)]
# Chute exit pick point (closest to pallet table)
chute_pick_w = [float(pchute_max[0] - 0.055), float(ptable_max[1] + 0.008), float((pchute_min[2] + pchute_max[2]) / 2)]
# Pallet table first placement corner (reachable)
pallet_origin_w = [float(ptable_max[0] - 0.04), float(ptable_max[1] + 0.008), float(ptable_min[2] + 0.018)]

meta = {
    "robotBaseWorld": {
        "position": [0.1395, 0.7165, -0.1195],
        "rotationAxes": "X_w=y_r, Y_w=z_r, Z_w=x_r"
    },
    "stationsRobotMm": {
        "boardCenter": world_to_robot_mm(board_center_w),
        "tcpNeedleTip": world_to_robot_mm(needle_tip_w),
        "palletPickPos": world_to_robot_mm(chute_pick_w),
        "palletPlaceOrigin": world_to_robot_mm(pallet_origin_w),
        "tableSurfaceZ": -12.0,
    },
    "stationsWorldM": {
        "boardBounds": [np.round(board_min, 4).tolist(), np.round(board_max, 4).tolist()],
        "needleTip": [round(v, 4) for v in needle_tip_w],
        "palletTableBounds": [np.round(ptable_min, 4).tolist(), np.round(ptable_max, 4).tolist()],
        "chuteBounds": [np.round(pchute_min, 4).tolist(), np.round(pchute_max, 4).tolist()],
    }
}

with open(META_JSON, "w") as f:
    json.dump(meta, f, indent=2)

print("\nCalibrated Robot Base Coordinates (mm):")
print(json.dumps(meta["stationsRobotMm"], indent=2))
