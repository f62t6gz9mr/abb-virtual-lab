import os
import time
import json
import cascadio
import trimesh
import numpy as np

WORKSPACE = "/Users/l/.t3/projects/abb-virtual-lab"
STEP_PATH = os.path.join(WORKSPACE, "cad", "MK-RKH01-00-00 工业机器人操作与运维工作站.STEP")
RAW_GLB = os.path.join(WORKSPACE, "scripts", "pipeline", "workstation_raw.glb")

t0 = time.time()
print("Converting STEP -> raw GLB via cascadio (native OCCT)...")
# tol_linear in meters or mm depending on STEP units; try 0.002 / 0.5 rad
# First inspect cascadio.step_to_glb signature
import inspect
print("cascadio.step_to_glb sig:", inspect.signature(cascadio.step_to_glb))

ok = cascadio.step_to_glb(
    STEP_PATH,
    RAW_GLB,
    tol_linear=0.2,
    tol_angular=0.2,
    tol_relative=False,
    merge_primitives=True,
    use_parallel=True,
)
print(f"Done in {time.time() - t0:.1f}s, ok={ok}, size={os.path.getsize(RAW_GLB)/1024/1024:.2f} MB")

scene = trimesh.load(RAW_GLB)
print(f"Loaded trimesh Scene: {len(scene.geometry)} geometries, {len(scene.graph.nodes)} graph nodes")

# Dump node names and bounds of key nodes
nodes_info = []
for node_name in scene.graph.nodes_geometry:
    try:
        mat, geom_name = scene.graph[node_name]
        geom = scene.geometry[geom_name]
        b = geom.bounds
        if b is None:
            continue
        # Transform 8 corners to world space
        corners = trimesh.bounds.corners(b)
        wc = trimesh.transformations.transform_points(corners, mat)
        wmin = wc.min(axis=0)
        wmax = wc.max(axis=0)
        wcenter = (wmin + wmax) / 2
        wsize = wmax - wmin
        nodes_info.append({
            "node": node_name,
            "geom": geom_name,
            "verts": len(geom.vertices),
            "faces": len(geom.faces),
            "min": [round(float(x), 4) for x in wmin],
            "max": [round(float(x), 4) for x in wmax],
            "center": [round(float(x), 4) for x in wcenter],
            "size": [round(float(x), 4) for x in wsize],
        })
    except Exception as e:
        pass

print(f"Total geometry nodes measured: {len(nodes_info)}")
print("Sample first 30 node names:")
for info in nodes_info[:30]:
    print(" ", info["node"], "->", info["geom"], f"verts={info['verts']} center={info['center']} size={info['size']}")

with open(os.path.join(WORKSPACE, "scripts", "pipeline", "raw_nodes.json"), "w") as f:
    json.dump(nodes_info, f, indent=2, ensure_ascii=False)

# Print matching IRB120 and RKH01 nodes
print("\n--- Matching IRB120 / RKH01 nodes ---")
for info in nodes_info:
    n = info["node"] + " " + info["geom"]
    if any(k in n for k in ["IRB120", "RKH01-01", "RKH01-02", "RKH01-03", "RKH01-04", "RKH01-05", "RKH01-07", "RKH01-08", "RKH01-09"]):
        print(f"  {info['node']} | verts={info['verts']} | min={info['min']} max={info['max']} center={info['center']}")
