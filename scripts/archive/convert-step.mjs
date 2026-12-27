import fs from 'node:fs';
import path from 'node:path';
import occtimportjs from 'occt-import-js';
import { Document, NodeIO } from '@gltf-transform/core';
import { ALL_EXTENSIONS } from '@gltf-transform/extensions';
import { dedup, prune, quantize, draco } from '@gltf-transform/functions';
import draco3d from 'draco3dgltf';

const WORKSPACE = '/Users/l/.t3/projects/abb-virtual-lab';
const STEP_PATH = path.join(WORKSPACE, 'cad', 'MK-RKH01-00-00 工业机器人操作与运维工作站.STEP');
const OUT_DIR = path.join(WORKSPACE, 'src', 'assets');
fs.mkdirSync(OUT_DIR, { recursive: true });

// Skip invisible internal parts (electrical cabinet internals, tiny fasteners, etc.)
const SKIP_NODE_PATTERNS = [
  /PLCFX2N/i,
  /LC1D/i,
  /GA300T/i,
  /GAFC300/i,
  /GAFR300/i,
  /GAL300/i,
  /PC401/i,
  /PC601/i,
  /PC602/i,
  /PL401/i,
  /PMF4-M5/i,
  /GB.*276-94/i,
  /ACA-0806/i,
  /MF25-M/i,
  /4V210/i,
  /4V220/i,
  /4V230/i,
  /DMSG_GN/i,
  /KCM12/i,
];

function shouldSkipNode(name) {
  if (!name) return false;
  // Detect electrical control cabinet (133 internal subparts)
  if (name.includes('13-00') === false && name.includes('电气控制')) return true;
  for (const re of SKIP_NODE_PATTERNS) {
    if (re.test(name)) return true;
  }
  return false;
}

// Classify meshes into semantic groups for rigging and scene interactivity
function classifyPath(pathNames) {
  const joined = pathNames.join(' / ');

  // Skip internal electrical cabinet sub-assembly (gbk mojibake safe check: check child count or specific names)
  // Robot links
  if (joined.includes('IRB120_3-58_IRC5_Base_rev0')) return 'robot_base';
  if (joined.includes('IRB120_3-58_IRC5_Link1_rev0')) return 'robot_link1';
  if (joined.includes('IRB120_3-58_IRC5_Link2_rev0')) return 'robot_link2';
  if (joined.includes('IRB120_3-58_IRC5_Link3_rev0')) return 'robot_link3';
  if (joined.includes('IRB120_3-58_IRC5_Link4_rev0')) return 'robot_link4';
  if (joined.includes('IRB120_3-58_IRC5_Link5_rev0')) return 'robot_link5';
  if (joined.includes('IRB120_3-58_IRC5_Link6_rev0')) return 'robot_link6';
  // Tool changer master flange mounted on Link6
  if (joined.includes('RKH01-01-00') && (joined.includes('6kg12') || joined.includes('RKH01-01-01'))) {
    return 'robot_flange_extra';
  }
  if (joined.includes('RKH01-01-04')) return 'robot_link3'; // solenoid bracket mounted on arm

  // Tools in quick-change rack
  if (joined.includes('RKH01-02-01')) return 'tool_welder';
  if (joined.includes('RKH01-02-02')) return 'tool_glue_pen';
  if (joined.includes('RKH01-02-03')) return 'tool_gripper';
  if (joined.includes('RKH01-02-04')) return 'tool_suction';

  // Key interactive stations (kept as named groups so we can measure exact bounding boxes!)
  if (joined.includes('RKH01-03-01')) return 'station_glue_board';
  if (joined.includes('RKH01-03-02')) return 'station_tcp_needle';
  if (joined.includes('RKH01-04-03')) return 'station_pallet_table';
  if (joined.includes('RKH01-04-07')) return 'station_pallet_chute';
  if (joined.includes('RKH01-04-09A') || joined.includes('RKH01-04-09B') || joined.includes('RKH01-04-09C') || joined.includes('RKH01-04-09D')) {
    return 'pallet_workpieces';
  }
  if (joined.includes('RKH01-05-00')) return 'station_vision';
  if (joined.includes('RKH01-07-00')) return 'station_assembly_rack';
  if (joined.includes('RKH01-08-00')) return 'station_welding';
  if (joined.includes('RKH01-09-00')) return 'station_smart_warehouse';
  if (joined.includes('RKH01-11-00')) return 'station_hmi_panel';

  return 'workstation_static';
}

function createBBox() {
  return {
    min: [Infinity, Infinity, Infinity],
    max: [-Infinity, -Infinity, -Infinity],
    count: 0,
  };
}

function expandBBox(bbox, posArray) {
  for (let i = 0; i < posArray.length; i += 3) {
    const x = posArray[i];
    const y = posArray[i + 1];
    const z = posArray[i + 2];
    if (x < bbox.min[0]) bbox.min[0] = x;
    if (y < bbox.min[1]) bbox.min[1] = y;
    if (z < bbox.min[2]) bbox.min[2] = z;
    if (x > bbox.max[0]) bbox.max[0] = x;
    if (y > bbox.max[1]) bbox.max[1] = y;
    if (z > bbox.max[2]) bbox.max[2] = z;
  }
  bbox.count += posArray.length / 3;
}

function bboxSummary(bbox) {
  if (bbox.count === 0) return null;
  const center = [
    (bbox.min[0] + bbox.max[0]) / 2,
    (bbox.min[1] + bbox.max[1]) / 2,
    (bbox.min[2] + bbox.max[2]) / 2,
  ];
  const size = [
    bbox.max[0] - bbox.min[0],
    bbox.max[1] - bbox.min[1],
    bbox.max[2] - bbox.min[2],
  ];
  return {
    min: bbox.min.map((v) => Number(v.toFixed(2))),
    max: bbox.max.map((v) => Number(v.toFixed(2))),
    center: center.map((v) => Number(v.toFixed(2))),
    size: size.map((v) => Number(v.toFixed(2))),
    verts: bbox.count,
  };
}

async function main() {
  console.log('Loading occt-import-js WASM...');
  const occt = await occtimportjs();

  console.log('Reading STEP file (147 MB)...');
  const t0 = Date.now();
  const fileBuffer = fs.readFileSync(STEP_PATH);

  // Use coarser tessellation so 147MB STEP stays lightweight & fast for WebGL
  const params = {
    linearUnit: 'millimeter',
    linearDeflectionType: 'bounding_box_ratio',
    linearDeflection: 0.004,
    angularDeflection: 0.65,
  };
  const result = occt.ReadStepFile(fileBuffer, params);
  if (!result.success) {
    throw new Error('Failed to parse STEP file');
  }
  console.log(`Parsed STEP in ${((Date.now() - t0) / 1000).toFixed(1)}s. Total raw meshes: ${result.meshes.length}`);

  // Traverse node tree to see structure and classify each mesh
  const meshGroup = new Map();
  const skippedMeshes = new Set();
  const groupStats = {};

  function walk(node, pathNames, depth, skipping) {
    const name = node.name || '';
    const curPath = [...pathNames, name];

    // Skip the huge internal electrical cabinet node (has ~133 children under RKH01-13-00)
    const isElecCabinet =
      depth === 2 &&
      pathNames.some((p) => p.includes('RKH01-13-00')) &&
      (node.children?.length || 0) > 50;

    const skip = skipping || isElecCabinet || shouldSkipNode(name);

    if (depth <= 2) {
      console.log(
        `${'  '.repeat(depth)}[d=${depth}] name="${name}" meshes=${node.meshes?.length || 0} children=${node.children?.length || 0}${skip ? ' [SKIP]' : ''}`
      );
    }

    const group = classifyPath(curPath);
    if (node.meshes) {
      for (const mIdx of node.meshes) {
        if (skip) {
          skippedMeshes.add(mIdx);
        } else {
          meshGroup.set(mIdx, group);
          groupStats[group] = (groupStats[group] || 0) + 1;
        }
      }
    }
    if (node.children) {
      for (const child of node.children) {
        walk(child, curPath, depth + 1, skip);
      }
    }
  }

  walk(result.root, [], 0, false);
  console.log('Skipped meshes:', skippedMeshes.size);
  console.log('Group mesh counts:', groupStats);

  // Measure bounding boxes per group (in raw STEP mm coordinates)
  const groupBBoxes = {};
  const individualWorkpieceBBoxes = [];

  for (let i = 0; i < result.meshes.length; i++) {
    if (skippedMeshes.has(i)) continue;
    const grp = meshGroup.get(i) || 'workstation_static';
    const mesh = result.meshes[i];
    const pos = mesh.attributes?.position?.array;
    if (!pos || pos.length === 0) continue;
    if (!groupBBoxes[grp]) groupBBoxes[grp] = createBBox();
    expandBBox(groupBBoxes[grp], pos);

    if (grp === 'pallet_workpieces') {
      const wb = createBBox();
      expandBBox(wb, pos);
      individualWorkpieceBBoxes.push({ meshIndex: i, name: mesh.name, color: mesh.color, ...bboxSummary(wb) });
    }
  }

  const meta = {
    groups: {},
    workpieces: individualWorkpieceBBoxes,
  };
  for (const [k, bb] of Object.entries(groupBBoxes)) {
    meta.groups[k] = bboxSummary(bb);
  }

  fs.writeFileSync(path.join(OUT_DIR, 'scene-meta.json'), JSON.stringify(meta, null, 2));
  console.log('\n--- Key Group Bounding Boxes (STEP raw mm) ---');
  for (const k of Object.keys(meta.groups).sort()) {
    const g = meta.groups[k];
    console.log(`  ${k}: center=${JSON.stringify(g.center)} size=${JSON.stringify(g.size)} verts=${g.verts}`);
  }

  // Build GLB grouped by semantic group and merged by quantized color inside each group!
  // We convert coordinates to meters (scale 0.001) while keeping raw STEP orientation (we'll align in viewer or here once we inspect axes).
  console.log('\nBuilding optimized GLB...');
  const doc = new Document();
  const buffer = doc.createBuffer();
  const scene = doc.createScene('MK-RKH01');

  // Bucket meshes by (group, colorKey) to dramatically reduce draw calls!
  const buckets = new Map();
  let totalVerts = 0;
  let totalTris = 0;

  for (let i = 0; i < result.meshes.length; i++) {
    if (skippedMeshes.has(i)) continue;
    const mesh = result.meshes[i];
    const pos = mesh.attributes?.position?.array;
    const idx = mesh.index?.array;
    if (!pos || !idx || pos.length === 0 || idx.length === 0) continue;

    const grp = meshGroup.get(i) || 'workstation_static';
    // Skip pallet_workpieces from static GLB? No, keep them in group or let viewer spawn/control interactive ones;
    // actually keeping them in a separate node lets us hide originals and replace with interactive physics workpieces if desired!
    const col = mesh.color || [0.75, 0.77, 0.8];
    const r = Math.round(col[0] * 20) / 20;
    const g = Math.round(col[1] * 20) / 20;
    const b = Math.round(col[2] * 20) / 20;
    const colorKey = `${r.toFixed(2)}_${g.toFixed(2)}_${b.toFixed(2)}`;
    const bucketKey = `${grp}::${colorKey}`;

    if (!buckets.has(bucketKey)) {
      buckets.set(bucketKey, {
        group: grp,
        color: [r, g, b],
        positions: [],
        normals: [],
        indices: [],
        vertOffset: 0,
      });
    }
    const bucket = buckets.get(bucketKey);
    const norm = mesh.attributes?.normal?.array;
    const nVerts = pos.length / 3;
    for (let v = 0; v < pos.length; v++) {
      bucket.positions.push(pos[v] * 0.001); // mm -> meters
    }
    if (norm && norm.length === pos.length) {
      for (let v = 0; v < norm.length; v++) {
        bucket.normals.push(norm[v]);
      }
    } else {
      for (let v = 0; v < pos.length; v += 3) {
        bucket.normals.push(0, 1, 0);
      }
    }
    const off = bucket.vertOffset;
    for (let k = 0; k < idx.length; k++) {
      bucket.indices.push(idx[k] + off);
    }
    bucket.vertOffset += nVerts;
    totalVerts += nVerts;
    totalTris += idx.length / 3;
  }

  console.log(`Merged into ${buckets.size} primitives. Verts=${totalVerts}, Tris=${totalTris}`);

  // Create group nodes and materials
  const groupNodes = new Map();
  const matCache = new Map();

  for (const [, bucket] of buckets) {
    if (!groupNodes.has(bucket.group)) {
      const node = doc.createNode(bucket.group);
      scene.addChild(node);
      groupNodes.set(bucket.group, node);
    }
    const parentNode = groupNodes.get(bucket.group);

    const colKey = bucket.color.join(',');
    let mat = matCache.get(colKey);
    if (!mat) {
      const isRobot = bucket.group.startsWith('robot_');
      mat = doc
        .createMaterial(`mat_${colKey}`)
        .setBaseColorFactor([...bucket.color, 1])
        .setMetallicFactor(isRobot ? 0.25 : 0.35)
        .setRoughnessFactor(isRobot ? 0.42 : 0.55);
      matCache.set(colKey, mat);
    }

    const posAcc = doc.createAccessor().setType('VEC3').setArray(new Float32Array(bucket.positions)).setBuffer(buffer);
    const normAcc = doc.createAccessor().setType('VEC3').setArray(new Float32Array(bucket.normals)).setBuffer(buffer);
    const idxArray =
      bucket.vertOffset > 65535 ? new Uint32Array(bucket.indices) : new Uint16Array(bucket.indices);
    const idxAcc = doc.createAccessor().setType('SCALAR').setArray(idxArray).setBuffer(buffer);

    const prim = doc
      .createPrimitive()
      .setAttribute('POSITION', posAcc)
      .setAttribute('NORMAL', normAcc)
      .setIndices(idxAcc)
      .setMaterial(mat);

    let meshObj = parentNode.getMesh();
    if (!meshObj) {
      meshObj = doc.createMesh(bucket.group);
      parentNode.setMesh(meshObj);
    }
    meshObj.addPrimitive(prim);
  }

  // Apply Draco compression for dramatic file size reduction
  console.log('Compressing with Draco...');
  await doc.transform(
    dedup(),
    prune(),
    draco({
      method: 'edgebreaker',
      encodeSpeed: 5,
      decodeSpeed: 5,
      quantizePosition: 12,
      quantizeNormal: 8,
    })
  );

  const io = new NodeIO()
    .registerExtensions(ALL_EXTENSIONS)
    .registerDependencies({
      'draco3d.encoder': await draco3d.createEncoderModule(),
      'draco3d.decoder': await draco3d.createDecoderModule(),
    });

  const outGlbPath = path.join(OUT_DIR, 'workstation.glb');
  await io.write(outGlbPath, doc);
  const stat = fs.statSync(outGlbPath);
  console.log(`SUCCESS! Wrote ${outGlbPath} (${(stat.size / 1024 / 1024).toFixed(2)} MB)`);
}

main().catch((err) => {
  console.error(err);
  process.exit(1);
});
