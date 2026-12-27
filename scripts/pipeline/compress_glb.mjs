import fs from 'node:fs';
import path from 'node:path';
import { NodeIO } from '@gltf-transform/core';
import { ALL_EXTENSIONS } from '@gltf-transform/extensions';
import { dedup, prune, quantize, weld } from '@gltf-transform/functions';

const WORKSPACE = '/Users/l/.t3/projects/abb-virtual-lab';
const IN_GLB = path.join(WORKSPACE, 'scripts', 'pipeline', 'workstation_clean.glb');
const OUT_GLB = path.join(WORKSPACE, 'src', 'assets', 'workstation.glb');

async function main() {
  const io = new NodeIO().registerExtensions(ALL_EXTENSIONS);
  const doc = await io.read(IN_GLB);

  await doc.transform(
    dedup(),
    prune(),
    weld({ tolerance: 0.0005 }),
    quantize({
      quantizePosition: 12,
      quantizeNormal: 8,
    })
  );

  await io.write(OUT_GLB, doc);
  const sz = fs.statSync(OUT_GLB).size;
  console.log(`SUCCESS! Native-GLTF (zero-decoder, file:// safe) GLB: ${OUT_GLB} (${(sz / 1024 / 1024).toFixed(2)} MB)`);
}

main().catch((e) => {
  console.error(e);
  process.exit(1);
});
