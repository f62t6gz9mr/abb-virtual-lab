import fs from 'node:fs';
import { NodeIO } from '@gltf-transform/core';
import { ALL_EXTENSIONS } from '@gltf-transform/extensions';
import { MeshoptSimplifier } from 'meshoptimizer';
import { simplify, weld, dequantize, quantize } from '@gltf-transform/functions';
const W='/Users/l/.t3/projects/abb-virtual-lab';
const IN=process.env.IN||W+'/scripts/pipeline/workstation.backup.glb', OUT=process.env.OUT||W+'/scripts/pipeline/workstation_refined.glb';
const io=new NodeIO().registerExtensions(ALL_EXTENSIONS);
const doc=await io.read(IN);
if(process.env.LIST){
 for(const n of doc.getRoot().listNodes()){const m=n.getMesh(); if(!m)continue;
  for(const p of m.listPrimitives()){const mat=p.getMaterial();const idx=p.getIndices();
   console.log(n.getName(),idx?idx.getCount()/3:0,mat.getBaseColorFactor().map(v=>v.toFixed(2)).join(','),mat.getMetallicFactor(),mat.getRoughnessFactor());}}
 process.exit(0);}
await MeshoptSimplifier.ready;
const RATIO=+process.env.RATIO||0.3, ERR=+process.env.ERR||0.0008;
const held=[];
for(const n of doc.getRoot().listNodes()){const m=n.getMesh(); if(m && !n.getName().startsWith('workstation_static')){held.push([n,m]);n.setMesh(null);}}
await doc.transform(dequantize(), weld({tolerance:0.00005}), simplify({simplifier:MeshoptSimplifier, ratio:RATIO, error:ERR, lockBorder:true}));
for(const [n,m] of held) n.setMesh(m);
// ---- ABB industrial light palette ----
const hsv=([r,g,b])=>{const mx=Math.max(r,g,b),mn=Math.min(r,g,b);return {v:mx,s:mx?(mx-mn)/mx:0};};
const lerp=(a,b,t)=>a+(b-a)*t;
for(const mat of doc.getRoot().listMaterials()){
 const [r,g,b]=mat.getBaseColorFactor(); const {v,s}=hsv([r,g,b]);
 const robot = false;
 let c, met, rough;
 if(s<0.18){ // neutral greys
  if(v>0.95){c=[0.90,0.92,0.94];met=0.08;rough=0.42;}      // ABB white
  else if(v>0.70){c=[0.76,0.79,0.83];met=0.78;rough=0.34;} // brushed aluminium
  else if(v>0.45){c=[0.55,0.59,0.64];met=0.65;rough=0.40;} // steel
  else if(v>0.2){c=[0.26,0.29,0.33];met=0.35;rough=0.50;}  // graphite
  else {c=[0.07,0.08,0.10];met=0.15;rough=0.55;}           // black plastic
 } else { // keep identifiable accent hues, slightly toned and glossier
  const k=1.0; c=[r*k,g*k,b*k].map(x=>Math.min(1,x)); met=0.12; rough=0.38;
  if(r>0.7&&g<0.35&&b<0.1){c=[0.91,0.28,0.06];} // ABB orange / red
 }
 mat.setBaseColorFactor([c[0],c[1],c[2],1]).setMetallicFactor(met).setRoughnessFactor(rough);
}
if(process.env.QUANT) await doc.transform(quantize({quantizePosition:14,quantizeNormal:10}));
await io.write(OUT,doc);
let tri=0;for(const m of doc.getRoot().listMeshes())for(const p of m.listPrimitives())tri+=p.getIndices().getCount()/3;
console.log('ok',(fs.statSync(OUT).size/1048576).toFixed(2),'MB',tri,'tris');
