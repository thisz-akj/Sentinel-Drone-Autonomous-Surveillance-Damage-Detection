// Convert Tevy glTF assets into textured, indexed Z-up meshes for Gazebo Harmonic.
const fs = require('node:fs');
const path = require('node:path');
const os = require('node:os');
const { execFileSync } = require('node:child_process');
const { createRequire } = require('node:module');
const assets = path.resolve(__dirname, '../external/factory-hall');
const local = createRequire(path.join(assets, 'package.json'));
const { NodeIO } = local('@gltf-transform/core');
const { ALL_EXTENSIONS } = local('@gltf-transform/extensions');
const { MeshoptDecoder } = local('meshoptimizer');

async function convert(name) {
  const io = new NodeIO().registerExtensions(ALL_EXTENSIONS)
    .registerDependencies({'meshopt.decoder': MeshoptDecoder});
  const doc = await io.read(path.join(assets, name + '.glb'));
  if (name.startsWith('freight')) {
    for (const node of doc.getRoot().listNodes()) {
      const side = node.getName().match(/_door_([LR])$/);
      if (side) {
        const angle = (side[1] === 'L' ? 1 : -1) * 105 * Math.PI / 180;
        node.setRotation([0,Math.sin(angle/2),0,Math.cos(angle/2)]);
      }
    }
  }
  if (name === 'forklift') {
    const mast = doc.getRoot().listNodes().find(node => node.getName() === 'mast_inner');
    const [x,y,z] = mast.getTranslation();
    mast.setTranslation([x, y+1.4, z]);
  }
  const obj = ['mtllib ' + name + '.mtl'];
  const mtl = [];
  const cache = new Map();
  const temp = fs.mkdtempSync(path.join(os.tmpdir(), 'hall-textures-'));
  try {
    for (const [i, mat] of doc.getRoot().listMaterials().entries()) {
      const factor = mat.getBaseColorFactor().slice(0, 3).map(x => Math.pow(x, 1/2.2).toFixed(5)).join(' ');
      mtl.push('newmtl m' + i, 'Ka ' + factor, 'Kd ' + factor, 'Ks 0.06 0.06 0.06');
      if (mat.getName() === 'stretch_film') mtl.push('d 0.08', 'illum 4');
      const tex = mat.getBaseColorTexture();
      if (!tex) continue;
      if (!cache.has(tex)) {
        const id = name + '-' + i;
        fs.writeFileSync(path.join(temp, id + '.ktx2'), tex.getImage());
        execFileSync(path.join(assets, 'node_modules/basis_universal/bin/basisu'),
          ['-unpack','-file',id + '.ktx2','-format_only','1','-no_ktx'], {cwd:temp, stdio:'ignore'});
        fs.copyFileSync(path.join(temp, id + '_unpacked_rgb_ETC2_RGBA_0_0_0000.png'),path.join(assets,id + '.png'));
        cache.set(tex, id + '.png');
      }
      mtl.push('map_Kd ' + cache.get(tex));
    }
  } finally {
    fs.rmSync(temp, {recursive:true, force:true});
  }
  let base = 1;
  const min = [Infinity,Infinity,Infinity], max = [-Infinity,-Infinity,-Infinity];
  const materials = doc.getRoot().listMaterials();
  for (const node of doc.getRoot().listNodes()) {
    if (!node.getMesh()) continue;
    const m = node.getWorldMatrix();
    for (const prim of node.getMesh().listPrimitives()) {
      const pos = prim.getAttribute('POSITION'), normal = prim.getAttribute('NORMAL'), uv = prim.getAttribute('TEXCOORD_0');
      const xyz = [], normals = [], coords = [];
      for (let i=0; i<pos.getCount(); i++) {
        const [x,y,z] = pos.getElement(i, []);
        const world = [0,1,2].map(k=>m[k]*x+m[4+k]*y+m[8+k]*z+m[12+k]);
        const p = [-world[2],-world[0],world[1]];
        p.forEach((v,k)=>{min[k]=Math.min(min[k],v);max[k]=Math.max(max[k],v);});
        xyz.push('v ' + p.map(v=>v.toFixed(6)).join(' '));
        const n = normal.getElement(i, []);
        // Source assets use rotations and uniform scaling.
        const r = [0,1,2].map(k=>m[k]*n[0]+m[k+4]*n[1]+m[k+8]*n[2]);
        const len = Math.hypot(...r) || 1;
        normals.push('vn ' + [-r[2],-r[0],r[1]].map(v=>(v/len).toFixed(6)).join(' '));
        const [u,v] = uv ? uv.getElement(i,[]) : [0,0];
        coords.push('vt ' + u.toFixed(6) + ' ' + (1-v).toFixed(6));
      }
      obj.push('g ' + node.getName(), 'usemtl m' + materials.indexOf(prim.getMaterial()),...xyz,...coords,...normals);
      const indices = prim.getIndices().getArray();
      for(let j=0;j<indices.length;j+=3) {
        const tri=Array.from(indices.slice(j,j+3),v=>v+base);
        obj.push('f ' + tri.map(k=>[k,k,k].join('/')).join(' '));
      }
      base+=pos.getCount();
    }
  }
  fs.writeFileSync(path.join(assets,name+'.mtl'),mtl.join('\n')+'\n');
  fs.writeFileSync(path.join(assets,name+'.obj'),obj.join('\n')+'\n');
  fs.writeFileSync(path.join(assets,name+'-bounds.json'),JSON.stringify({min,max})+'\n');
  console.log(name,min,max);
}
(async()=>{await MeshoptDecoder.ready; for(const n of ['hall','forklift','freight20','freight40','cargo']) await convert(n);})().catch(e=>{console.error(e); process.exitCode=1;});
