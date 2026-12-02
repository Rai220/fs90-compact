import bytes from './terrain-policy-bytes.mjs';
let module;
export function createTerrainController({ablation}={}) {
  module??=new WebAssembly.Module(Uint8Array.from(atob(bytes),v=>v.charCodeAt(0)));
  const api=new WebAssembly.Instance(module).exports;
  const angles=new Float64Array(8);
  api.comparison(ablation==='cruise'?1:ablation==='high'?2:0);
  api.reset();
  return {
    id:'terrain',reset:api.reset,
    tick({hips,direction=1,turn=0}) {
      api.tick(hips[0],hips[1],Math.sign(direction),Math.sign(turn));
      for(let j=0;j<8;j++)angles[j]=api.target(j);
      return angles;
    },
    get state(){return api.state();},
    get cycles(){return api.cycles();},
    get switches(){return api.switches();}
  };
}
