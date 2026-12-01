// Tessellate the manufacturer's declared millimetre assembly; keep occurrence transforms.
const fs=require('node:fs'),path=require('node:path');
const dest=process.argv[2];if(!dest)throw Error('Usage: node import-step.cjs <temporary-directory>');
fs.mkdirSync(dest,{recursive:true});
require('occt-import-js')().then(oc=>{
 const result=oc.ReadStepFile(fs.readFileSync(path.join(__dirname,'../mechanics/Waveshare_12DOF.step')),
   {linearDeflectionType:'absolute_value',linearDeflection:.12,angularDeflection:.35});
 if(!result.success||result.meshes.length!==126)throw Error('Unexpected vendor STEP assembly');
 fs.writeFileSync(path.join(dest,'nodes.json'),JSON.stringify(result.root));
 result.meshes.forEach((m,i)=>fs.writeFileSync(path.join(dest,'mesh'+i+'.json'),JSON.stringify({p:m.attributes.position.array,t:m.index.array,name:m.name})));
});
