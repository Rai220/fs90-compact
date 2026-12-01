import fs from 'node:fs';
import path from 'node:path';
import {fileURLToPath} from 'node:url';
import {gzipSync} from 'node:zlib';
import {build} from 'esbuild';
import {withModelSwitch} from './model-switch.mjs';
const dir=path.dirname(fileURLToPath(import.meta.url));
const compressed=file=>gzipSync(fs.readFileSync(path.resolve(dir,file)),{level:9}).toString('base64');
const res=await build({absWorkingDir:dir,entryPoints:['src/app.mjs'],bundle:true,format:'esm',target:'es2022',minify:true,write:false,external:['module'],legalComments:'inline'});
let html=withModelSwitch(fs.readFileSync(path.join(dir,'src/page.html'),'utf8'),'compact');
html=html.replace('@@WASM@@',()=>compressed('node_modules/@mujoco/mujoco/mujoco.wasm'))
 .replace('@@CAD@@',()=>compressed('../FS90_assembly.glb')).replace('@@JS@@',()=>res.outputFiles[0].text.replace(/<\/script/gi,'<\\/script'));
const licenses=fs.readdirSync(path.join(dir,'licenses')).map(f=>fs.readFileSync(path.join(dir,'licenses',f),'utf8')).join('\n\n');
html=html.replace('</main>',()=>'</main><script type="text/plain" id="component-licenses">'+licenses.replace(/<\/script/gi,'<\\/script')+'</script>');
fs.writeFileSync(path.join(dir,'FS90_Lab.html'),html);
