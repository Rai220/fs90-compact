import fs from 'node:fs';
import {fileURLToPath} from 'node:url';
import {gzipSync} from 'node:zlib';
import {build} from 'esbuild';
import {withModelSwitch} from '../../simulator/model-switch.mjs';
const here=new URL('./',import.meta.url),read=name=>fs.readFileSync(new URL(name,here));
const code=await build({absWorkingDir:fileURLToPath(here),entryPoints:['src/app.mjs'],bundle:true,loader:{'.html':'text'},format:'esm',target:'es2022',minify:true,write:false,external:['module'],legalComments:'inline'});
let html=withModelSwitch(read('src/page.html').toString(),'terrain');
for(const [tag,file] of Object.entries({MJ:'node_modules/@mujoco/mujoco/mujoco.wasm',CAD:'../mechanics/assembly.glb',SHOULDERCAD:'../mechanics/shoulder_fixture.glb',POLICY:'policy.wasm',BANKSTANCE:'bank-stance.wasm',BANKSTOP:'bank-stop.wasm',ARMSTART:'arm-start.wasm',SWING:'swing-clearance.wasm',EDGE:'edge-swing.wasm',CRAWL:'crawl.wasm',AUTO:'terrain-auto.wasm',TRAVERSE:'traverse.wasm',DESCENT:'descent.wasm',BANKSTRIDE:'bank-stride.wasm',RADIO:'radio.wasm',LEGTEST:'leg-test.wasm',BEFORE:'../checks/fixtures/before_clearance.wasm',RANGEOLD:'../checks/fixtures/before_range_reference.wasm',STEPOLD:'../checks/fixtures/before_support_step.wasm',BALANCEOLD:'../checks/fixtures/before_support_balance.wasm'}))
 html=html.replace('@@'+tag+'@@',()=>gzipSync(read(file),{level:9}).toString('base64'));
const licenses=fs.readdirSync(new URL('licenses/',here)).map(f=>read('licenses/'+f)).join('\n');
html=html.replace('</main>',()=>'</main><script type="text/plain" id="licenses">'+licenses.replace(/<\/script/gi,'<\\/script')+'</script>');
fs.writeFileSync(new URL('../Terrain_Lab.html',here),html.replace('@@JS@@',()=>code.outputFiles[0].text.replace(/<\/script/gi,'<\\/script')));
