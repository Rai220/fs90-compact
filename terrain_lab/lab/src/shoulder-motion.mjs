import * as T from 'three';

const legs = [
  ['fl','ЛП','Левая передняя', 0x168bc1], ['fr','ПП','Правая передняя', 0xb85421],
  ['rl','ЛЗ','Левая задняя', 0x7856bb], ['rr','ПЗ','Правая задняя', 0x18816a],
];
const degrees = 180 / Math.PI;
const signed = angle => (angle > 0 ? '+' : '') + angle.toFixed(1).replace('.', ',') + '°';
const relative = new T.Quaternion();
const xAxis = new T.Vector3(1, 0, 0);

// All visible CAD groups are siblings expressed in MuJoCo's world coordinates.
// Remove the chassis pose to read a shaft turn, including the mirrored right axes.
export function cadShoulderAngle(chassis, shoulder, side) {
  relative.copy(chassis.quaternion).invert().multiply(shoulder.quaternion);
  const angle = 2 * Math.atan2(side * relative.x, relative.w);
  return Math.atan2(Math.sin(angle), Math.cos(angle)) * degrees;
}

function line(points, color) {
  const geometry = new T.BufferGeometry().setFromPoints(points);
  return new T.Line(geometry, new T.LineBasicMaterial({color, depthTest:false, depthWrite:false}));
}

function legLabel(text, color) {
  const canvas = document.createElement('canvas');
  canvas.width = 100; canvas.height = 52;
  const ctx = canvas.getContext('2d');
  ctx.fillStyle = '#' + color.toString(16).padStart(6,'0');
  ctx.fillRect(0, 0, 100, 52);
  ctx.fillStyle = '#ffffff'; ctx.font = 'bold 37px system-ui'; ctx.textAlign = 'center';
  ctx.fillText(text, 50, 39);
  const map = new T.CanvasTexture(canvas);
  map.colorSpace = T.SRGBColorSpace;
  const sprite = new T.Sprite(new T.SpriteMaterial({map, depthTest:false, depthWrite:false}));
  sprite.scale.set(.043, .022, 1); sprite.renderOrder = 6;
  return sprite;
}

function gauge(i) {
  const [,abbr,,color] = legs[i], side = i % 2 ? -1 : 1;
  const group = new T.Group();
  // The dial sits beyond the end of the real longitudinal shaft. The thin line
  // connects its centre to the pivot. Positions and needle angles are unscaled.
  const hub = new T.Vector3(i < 2 ? .055 : -.055, 0, 0);
  const point = (angle, radius) => new T.Vector3(0, side * .60, -.80)
    .multiplyScalar(radius).applyAxisAngle(xAxis, side * angle / degrees).add(hub);
  group.add(line([new T.Vector3(),hub],0x34484f));
  const arc = [];
  for (let angle = -15; angle <= 25; angle++) arc.push(point(angle,.055));
  group.add(line(arc,0x263e47));
  for (let angle = -15; angle <= 25; angle += 5) {
    group.add(line([point(angle,angle === 0 ? .041 : .05),point(angle,.057)],0x263e47));
  }
  const needle = new T.Group();
  needle.position.copy(hub);
  const tip = point(0,.055).sub(hub);
  const rod = new T.Mesh(new T.CylinderGeometry(.0016,.0016,tip.length(),8),
    new T.MeshBasicMaterial({color,depthTest:false,depthWrite:false}));
  rod.position.copy(tip).multiplyScalar(.5);
  rod.quaternion.setFromUnitVectors(new T.Vector3(0,1,0),tip.clone().normalize());
  rod.renderOrder = 5; needle.add(rod); group.add(needle);
  const label = legLabel(abbr,color);
  label.position.copy(point(0,.073)); group.add(label);
  return {group,needle,side};
}

export function attachShoulderMotion(view, startTurn) {
  const panel = document.createElement('div');
  panel.id = 'shoulderMotion';
  const rows = legs.map(([key,abbr,title]) =>
    `<span class="shoulder-reading"><b title="${title}">${abbr}</b> <output data-leg="${key}">—</output></span>`).join('');
  panel.innerHTML = `<div class="tools"><button type="button" id="turnShoulders" title="Новый заезд на ровной плите: поворот влево в течение 6 секунд">Проверить поворот</button>
    <button type="button" id="frontShoulders">Вид на плечи</button>
    <label><input type="checkbox" id="showShoulderAngles"> Углы плеч в 3D</label></div>
    <div class="shoulder-readings" aria-label="Отведение плеч относительно корпуса">${rows}
    <span class="shoulder-reading"><b>Курс корпуса</b> <output id="shoulderHeading">—</output></span></div>
    <small>ЛП и ПП — передние плечи, ЛЗ и ПЗ — задние. Цветная стрелка показывает угол плеча относительно корпуса. Деление 5°.</small>`;
  document.querySelector('.stagebox .bar').after(panel);
  const visible = panel.querySelector('#showShoulderAngles');
  const guides = legs.map((_,i) => gauge(i));
  for (const g of guides) {g.group.visible = false; view.world.add(g.group);}
  const outputs = [...panel.querySelectorAll('[data-leg]')];
  const heading = panel.querySelector('#shoulderHeading');
  const up = new T.Vector3(0,1,0);
  let followHeading=false, previousYaw=null;
  function front() {
    visible.checked = true;
    // Face the robot even if the current heading differs from its starting pose.
    const worldOrientation = view.bodies.get('chassis').getWorldQuaternion(new T.Quaternion());
    const direction = new T.Vector3(1,-.62,.41).applyQuaternion(worldOrientation);
    view.frameVisibleBodies(direction.toArray());
    followHeading=true;previousYaw=null;
  }
  panel.querySelector('#frontShoulders').onclick = front;
  panel.querySelector('#turnShoulders').onclick = () => { if(startTurn()) front(); };
  return {
    hardware: false,
    update() {
      const body = view.bodies.get('chassis');
      for (const [i,[key]] of legs.entries()) {
        const mesh = view.bodies.get(key+'_roll'), g = guides[i];
        const angle = cadShoulderAngle(body,mesh,g.side);
        g.group.visible = visible.checked;
        g.group.position.copy(mesh.position); g.group.quaternion.copy(body.quaternion);
        g.needle.rotation.x = g.side * angle / degrees;
        const value = signed(angle);
        if(outputs[i].value !== value) outputs[i].value = value;
      }
      const {x,y,z,w} = body.quaternion;
      const yaw = Math.atan2(2*(w*z+x*y),1-2*(y*y+z*z));
      if(!visible.checked) followHeading=false;
      if(followHeading && previousYaw!==null) {
        view.camera.position.sub(view.controls.target).applyAxisAngle(up,yaw-previousYaw).add(view.controls.target);
      }
      previousYaw=yaw;
      const bearing = this.hardware ? '—' : signed(yaw*degrees);
      if(heading.value !== bearing) heading.value = bearing;
    }
  };
}
