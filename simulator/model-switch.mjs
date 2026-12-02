import {readFileSync} from 'node:fs';

const theme = readFileSync(new URL('./project.css', import.meta.url), 'utf8');
const models = [
  {id: 'compact', title: 'Бюджетная', servos: '8 × FS90', href: '../simulator/FS90_Lab.html#adaptive'},
  {id: 'terrain', title: 'Мощная', servos: '12 × ST3215', href: '../terrain_lab/Terrain_Lab.html'},
];

function modelTabs(active) {
  const entries = models.map(({id, title, servos, href}) => {
    const label = `${title} <small>${servos}</small>`;
    return id === active ? `<span aria-current="page">${label}</span>` : `<a href="${href}">${label}</a>`;
  });
  return `<nav class="model-switch" data-model="${active}" aria-label="Модель робособаки">${entries.join('')}</nav>`;
}

function masthead(active) {
  return `<header class="project-masthead"><div class="project-masthead-inner">
    <a class="project-brand" href="../index.html"><span class="project-mark" aria-hidden="true"></span>Робособаки на ESP32</a>
    <nav class="project-links" aria-label="Проект">
      <a id="courseHome" href="../index.html?model=${active}">Модели и трассы</a><a href="../index.html#bom">Комплектующие</a>
      <a href="https://github.com/Rai220/fs90-compact">GitHub <span aria-hidden="true">↗</span></a>
    </nav></div></header>`;
}

// The original control templates also serve as inputs to the recorded engineering trials.
export function withModelSwitch(html, active) {
  const compact = active === 'compact';
  const title = compact ? 'Полигон FS90 Compact' : 'Полигон Terrain ST3215';
  const description = compact ? 'ESP32 · 8 приводов · MuJoCo 4.0.1' : 'ESP32 · 12 приводов ST3215 · MuJoCo 4.0.1';
  const oldHeader = compact
    ? /<body><main class="shell"><header class="top">[\s\S]*?<div class="layout">/
    : /<body><header>[\s\S]*?<main>\s*<div class="workspace">/;
  if (!oldHeader.test(html) || !html.includes('</style>')) throw new Error('Simulator layout template changed.');
  const workshop = compact ? '' : '<button id="openLeg" disabled>Стенд одной лапы</button>';
  const intro = `<div class="project-intro"><div><h1>${title}</h1><p>${description}</p></div>
    <div class="project-actions">${modelTabs(active)}${workshop}</div></div>`;
  const opening = `<body class="project-page project-sim project-${active}">${masthead(active)}
    <main class="project-main">${intro}<div class="${compact ? 'layout' : 'workspace'}">`;
  html = html.replace(oldHeader, () => opening).replace('</style>', () => '</style><style id="project-theme">' + theme + '</style>');

  if (!compact) {
    const commandBlock = /<h2 style="margin-top:18px">Команда движения<\/h2>([\s\S]*?)(<div class="pad" id="pad"><\/div>)(<small>[\s\S]*?<\/small>)(?=<\/aside>)/;
    const match = html.match(commandBlock);
    if (!match) throw new Error('Terrain manual control placement is missing.');
    const [original, settings, pad, keys] = match;
    const controls = `<div class="terrain-manual"><div><h2>Управление</h2>${pad}</div><div class="terrain-cadence">${settings}${keys}</div></div>`;
    html = html.replace(original, '').replace('<p class="small" id="gripActive">', () => controls + '<p class="small" id="gripActive">');
  }
  return html;
}
