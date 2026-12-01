const models = [
  {id: 'compact', title: 'Бюджетная', servos: '8 × FS90', href: '../simulator/FS90_Lab.html#school'},
  {id: 'terrain', title: 'Мощная', servos: '12 × ST3215', href: '../terrain_lab/Terrain_Lab.html'},
];

const style = `
.course-navigation {
  display: flex; align-items: center; flex-wrap: wrap; gap: 8px 18px; margin: 0 0 16px;
}
.course-navigation[data-model="compact"] { margin: 18px 0 0; }
.course-home { color: inherit; font: 550 14px/1.4 system-ui,sans-serif; text-underline-offset: 3px; }
.course-home:focus-visible { outline: 2px solid currentColor; outline-offset: 3px; }
.model-switch {
  --border: #bac5b7; --surface: #e4e9df; --text: #314a3a;
  --selected: #224f3e; --selected-text: #fff; --focus: #246745;
  display: inline-flex; max-width: 100%; gap: 2px; padding: 3px;
  border: 1px solid var(--border); border-radius: 9px; background: var(--surface);
}
.model-switch[data-model="compact"] {
  --border: #495244; --surface: #272e25; --text: #e2e8dc;
  --selected: #d2ee87; --selected-text: #263218; --focus: #d2ee87;
}
.model-switch > * {
  display: flex; flex-wrap: wrap; align-items: baseline; gap: 2px 6px;
  min-width: 0; padding: 7px 11px; border-radius: 5px;
  font: 650 14px/1.25 system-ui, sans-serif; color: var(--text); text-decoration: none;
}
.model-switch small { font: 500 11px/1.25 ui-monospace, monospace; color: inherit; white-space: nowrap; }
.model-switch [aria-current] { color: var(--selected-text); background: var(--selected); }
.model-switch a:hover { text-decoration: underline; text-underline-offset: 3px; }
.model-switch a:focus-visible { outline: 2px solid var(--focus); outline-offset: 2px; }
@media (max-width: 460px) {
  .course-navigation { align-items: stretch; flex-direction: column; }
  .course-home { align-self: flex-start; }
  .model-switch { display: grid; grid-template-columns: 1fr 1fr; }
  .model-switch > * { flex-direction: column; align-items: flex-start; gap: 3px; }
}
`;

export function withModelSwitch(html, active) {
  const entries = models.map(({id, title, servos, href}) => {
    const label = `${title} <small>${servos}</small>`;
    return id === active
      ? `<span aria-current="page">${label}</span>`
      : `<a href="${href}">${label}</a>`;
  });
  const home = `<a id="courseHome" class="course-home" href="../index.html?model=${active}"><span aria-hidden="true">← </span>Модели и трассы</a>`;
  const nav = `<div class="course-navigation" data-model="${active}">${home}<nav class="model-switch" data-model="${active}" aria-label="Модель робособаки">${entries.join('')}</nav></div>`;
  const placement = active === 'compact' ? '<div class="intro">' : '<div class="workspace">';
  if (!html.includes(placement) || !html.includes('</style>')) {
    throw new Error('Model selector placement is missing from the simulator template.');
  }
  return html.replace('</style>', () => style + '</style>')
             .replace(placement, () => nav + '\n' + placement);
}
