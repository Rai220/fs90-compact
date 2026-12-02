import data from './actions.json' with {type:'json'};

const home = data.home.map(value => value / 100);
const smooth = fraction => fraction * fraction * (3 - 2 * fraction);

// Advance once per 20 ms command frame. Physics and PWM remain in their normal drivers.
export function createActionPlayer(id, currentAngles, cycles = 8) {
  if (!Object.hasOwn(data.tables, id)) throw Error('Unknown action: ' + id);
  if (!currentAngles || currentAngles.length !== 8 || !Array.from(currentAngles).every(Number.isFinite))
    throw Error('Expected eight finite starting angles');
  if (!Number.isInteger(cycles) || cycles < 1 || cycles > 40) throw Error('Run cycles must be 1–40');
  const from = Array.from(currentAngles);
  const frames = data.tables[id];
  const actionTicks = frames.length * (id === 'run' ? cycles + 2 : 1);
  let tick = 0;
  return {
    id,
    durationTicks: data.entryTicks + actionTicks,
    get finished() { return tick === this.durationTicks; },
    reset() { tick = 0; },
    tick() {
      if (this.finished) return home.slice();
      const at = tick++;
      if (at < data.entryTicks) {
        const gain = smooth((at + 1) / data.entryTicks);
        return home.map((goal, joint) => from[joint] + gain * (goal - from[joint]));
      }
      const frame = at - data.entryTicks;
      const row = frames[frame % frames.length];
      const envelope = id === 'run' ? smooth(Math.min(1, (frame + 1) / frames.length, (actionTicks - 1 - frame) / frames.length)) : 1;
      return row.map((value, joint) => home[joint] + envelope * (value / 100 - home[joint]));
    }
  };
}
