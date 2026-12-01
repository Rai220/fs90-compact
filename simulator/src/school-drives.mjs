import {DRIVES} from './loads.mjs';

// The motor and housing match. Attribute the difference in cable mass to the
// bundled leads on the chassis; the short loops moving with the knees are unmeasured.
export const profiles={...DRIVES,
 school:{...DRIVES.baseline,label:'Школа · 8 FS90',mass:188,sense:'none'},
 front:{...DRIVES.baseline,label:'Школа · 2 FS90-FB + 6 FS90',mass:196,sense:'front',flatHipLag:[.91103988,1.12332726]}
};

export {default as smoothTable} from './smooth-gait.json' with {type:'json'};
