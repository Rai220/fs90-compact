// Manufacturer data at the stated voltages. The force caps are modelling assumptions.
export const GRAVITY=9.80665;
export const DRIVES={
 baseline:{flatHipLag:[1.0052839,0.9578512],label:'FS90-FB · 50% стопорного',mass:220,extra:0,seconds60:.12,cap:.5*1.3*GRAVITY/100,stall:1.3*GRAVITY/100},
 reserve:{flatHipLag:[1.0703822,1.2019698],label:'FS90-FB · 70% стопорного',mass:220,extra:0,seconds60:.12,cap:.7*1.3*GRAVITY/100,stall:1.3*GRAVITY/100}
};
export function staticLoad(hip,knee,grams,share){
 const h=hip*Math.PI/180, sh=(hip+knee)*Math.PI/180;
 const kx=40*Math.sin(h), kz=40*Math.cos(h);
 const dx=35*Math.sin(sh), dz=35*Math.cos(sh);
 const force=grams/1000*GRAVITY*share;
 return {kx,kz,fx:kx+dx,fz:kz+dz,force,hip:Math.abs(kx+dx)*force/1000,knee:Math.abs(dx)*force/1000};
}

// The same legend is used on the chassis, the live readout and its bars.
export function loadColor(joint){
 if(joint.clipped||joint.use>.90)return '#ef785c';
 if(joint.use>.60)return '#e8b35e';
 return '#7fb4c7';
}
