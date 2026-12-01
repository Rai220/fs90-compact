// A deadweight lift is a short observation at one load, direction and supply voltage.
const rad=Math.PI/180;
const finite=Number.isFinite;
const integerIn=(n,a,b)=>Number.isInteger(n)&&n>=a&&n<=b;
const median=a=>{const v=[...a].sort((x,y)=>x-y),m=Math.floor(v.length/2);return v.length%2?v[m]:(v[m-1]+v[m])/2;};

export function analyseBench(record){
 if(!record||record.format!=='terrain-bench-1'||!['serial','synthetic'].includes(record.source)||!integerIn(record.servo_id,1,12)||!finite(record.target_deg)||Math.abs(record.target_deg)!==12||
    record.arm_mm!==100||![record.mass_g,record.tare_g].every(n=>finite(n)&&n>=0)||
    typeof record.end!=='string'||!Array.isArray(record.samples)||record.samples.length>200)
  throw Error('Неверный формат измерения сервы');
 const samples=record.samples,reasons=[];
 let prev=-1;
 for(const s of samples){
  if(!s||!integerIn(s.ms,0,1600)||s.ms<=prev||!finite(s.angle_deg)||Math.abs(s.angle_deg)>360||
     !integerIn(s.decivolts,0,255)||!integerIn(s.temp_c,0,255)||!integerIn(s.load,-1023,1023))
   throw Error('Некорректные угол, время или телеметрия стенда');
  prev=s.ms;
 }
 if(record.end!=='btest complete')reasons.push('Испытание прервано');
 if(record.pwm_limit!==270||record.speed_register!==1800||record.acc_register!==30)
  reasons.push('Настройки привода отличаются от походки');
 if(!finite(record.start_deg)||Math.abs(record.start_deg)>2)reasons.push('Рычаг начал ход вне горизонтальной нейтрали');
 const finish=samples.at(-1)?.ms??0;
 if(!samples.length||samples[0].ms>40||finish<1460||samples.some((s,i)=>i&&s.ms-samples[i-1].ms>40))
  reasons.push('Для расчёта нужен полный опрос от начала до конца импульса');
 const volts=samples.map(s=>s.decivolts);
 const result={reasons,voltage:volts.length?Math.round(median(volts))/10:null,minV:volts.length?Math.min(...volts)/10:null,
  maxV:volts.length?Math.max(...volts)/10:null,maxTemp:samples.length?Math.max(...samples.map(s=>s.temp_c)):null,
  start:record.start_deg,torqueNm:null,speedDps:null,travelMs:null};
 if(samples.some(s=>s.temp_c>=65||s.decivolts<102||s.decivolts>127))reasons.push('Питание или температура вне допуска прошивки');
 if(reasons.length)return result;
 const holdStart=samples.findLastIndex(s=>s.ms<=finish-500);
 const hold=samples.slice(holdStart),angles=hold.map(s=>s.angle_deg);
 if(holdStart<0||hold.some(s=>Math.abs(s.angle_deg-record.target_deg)>2)||Math.max(...angles)-Math.min(...angles)>1)
  reasons.push('Не подтверждено удержание цели в течение 0,5 с');
 else{
  const horizontalTorque=(record.mass_g+record.tare_g)*.001*9.80665*record.arm_mm*.001;
  result.torqueNm=horizontalTorque*Math.min(...angles.map(q=>Math.cos(q*rad)));
 }
 // Use the OUTER timestamp bracket for 20–80% travel to avoid claiming a speed unsupported by the sampling rate.
 const span=record.target_deg-record.start_deg;
 const path=[{ms:0,angle_deg:record.start_deg},...samples].map(s=>({ms:s.ms,u:(s.angle_deg-record.start_deg)/span}));
 const upper=path.findIndex(s=>s.u>=.8);
 const lower=upper<0?-1:path.slice(0,upper).findLastIndex(s=>s.u<=.2);
 if(lower>=0&&upper-lower>=2&&path[upper].ms>path[lower].ms&&
    path.slice(lower+1,upper+1).every((s,i)=>s.u>=path[lower+i].u-.02)){
  result.travelMs=path[upper].ms-path[lower].ms;
  result.speedDps=.6*Math.abs(span)*1000/result.travelMs;
 }else reasons.push('Недостаточно отсчётов на участке 20–80% подъёма');
 if(!(result.torqueNm>0)&&!reasons.length)reasons.push('Добавьте измеренную массу подвеса и тару рычага');
 if(result.voltage>12.6||result.maxV-result.minV>.31)reasons.push('Нельзя задать одно напряжение полигона для этой записи');
 if(result.torqueNm>2.942*result.voltage/12)reasons.push('Расчётный момент превышает стопорный момент модели. Проверьте массу и плечо');
 return result;
}
