/* 01-parametros-y-formulas.js — parte del simulador; cargar en orden numérico (ámbito global compartido). */
"use strict";
const $ = s => document.querySelector(s);

/* ---------------- Parámetros y sliders ---------------- */
const P = { K:1, zeta:0.35, wn:2, ta:0.05, Kp:2, Ki:0.8, Kd:0.1 };
/* Parámetros editables desde el popup de cada bloque (clic sin arrastrar). */
const Q = {
  stepAmp:1, rampFinal:1, rampTime:4,
  sineOffset:1, sineAmp:0.5, sineFreq:2,
  pulseAmp:1, pulsePeriod:4, pulseDuty:50,
  constantValue:0.7, clockFinal:1, clockTime:12,
  distAmp:0.5, distTime:6, noiseAmp:0.03,
  gainValue:2, transferTau:0.35, zeroPoleZero:1.2, zeroPolePole:4,
  leadZeroTau:0.45, leadPoleTau:0.08, delayTau:0.25, derivativeTau:0.05,
  productDepth:0.25, productFreq:1, switchFactor:0.5,
  satLimit:3, deadZoneWidth:0.25, relayAmp:1.5, rateLimit:2.5,
  unitDelayTs:0.1, zohTs:0.2, discreteTs:0.1,
  sensorH:1, pidFilterTau:0.05
};
const Q_SPECS = {
  stepAmp:["Amplitud del escalón",0.1,3,0.05], rampFinal:["Valor final de la rampa",0.1,3,0.05],
  rampTime:["Tiempo para llegar al valor final (s)",0.5,12,0.1],
  sineOffset:["Nivel medio (offset)",0,2,0.05], sineAmp:["Amplitud senoidal",0,1.5,0.05],
  sineFreq:["Frecuencia ω (rad/s)",0.1,8,0.1],
  pulseAmp:["Amplitud del pulso",0.1,3,0.05], pulsePeriod:["Periodo T (s)",0.5,12,0.1],
  pulseDuty:["Ciclo de trabajo (%)",5,95,1],
  constantValue:["Valor constante",-2,2,0.05], clockFinal:["Valor final del reloj",0.1,3,0.05],
  clockTime:["Tiempo para llegar al valor final (s)",1,12,0.5],
  distAmp:["Amplitud de la perturbación d",-2,2,0.05], distTime:["Instante de entrada (s)",0,11.5,0.1],
  noiseAmp:["Amplitud del ruido de medición",0,0.2,0.005],
  gainValue:["Ganancia multiplicativa",-5,5,0.05], transferTau:["Constante de tiempo τ (s)",0.02,2,0.01],
  zeroPoleZero:["Cero en s = −z",0.05,10,0.05], zeroPolePole:["Polo en s = −p",0.05,12,0.05],
  leadZeroTau:["τ del cero (s)",0.01,1.5,0.01], leadPoleTau:["τ del polo (s)",0.01,1.5,0.01],
  delayTau:["Retardo puro τ (s)",0,1.5,0.01], derivativeTau:["Filtro de la derivada τ (s)",0.01,0.5,0.01],
  productDepth:["Profundidad de modulación",0,1,0.05], productFreq:["Frecuencia de modulación (rad/s)",0.1,8,0.1],
  switchFactor:["Factor al conmutar la referencia",0,1.5,0.05],
  satLimit:["Límite de saturación ±",0.1,10,0.1], deadZoneWidth:["Semiancho de la zona muerta",0,2,0.05],
  relayAmp:["Amplitud de salida del relé ±",0.1,5,0.05], rateLimit:["Velocidad máxima |du/dt| (/s)",0.1,10,0.1],
  unitDelayTs:["Periodo de muestreo Ts (s)",0.01,1,0.01], zohTs:["Periodo de retención Ts (s)",0.02,1,0.02],
  discreteTs:["Periodo de muestreo Ts (s)",0.01,1,0.01],
  sensorH:["Ganancia del sensor H",0.05,3,0.05], pidFilterTau:["Filtro de la derivada PID τ (s)",0.01,0.5,0.01]
};
const SLIDERS = [
  ["plantSliders","K","Ganancia de planta K",0.1,10,0.05],
  ["plantSliders","zeta","Amortiguamiento ζ",0.02,2,0.01],
  ["plantSliders","wn","Frecuencia natural ωn (rad/s)",0.3,5,0.05],
  ["plantSliders","ta","Retardo del actuador τa (s)",0.01,0.4,0.01],
  ["pidSliders","Kp","Kp proporcional",0,15,0.05],
  ["pidSliders","Ki","Ki integral",0,5,0.05],
  ["pidSliders","Kd","Kd derivativo",0,2,0.01],
];
const sliderEls = {};
for (const [host,key,label,min,max,step] of SLIDERS){
  const div = document.createElement("div"); div.className = "slider";
  div.innerHTML = `<label>${label}<output id="o_${key}"></output></label>
    <input type="range" id="s_${key}" min="${min}" max="${max}" step="${step}" aria-label="${label}">`;
  document.getElementById(host).appendChild(div);
  const el = div.querySelector("input"); sliderEls[key] = el;
  el.addEventListener("input", () => { P[key] = parseFloat(el.value); syncOutputs(); run(true); });
}
/* Polinomios en coeficientes descendentes, para la FT simbólica/numérica */
const TF_D = 0.05; // valor inicial; el vigente es Q.pidFilterTau
function polyMul(a,b){
  const r = Array(a.length+b.length-1).fill(0);
  a.forEach((ca,i)=>b.forEach((cb,j)=>r[i+j]+=ca*cb));
  return r;
}
function polyAdd(a,b){
  const n = Math.max(a.length,b.length), r = Array(n).fill(0);
  a.forEach((c,i)=>r[n-a.length+i]+=c); b.forEach((c,i)=>r[n-b.length+i]+=c);
  return r;
}
function fmtPoly(c){
  const deg = c.length-1; let out = "";
  c.forEach((coef,i)=>{
    if (Math.abs(coef) < 5e-7) return;
    const p = deg-i, a = Math.abs(coef);
    const num = (p>0 && Math.abs(a-1)<5e-7) ? "" : a.toFixed(a<0.1?4:3).replace(/0+$/,"").replace(/\.$/,"");
    const term = num + (p===0?"":p===1?"s":"s"+String(p).replace(/\d/g,d=>"⁰¹²³⁴⁵⁶⁷⁸⁹"[d]));
    out += (out==="" ? (coef<0?"−":"") : (coef<0?" − ":" + ")) + term;
  });
  return out || "0";
}
let controllerType=null; // null | P | PI | PD | PID
const closedLoop=()=>!!(flags.sum&&flags.sensor);
function gains(){ if(!controllerType||!flags.pid) return {Kp:0,Ki:0,Kd:0,none:true};
 return {Kp:P.Kp,Ki:(controllerType==="PI"||controllerType==="PID")?P.Ki:0,
 Kd:(controllerType==="PD"||controllerType==="PID")?P.Kd:0,none:false}; }
function updateFormulas(){
  const {K,zeta,wn,ta} = P, {Kp,Ki,Kd,none} = gains(), wn2 = wn*wn;
  const a = 1/wn2, b = 2*zeta/wn;
  let extraNum=[1], extraDen=[1]; const extraTxt=[];
  if(flags.gain){extraNum=polyMul(extraNum,[Q.gainValue]);extraTxt.push(`Gain = ${Q.gainValue}`);}
  if(flags.integrator){extraDen=polyMul(extraDen,[1,0]);extraTxt.push("Integrator 1/s");}
  if(flags.derivative){extraNum=polyMul(extraNum,[1,0]);extraDen=polyMul(extraDen,[Q.derivativeTau,1]);extraTxt.push(`Derivative s/(${Q.derivativeTau}s+1)`);}
  if(flags.transferFcn){extraDen=polyMul(extraDen,[Q.transferTau,1]);extraTxt.push(`Transfer Fcn 1/(${Q.transferTau}s+1)`);}
  if(flags.zeroPole){extraNum=polyMul(extraNum,[1,Q.zeroPoleZero]);extraDen=polyMul(extraDen,[1,Q.zeroPolePole]);extraTxt.push(`Zero-Pole (s+${Q.zeroPoleZero})/(s+${Q.zeroPolePole})`);}
  if(flags.leadLag){extraNum=polyMul(extraNum,[Q.leadZeroTau,1]);extraDen=polyMul(extraDen,[Q.leadPoleTau,1]);extraTxt.push(`Lead compensator (${Q.leadZeroTau}s+1)/(${Q.leadPoleTau}s+1)`);}
  $("#formula").innerHTML =
    `Forma canónica:&nbsp; G<sub>núcleo</sub>(s) = K / (a·s² + b·s + c)<br>` +
    `&nbsp;&nbsp;a = 1/ωn² = ${a.toFixed(4)},&nbsp; b = 2ζ/ωn = ${b.toFixed(4)},&nbsp; c = 1<br>` +
    `G(s) = ${K.toFixed(2)} / (${a.toFixed(4)}s² + ${b.toFixed(4)}s + 1) · 1/(${ta.toFixed(2)}s + 1)<br>` +
    (none ? `C(s) = 1 &nbsp;(sin controlador: pega uno desde la paleta)` :
    `C(s) [${controllerType}] = ${Kp.toFixed(2)} + ${Ki.toFixed(2)}/s + ${Kd.toFixed(2)}s/(${Q.pidFilterTau}s+1)`) +
    (extraTxt.length?`<br>Bloques en serie: ${extraTxt.join(" · ")}`:"") +
    `<br>Fuente: ${sourceLabel()}`;
  // Numérica exacta: C(s) y G(s) como cocientes de polinomios
  const cNum = none ? [1] : [Kp*Q.pidFilterTau+Kd, Kp+Ki*Q.pidFilterTau, Ki];
  const cDen = none ? [1] : [Q.pidFilterTau, 1, 0];
  const gNum = flags.plant ? [K*wn2] : [0];
  const gDen = [ta, 1+2*zeta*wn*ta, 2*zeta*wn+ta*wn2, wn2];
  const fNum = polyMul(polyMul(cNum,extraNum),gNum), fDen = polyMul(polyMul(cDen,extraDen),gDen);
  const lNum = closedLoop() ? fNum.map(v=>v*Q.sensorH) : fNum, lDen = fDen;
  $("#formulaOpen").innerHTML =
    `L(s) = (${fmtPoly(lNum)}) / (${fmtPoly(lDen)})` +
    (closedLoop() ? ` &nbsp;·&nbsp; H(s) = ${Q.sensorH}` : "") +
    (flags.delay && closedLoop() ? ` · e<sup>−${Q.delayTau}s</sup> en la realimentación` : "");
  if (!flags.plant){
    $("#formulaClosed").innerHTML = "Y(s)/R(s) = 0 &nbsp;(planta desactivada)";
  } else if (!closedLoop()){
    $("#formulaClosed").innerHTML =
      `Lazo abierto (falta sumador y/o sensor):<br>Y(s)/R(s) = (${fmtPoly(fNum)}) / (${fmtPoly(fDen)})`;
  } else {
    const clDen = polyAdd(fDen,lNum); // 1 + L(s): el denominador que decide la estabilidad
    $("#formulaClosed").innerHTML =
      `Y(s)/R(s) = C(s)G(s) / [1 + C(s)G(s)H(s)]<br>= (${fmtPoly(fNum)}) / (${fmtPoly(clDen)})`;
  }
  const nonlin = [];
  if (flags.sat) nonlin.push("saturación");
  if (flags.noise) nonlin.push("ruido");
  if (flags.dist) nonlin.push("perturbación");
  if (flags.deadZone) nonlin.push("zona muerta");
  if (flags.relay) nonlin.push("relé");
  if (flags.rateLimiter) nonlin.push("limitador de velocidad");
  if (flags.unitDelay) nonlin.push("retardo unitario discreto");
  if (flags.zoh) nonlin.push("retenedor de orden cero");
  $("#formulaNote").textContent = nonlin.length
    ? "Ojo: con " + nonlin.join(", ") + " el sistema ya no es lineal y no tiene una sola función de transferencia; la de arriba es la parte lineal."
    : "Fíjate en el denominador cerrado: es 1 + L(s). Cuando K o Kp crecen demasiado, sus raíces cruzan al semiplano derecho y la respuesta oscila sin parar.";
}
function syncOutputs(){
  for (const k in P){ sliderEls[k].value = P[k]; $("#o_"+k).textContent = (+P[k]).toFixed(2); }
  if (typeof refreshBlockLabels === "function") refreshBlockLabels();
  updateFormulas();
}

