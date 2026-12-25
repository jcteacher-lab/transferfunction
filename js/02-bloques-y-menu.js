/* 02-bloques-y-menu.js — parte del simulador; cargar en orden numérico (ámbito global compartido). */
/* ---------------- Presets de régimen ---------------- */
const PRESETS = [
  ["Sobreamortiguado lento", {K:1,zeta:1.6,wn:1.2,ta:.05,Kp:2,Ki:.4,Kd:0}],
  ["Crítico rápido",        {K:1,zeta:1.0,wn:2.5,ta:.05,Kp:3,Ki:1,Kd:0}],
  ["Subamortiguado",        {K:1,zeta:.35,wn:2,ta:.05,Kp:2,Ki:.8,Kd:.1}],
  ["Muy oscilatorio",       {K:1,zeta:.12,wn:2,ta:.03,Kp:3,Ki:.5,Kd:.05}],
  ["PID bien ajustado",     {K:1,zeta:.5,wn:2,ta:.05,Kp:3,Ki:1.2,Kd:.35}],
  ["K muy elevada ⚠",       {K:3,zeta:.5,wn:2,ta:.05,Kp:12,Ki:0,Kd:0}],
];
for (const [name,vals] of PRESETS){
  const b = document.createElement("button"); b.type = "button"; b.textContent = name;
  b.onclick = () => { Object.assign(P,vals);
    if(!blocks.has("sum")) makeBlock("sum",OPTIONAL.sum,false);
    if(![...blocks.values()].some(x=>x.ctrl)) makeBlock("pid",OPTIONAL.pid,false);
    if(!blocks.has("sensor")) makeBlock("sensor",OPTIONAL.sensor,false);
    diagramCustom=false; layoutMainLoop(); refreshPalette(); boardNote(); syncOutputs(); run(true); };
  $("#presets").appendChild(b);
}

/* ---------------- Bloques: arrastrar, snap, agregar, desactivar ---------------- */
const board = $("#board"), wires = $("#wires");
const CORE = [
  {id:"ref", t:"Referencia", s:"r(t) = escalón 1", x:30,  y:60,  canOff:false},
  {id:"plant",t:"Planta G(s)", s:"2º orden + actuador → y(t)", x:430, y:60, canOff:true},
];
const OPTIONAL = {
  /* Fuentes — Simulink Sources / Dorf: entrada de referencia */
  ramp:{cat:"Fuentes",icon:"╱",t:"Ramp",s:"r(t)=mín(t/4,1)",x:30,y:170,source:"ramp"},
  sine:{cat:"Fuentes",icon:"∿",t:"Sine Wave",s:"r(t)=1+0.5·sen(2t)",x:30,y:240,source:"sine"},
  pulse:{cat:"Fuentes",icon:"⎍",t:"Pulse Generator",s:"onda cuadrada 0/1, T=4 s",x:30,y:310,source:"pulse"},
  constant:{cat:"Fuentes",icon:"0.7",t:"Constant",s:"r(t)=0.7",x:170,y:310,source:"constant"},
  clock:{cat:"Fuentes",icon:"t",t:"Clock",s:"r(t)=t/12 (0→1)",x:310,y:310,source:"clock"},
  dist:{cat:"Fuentes",icon:"d",t:"Perturbación",s:"escalón +0.5 en t=6 s",x:620,y:170},
  noise:{cat:"Fuentes",icon:"≋",t:"Ruido de sensor",s:"±0.03 en la medición",x:620,y:240},
  /* Continuo — Simulink Continuous / Dorf */
  ctrlP:{cat:"Continuo",icon:"P",t:"Controlador P",s:"C(s)=Kp",x:210,y:170,ctrl:"P"},
  ctrlPI:{cat:"Continuo",icon:"PI",t:"Controlador PI",s:"C(s)=Kp+Ki/s",x:210,y:170,ctrl:"PI"},
  ctrlPD:{cat:"Continuo",icon:"PD",t:"Controlador PD",s:"C(s)=Kp+Kd·s",x:210,y:170,ctrl:"PD"},
  pid:{cat:"Continuo",icon:"PID",t:"Controlador PID",s:"Kp + Ki/s + Kd·s",x:210,y:170,ctrl:"PID"},
  integrator:{cat:"Continuo",icon:"1/s",t:"Integrator",s:"∫u dt en serie",x:330,y:170},
  derivative:{cat:"Continuo",icon:"s",t:"Derivative",s:"s/(0.05s+1) filtrada",x:330,y:240},
  transferFcn:{cat:"Continuo",icon:"1/(τs+1)",t:"Transfer Fcn",s:"1/(0.35s+1) en serie",x:470,y:170},
  zeroPole:{cat:"Continuo",icon:"○/✕",t:"Zero-Pole",s:"(s+1.2)/(s+4)",x:470,y:240},
  leadLag:{cat:"Continuo",icon:"Lead",t:"Lead Compensator",s:"(0.45s+1)/(0.08s+1)",x:330,y:310},
  delay:{cat:"Continuo",icon:"e^-τs",t:"Transport Delay",s:"e^(−0.25s) en la medición",x:210,y:240},
  /* Matemáticas */
  sum:{cat:"Matemáticas",icon:"Σ",t:"Sumador Σ",s:"e = r − y  (cierra con sensor)",x:210,y:60},
  gain:{cat:"Matemáticas",icon:"×2",t:"Gain",s:"multiplica u por 2",x:330,y:60},
  product:{cat:"Matemáticas",icon:"×",t:"Product",s:"u · (1+0.25·sen t)",x:470,y:60},
  abs:{cat:"Matemáticas",icon:"|u|",t:"Abs",s:"valor absoluto de u",x:610,y:310},
  switchBlock:{cat:"Matemáticas",icon:"⇄",t:"Manual Switch",s:"alterna referencia 1 ↔ 0.5",x:170,y:240},
  /* Discontinuidades */
  sat:{cat:"Discontinuidades",icon:"⌒",t:"Saturación",s:"u limitado a ±3",x:620,y:60},
  deadZone:{cat:"Discontinuidades",icon:"⊔",t:"Dead Zone",s:"sin salida si |u|<0.25",x:620,y:310},
  relay:{cat:"Discontinuidades",icon:"⎓",t:"Relay",s:"salida ±1.5 según signo",x:480,y:310},
  rateLimiter:{cat:"Discontinuidades",icon:"↗",t:"Rate Limiter",s:"|du/dt| ≤ 2.5 /s",x:620,y:170},
  /* Discreto */
  unitDelay:{cat:"Discreto",icon:"z^-1",t:"Unit Delay",s:"medición anterior (0.1 s)",x:210,y:310},
  zoh:{cat:"Discreto",icon:"ZOH",t:"Zero-Order Hold",s:"retiene u cada 0.2 s",x:470,y:310},
  discreteIntegrator:{cat:"Discreto",icon:"Ts/(z−1)",t:"Discrete Integrator",s:"suma u·Ts cada 0.1 s",x:330,y:310},
  /* Sensor y sumideros */
  sensor:{cat:"Sensor y sumideros",icon:"H(s)",t:"Sensor H(s)",s:"mide y, H = 1 (cierra con Σ)",x:430,y:240},
  scope:{cat:"Sensor y sumideros",icon:"▦",t:"Scope",s:"muestra r(t) e y(t)",x:620,y:240},
  mux:{cat:"Sensor y sumideros",icon:"Mux",t:"Mux",s:"agrupa r(t)+y(t) al Scope",x:620,y:310},
  display:{cat:"Sensor y sumideros",icon:"123",t:"Display",s:"valor final de y",x:480,y:240},
  toWorkspace:{cat:"Sensor y sumideros",icon:"CSV",t:"To Workspace",s:"descarga t, r(t), y(t)",x:620,y:60,action:"csv"},
};
let sourceType="step"; // step | ramp | sine | pulse | constant | clock
function effectiveSourceType(){
  const b=blocks.get(sourceType);
  return b&&b.source&&!b.on?"step":sourceType;
}
function sourceLabelFor(type){
  return {
    step:`Step r(t)=${Q.stepAmp}`,
    ramp:`Ramp r(t)=mín(${Q.rampFinal}·t/${Q.rampTime}, ${Q.rampFinal})`,
    sine:`Sine Wave r(t)=${Q.sineOffset}+${Q.sineAmp}·sen(${Q.sineFreq}t)`,
    pulse:`Pulse Generator 0/${Q.pulseAmp}, T=${Q.pulsePeriod} s, ${Q.pulseDuty} %`,
    constant:`Constant r(t)=${Q.constantValue}`,
    clock:`Clock r(t)=mín(${Q.clockFinal}·t/${Q.clockTime}, ${Q.clockFinal})`
  }[type];
}
function sourceLabel(){return sourceLabelFor(effectiveSourceType());}
function referenceAt(t){
  const type=effectiveSourceType();
  let r=Q.stepAmp;
  if(type==="ramp")r=Math.min(Q.rampFinal*t/Q.rampTime,Q.rampFinal);
  else if(type==="sine")r=Q.sineOffset+Q.sineAmp*Math.sin(Q.sineFreq*t);
  else if(type==="pulse")r=(t%Q.pulsePeriod)<Q.pulsePeriod*Q.pulseDuty/100?Q.pulseAmp:0;
  else if(type==="constant")r=Q.constantValue;
  else if(type==="clock")r=Math.min(Q.clockFinal*t/Q.clockTime,Q.clockFinal);
  if(flags.switchBlock)r*=Q.switchFactor;
  return r;
}
function referenceTarget(){
  let target={step:Q.stepAmp,ramp:Q.rampFinal,sine:Q.sineOffset,pulse:Q.pulseAmp,
    constant:Q.constantValue,clock:Q.clockFinal}[effectiveSourceType()];
  if(flags.switchBlock)target*=Q.switchFactor;
  return target;
}
const blocks = new Map();   // id -> {el, x, y, on, core}
const flags = { sum:false, pid:false, plant:true, sensor:false, sat:false, dist:false, delay:false, noise:false,
  ramp:false,sine:false,pulse:false,constant:false,clock:false,integrator:false,derivative:false,transferFcn:false,
  zeroPole:false,leadLag:false,gain:false,product:false,abs:false,switchBlock:false,deadZone:false,relay:false,
  rateLimiter:false,unitDelay:false,zoh:false,discreteIntegrator:false,scope:false,mux:false,display:false,toWorkspace:false };

function makeBlock(id, def, core){
  const el = document.createElement("div");
  el.className = "block " + (core ? "core" : "opt");
  el.dataset.id = id;
  el.tabIndex = 0;
  el.setAttribute("role","button");
  el.setAttribute("aria-label", `${def.t}. Clic para editar; arrastrar para mover.`);
  el.title = "Clic: editar valores · Arrastrar: mover";
  el.innerHTML = `${core ? "" : '<span class="badge">extra</span>'}
    ${def.icon?`<span class="icon">${def.icon}</span>`:""}
    <div class="t">${def.t}</div><div class="s">${def.s}</div>
    <div class="ops">
      ${def.canOff === false ? "" : `<button type="button" data-op="toggle">Desactivar</button>`}
      ${def.action==="csv" ? `<button type="button" data-op="csv">Descargar CSV</button>` : ""}
      ${core ? "" : `<button type="button" data-op="remove">Quitar</button>`}
    </div>`;
  board.appendChild(el);
  let px = Math.max(0,Math.min(def.x, board.clientWidth-el.offsetWidth));
  let py = Math.max(0,Math.min(def.y, board.clientHeight-el.offsetHeight));
  if (!core){ // un bloque extra nunca nace encima de otro: busca el primer hueco libre
    const free = (x,y) => [...blocks.values()].every(o =>
      x+el.offsetWidth <= o.x || o.x+o.el.offsetWidth <= x ||
      y+el.offsetHeight <= o.y || o.y+o.el.offsetHeight <= y);
    if (!free(px,py)){
      outer:
      for (let y=10; y+el.offsetHeight<=board.clientHeight; y+=20)
        for (let x=10; x+el.offsetWidth<=board.clientWidth; x+=20)
          if (free(x,y)){ px=x; py=y; break outer; }
    }
  }
  const b = { el, core, on:true, x:px, y:py, ctrl:def.ctrl||null, source:def.source||null };
  blocks.set(id,b); place(b);
  if(def.ctrl){ controllerType=def.ctrl; flags.pid=true; }
  else if(def.source){ sourceType=def.source; flags[id]=true; }
  else flags[id]=true;

  el.querySelectorAll("button").forEach(btn => {
    btn.addEventListener("pointerdown", e => e.stopPropagation());
    btn.addEventListener("click", () => {
      if (btn.dataset.op === "csv"){
        const csv="t,r(t),y(t)\n"+series.map(([t,y])=>`${t.toFixed(2)},${referenceAt(t).toFixed(6)},${y.toFixed(6)}`).join("\n");
        const a=document.createElement("a");a.href=URL.createObjectURL(new Blob([csv],{type:"text/csv"}));
        a.download="simulador_funcion_transferencia.csv";a.click();URL.revokeObjectURL(a.href);
      } else if (btn.dataset.op === "toggle"){
        b.on = !b.on;
        if(b.ctrl) flags.pid=b.on; else flags[id]=b.on;
        if(b.source) sourceType=b.source; // effectiveSourceType() usa Step si está desactivada
        el.classList.toggle("off", !b.on);
        btn.textContent = b.on ? "Desactivar" : "Activar";
        boardNote(); run(true);
      } else {
        if (typeof closeBlockEditorIf === "function") closeBlockEditorIf(id);
        blocks.delete(id);
        if(b.ctrl){flags.pid=false;controllerType=null;}
        else {flags[id]=false;if(b.source)sourceType="step";}
        el.remove();
        refreshPalette(); boardNote(); drawWires(); run(true);
      }
    });
  });

  el.addEventListener("pointerdown", e => {
    if (e.button !== undefined && e.button !== 0) return;
    const r = board.getBoundingClientRect();
    const dx = e.clientX - r.left - b.x, dy = e.clientY - r.top - b.y;
    const startX=e.clientX, startY=e.clientY, startT=performance.now();
    let moved=false;
    el.setPointerCapture(e.pointerId); el.style.zIndex = 5;
    const move = ev => {
      if (Math.hypot(ev.clientX-startX,ev.clientY-startY) > 7) moved=true;
      if (!moved) return;
      diagramCustom=true;
      let nx = ev.clientX - r.left - dx, ny = ev.clientY - r.top - dy;
      if ($("#snap").checked){ nx = Math.round(nx/20)*20; ny = Math.round(ny/20)*20; }
      b.x = Math.max(0, Math.min(nx, board.clientWidth  - el.offsetWidth));
      b.y = Math.max(0, Math.min(ny, board.clientHeight - el.offsetHeight));
      place(b); drawWires();
    };
    const up = ev => { el.style.zIndex = 2;
      el.removeEventListener("pointermove",move); el.removeEventListener("pointerup",up);
      el.removeEventListener("pointercancel",up);
      // Solo clic (sin arrastrar): abre el editor emergente del bloque.
      if (!moved && ev.type==="pointerup" && performance.now()-startT < 800) openBlockEditor(id);
    };
    el.addEventListener("pointermove",move); el.addEventListener("pointerup",up);
    el.addEventListener("pointercancel",up);
  });
  el.addEventListener("keydown", e => {
    if (e.key==="Enter" || e.key===" "){ e.preventDefault(); openBlockEditor(id); }
  });
  drawWires();
}
function place(b){ b.el.style.left = b.x+"px"; b.el.style.top = b.y+"px"; }
function refreshBlockLabels(){
  const set=(id,t,sub,icon)=>{
    const b=blocks.get(id); if(!b)return;
    if(t)b.el.querySelector(".t").textContent=t;
    if(sub!==undefined)b.el.querySelector(".s").textContent=sub;
    const ic=b.el.querySelector(".icon"); if(ic&&icon)ic.textContent=icon;
  };
  set("ref","Referencia",sourceLabel());
  set("plant","Planta G(s)",`K=${P.K} · ζ=${P.zeta} · ωn=${P.wn} · τa=${P.ta}`);
  set("sum","Sumador Σ","e = r − yₘ  (cierra con sensor)");
  set("sensor","Sensor H(s)",`mide y, H = ${Q.sensorH} (cierra con Σ)`,`H=${Q.sensorH}`);
  for(const [id,b] of blocks){
    if(b.ctrl){
      const gainsTxt={P:`Kp=${P.Kp}`,PI:`Kp=${P.Kp} · Ki=${P.Ki}`,
        PD:`Kp=${P.Kp} · Kd=${P.Kd}`,PID:`Kp=${P.Kp} · Ki=${P.Ki} · Kd=${P.Kd}`}[b.ctrl];
      set(id,`Controlador ${b.ctrl}`,gainsTxt,b.ctrl);
    }
    if(b.source)set(id,OPTIONAL[id].t,sourceLabelFor(b.source),OPTIONAL[id].icon);
  }
  const dynamic={
    dist:`escalón ${Q.distAmp} en t=${Q.distTime} s`, noise:`±${Q.noiseAmp} en la medición`,
    integrator:"∫u dt en serie", derivative:`s/(${Q.derivativeTau}s+1) filtrada`,
    transferFcn:`1/(${Q.transferTau}s+1) en serie`, zeroPole:`(s+${Q.zeroPoleZero})/(s+${Q.zeroPolePole})`,
    leadLag:`(${Q.leadZeroTau}s+1)/(${Q.leadPoleTau}s+1)`, delay:`e^(−${Q.delayTau}s) en la medición`,
    gain:`multiplica u por ${Q.gainValue}`, product:`u · (1+${Q.productDepth}·sen ${Q.productFreq}t)`,
    abs:"valor absoluto de u", switchBlock:`referencia × ${Q.switchFactor}`,
    sat:`u limitado a ±${Q.satLimit}`, deadZone:`sin salida si |u|<${Q.deadZoneWidth}`,
    relay:`salida ±${Q.relayAmp} según signo`, rateLimiter:`|du/dt| ≤ ${Q.rateLimit} /s`,
    unitDelay:`medición anterior (${Q.unitDelayTs} s)`, zoh:`retiene u cada ${Q.zohTs} s`,
    discreteIntegrator:`suma u·Ts cada ${Q.discreteTs} s`
  };
  for(const id in dynamic)if(blocks.has(id))set(id,OPTIONAL[id].t,dynamic[id],OPTIONAL[id].icon);
}

function center(id, side){
  const b = blocks.get(id); if (!b) return null;
  const w = b.el.offsetWidth, h = b.el.offsetHeight;
  return side === "l" ? [b.x, b.y+h/2] : side === "r" ? [b.x+w, b.y+h/2]
       : side === "t" ? [b.x+w/2, b.y] : [b.x+w/2, b.y+h];
}
function blockRect(id){
  const b=blocks.get(id); if(!b) return null;
  return {x:b.x,y:b.y,w:b.el.offsetWidth,h:b.el.offsetHeight,
          cx:b.x+b.el.offsetWidth/2,cy:b.y+b.el.offsetHeight/2,
          r:b.x+b.el.offsetWidth,b:b.y+b.el.offsetHeight};
}
function drawWires(){
  const W = board.clientWidth, H = board.clientHeight;
  wires.setAttribute("viewBox", `0 0 ${W} ${H}`);
  const visible=id=>blocks.has(id)&&blocks.get(id).el.style.display!=="none";
  const path=(pts,color,dash=false,arrow=true)=>{
    if(pts.some(q=>!q)) return "";
    const clean=pts.filter((q,i)=>i===0||q[0]!==pts[i-1][0]||q[1]!==pts[i-1][1]);
    return `<path d="M ${clean.map(q=>q.map(v=>Math.round(v*10)/10).join(" ")).join(" L ")}"
      stroke="${color}" stroke-width="2.5" fill="none" stroke-linejoin="round"
      ${dash?'stroke-dasharray="6 5"':""} ${arrow?'marker-end="url(#arr)"':""}/>`;
  };
  // Codo ortogonal genérico: horizontal -> vertical -> horizontal.
  const elbow=(a,b,color,dash=false)=>{
    if(!a||!b) return "";
    if(Math.abs(a[1]-b[1])<1) return path([a,b],color,dash);
    const mx=(a[0]+b[0])/2;
    return path([a,[mx,a[1]],[mx,b[1]],b],color,dash);
  };
  const label=(x,y,text,color="#dbeafe",size=13)=>
    `<text x="${x}" y="${y}" fill="${color}" font-size="${size}" font-weight="800"
      text-anchor="middle" paint-order="stroke" stroke="#0b1224" stroke-width="4">${text}</text>`;
  const fb = closedLoop() ? "#34d399" : "#fb7185";
  const ctrlId=[...blocks.entries()].find(([,b])=>b.ctrl)?.[0];
  const first=blocks.has("sum")?"sum":(ctrlId||"plant");
  const afterSum=ctrlId||"plant";
  let out=`<defs><marker id="arr" markerWidth="8" markerHeight="8" refX="7" refY="3"
      orient="auto"><path d="M0,0 L8,3 L0,6 Z" fill="#a9b8d8"/></marker></defs>`;
  out+=elbow(center("ref","r"),center(first,"l"),"#a9b8d8");
  if(blocks.has("sum")) out+=elbow(center("sum","r"),center(afterSum,"l"),"#a9b8d8");
  if(ctrlId&&afterSum!=="plant") out+=elbow(center(ctrlId,"r"),center("plant","l"),"#a9b8d8");

  const plant=blockRect("plant"), sum=blockRect("sum"), sensor=blockRect("sensor");
  if(plant){
    // Salida y(t): tramo horizontal corto y nudo de derivación.
    const tapX=Math.min(W-14,plant.r+34), outY=plant.cy;
    out+=path([[plant.r,outY],[tapX,outY]],"#a9b8d8",false,false);
    out+=`<circle cx="${tapX}" cy="${outY}" r="4" fill="#e8eefc"/>`;
    out+=label(Math.min(W-24,tapX+2),outY-10,"y(t)");
    if(sensor){
      // Sensor DEBAJO de la planta: baja por la derecha y entra al sensor por su derecha.
      out+=path([[tapX,outY],[tapX,sensor.cy],[sensor.r+8,sensor.cy]],fb,!closedLoop());
      if(sum){
        // Retroalimentación fiel: sensor -> izquierda por carril inferior libre ->
        // sube por el eje del sumador -> entra por ABAJO con signo menos.
        const laneY=sensor.cy;
        if(sum.cx>sensor.x-14&&sum.cx<sensor.r+14){
          const detourX=Math.max(8,sensor.x-22), underY=sum.b+12;
          out+=path([[sensor.x,laneY],[detourX,laneY],[detourX,underY],[sum.cx,underY],[sum.cx,sum.b+8]],fb,!closedLoop());
        }else{
          out+=path([[sensor.x,laneY],[sum.cx,laneY],[sum.cx,sum.b+8]],fb,!closedLoop());
        }
        out+=label(sum.cx+15,laneY-8,"yₘ",fb,12);
        out+=label(sum.cx-15,sum.b+18,"−",fb,18);
      }
    }
    if(sum){
      out+=label(sum.x-13,sum.cy-12,"+","#dbeafe",16);
      const e0=center("sum","r"), e1=center(afterSum,"l");
      if(e0&&e1) out+=label((e0[0]+e1[0])/2,e0[1]-9,"e","#dbeafe",12);
    }
    if(ctrlId){
      const u0=center(ctrlId,"r"), u1=center("plant","l");
      if(u0&&u1&&Math.abs(u1[0]-u0[0])>24) out+=label((u0[0]+u1[0])/2,u0[1]-9,"u","#dbeafe",12);
    }
  }
  const extra=(id,target,side,color,dash)=>{
    if(visible(id)&&visible(target)) out+=elbow(center(id,"r"),center(target,side),color,dash);
  };
  if(visible("sat")) out+=elbow(center("sat","b"),center("plant","t"),"#f59e0b",!flags.sat);
  if(visible("dist")) out+=elbow(center("dist","t"),center("plant","b"),"#f59e0b",!flags.dist);
  if(visible("delay")&&visible("sensor")) out+=elbow(center("delay","r"),center("sensor","l"),"#f59e0b",!flags.delay);
  if(visible("noise")&&visible("sensor")) out+=elbow(center("noise","l"),center("sensor","r"),"#f59e0b",!flags.noise);
  [...blocks.entries()].filter(([id,b])=>b.source&&visible(id))
    .forEach(([id])=>out+=elbow(center(id,"r"),center("ref","l"),"#34d399",!flags[id]));
  ["gain","integrator","derivative","transferFcn","zeroPole","leadLag","product","abs","deadZone","relay","rateLimiter","zoh","discreteIntegrator"]
    .forEach(id=>extra(id,"plant","l","#c084fc",!flags[id]));
  if(visible("unitDelay")&&visible("sensor")) out+=elbow(center("unitDelay","r"),center("sensor","l"),"#c084fc",!flags.unitDelay);
  if(visible("switchBlock")) out+=elbow(center("switchBlock","r"),center("ref","b"),"#34d399",!flags.switchBlock);
  ["scope","mux","display","toWorkspace"].forEach(id=>{
    if(visible(id)) out+=elbow(center("plant","r"),center(id,"l"),"#34d399",!flags[id]);
  });
  wires.innerHTML=out;
}
function boardNote(){
  refreshBlockLabels();
  const extras=[...blocks.keys()].filter(id=>!["ref","plant"].includes(id)).length;
  const loopState=$("#menuLoopState");
  if(loopState){
    loopState.textContent = closedLoop() ? "✔ Lazo cerrado" : "○ Lazo abierto";
    loopState.style.color = closedLoop() ? "var(--good)" : "var(--bad)";
  }
  $("#boardNote").textContent = (closedLoop()
    ? "✔ Lazo cerrado: medir → comparar en Σ → corregir, en cada instante."
    : "Lazo abierto: referencia → planta → salida. Vuelve a pegar Sumador Σ + Sensor H(s) para cerrarlo.") +
    ` Biblioteca Simulink/Dorf activa: ${extras} bloque(s) extra; fuente actual: ${sourceLabel()}.`;
}

/* Paleta: arrastrar y pegar (ratón o dedo); tocar también agrega */
const paletteBtns = {};
function addFromPalette(id, dropX, dropY){
  const def={...OPTIONAL[id]};
  if(def.ctrl){ // un solo controlador a la vez: reemplaza al anterior
    for(const [oid,ob] of [...blocks]) if(ob.ctrl){blocks.delete(oid);ob.el.remove();}
    flags.pid=false;controllerType=null;
  }
  if(def.source){ // una sola fuente de referencia a la vez
    for(const [oid,ob] of [...blocks]) if(ob.source){blocks.delete(oid);ob.el.remove();flags[oid]=false;}
    sourceType="step";
  }
  if(blocks.has(id)) return;
  if(dropX!==undefined){def.x=dropX-66;def.y=dropY-32;}
  makeBlock(id, def, false);
  if(id==="sum"||id==="sensor"||def.ctrl){diagramCustom=false;layoutMainLoop();}
  refreshPalette(); boardNote(); run(true);
}
const paletteHosts={};
for(const id in OPTIONAL){
  const cat=OPTIONAL[id].cat||"Bloques";
  if(!paletteHosts[cat]){
    const box=document.createElement("details");box.className="libcat";
    const total=Object.values(OPTIONAL).filter(d=>(d.cat||"Bloques")===cat).length;
    box.innerHTML=`<summary>${cat}<span class="count">${total} elementos · abrir para agregar</span></summary><div class="libitems"></div>`;
    box.addEventListener("toggle",()=>{ // acordeon emergente: una categoria abierta a la vez
      if(box.open)document.querySelectorAll(".libcat[open]").forEach(other=>{if(other!==box)other.open=false;});
    });
    $("#palette").appendChild(box);paletteHosts[cat]=box.querySelector(".libitems");
  }
}
for (const id in OPTIONAL){
  const b=document.createElement("button"); b.type="button";
  b.innerHTML=`<span class="libicon">${OPTIONAL[id].icon||"▭"}</span><span>${OPTIONAL[id].t}</span>`;
  b.title="Arrástrame al tablero o tócame";
  let dragged=false;
  b.addEventListener("pointerdown",e=>{
    dragged=false;
    const ghost=b.cloneNode(true); ghost.className="ghost"; document.body.appendChild(ghost);
    const move=ev=>{ if(Math.hypot(ev.clientX-e.clientX,ev.clientY-e.clientY)>8)dragged=true;
      ghost.style.left=(ev.clientX-60)+"px"; ghost.style.top=(ev.clientY-20)+"px"; };
    const up=ev=>{ ghost.remove();
      b.removeEventListener("pointermove",move); b.removeEventListener("pointerup",up);
      if(dragged){ const r=board.getBoundingClientRect();
        if(ev.clientX>=r.left&&ev.clientX<=r.right&&ev.clientY>=r.top&&ev.clientY<=r.bottom)
          addFromPalette(id,ev.clientX-r.left,ev.clientY-r.top); }
    };
    b.setPointerCapture(e.pointerId);
    b.addEventListener("pointermove",move); b.addEventListener("pointerup",up);
  });
  b.onclick=()=>{ if(!dragged) addFromPalette(id); };
  paletteHosts[OPTIONAL[id].cat||"Bloques"].appendChild(b); paletteBtns[id]=b;
}
function refreshPalette(){ for(const id in paletteBtns)
  paletteBtns[id].disabled = blocks.has(id); }


/* Posición canónica fiel al lazo: cadena superior y sensor bajo la planta.
   El carril inferior queda libre para que yₘ regrese al sumador por abajo (−). */
let diagramCustom=false;
function mainLoopPositions(){
  const W=board.clientWidth,H=board.clientHeight;
  const ctrlId=[...blocks.entries()].find(([,b])=>b.ctrl)?.[0]||"pid";
  let pos;
  if(W<560){
    const w=104,gap=Math.max(6,(W-3*w-60)/2),x=i=>8+i*(w+gap);
    pos={ref:[x(0),18],sum:[x(1),18],[ctrlId]:[x(2),18],
         plant:[x(2),150],sensor:[x(2),Math.min(H-112,272)]};
  }else if(W<820){
    const w=118,gap=Math.max(10,(W-4*w-68)/3),x=i=>12+i*(w+gap);
    pos={ref:[x(0),42],sum:[x(1),42],[ctrlId]:[x(2),42],plant:[x(3),42],
         sensor:[x(3),Math.max(178,H-118)]};
  }else{
    const w=132,gap=Math.min(76,Math.max(30,(W-4*w-140)/3)),x0=Math.max(20,(W-44-(4*w+3*gap))/2),x=i=>x0+i*(w+gap);
    pos={ref:[x(0),54],sum:[x(1),54],[ctrlId]:[x(2),54],plant:[x(3),54],
         sensor:[x(3),Math.max(196,H-122)]};
  }
  return pos;
}
function layoutMainLoop(){
  const pos=mainLoopPositions();
  for(const [id,xy] of Object.entries(pos)){
    const b=blocks.get(id); if(!b) continue;
    b.x=Math.max(0,Math.min(xy[0],board.clientWidth-b.el.offsetWidth));
    b.y=Math.max(0,Math.min(xy[1],board.clientHeight-b.el.offsetHeight));
    place(b);
  }
  drawWires();
}
function resetBoard(){
  if (typeof closeBlockEditor === "function" && editorBlockId) closeBlockEditor();
  for (const [,b] of blocks) b.el.remove();
  blocks.clear();
  for(const k in flags)flags[k]=false; flags.plant=true; controllerType=null; sourceType="step";
  diagramCustom=false;
  for (const def of CORE) makeBlock(def.id,{...def},true);
  for (const id of ["sum","pid","sensor"]) makeBlock(id,{...OPTIONAL[id]},false);
  layoutMainLoop();
  refreshPalette(); boardNote(); drawWires();
}
$("#resetBoard").onclick = () => { resetBoard(); run(true); };

/* Menú emergente desde el botón: en escritorio desplaza el contenido y en
   ventana mediana/teléfono sube desde abajo. Solo la barra superior es fija. */
const menuButton=$("#menuButton"), blockMenu=$("#blockMenu"), closeMenu=$("#closeMenu");
function setBlockMenu(open, restoreFocus=true){
  document.body.classList.toggle("menu-open",open);
  blockMenu.classList.toggle("open",open);
  blockMenu.setAttribute("aria-hidden",String(!open));
  blockMenu.inert=!open;
  menuButton.setAttribute("aria-expanded",String(open));
  if(open) closeMenu.focus({preventScroll:true});
  else if(restoreFocus) menuButton.focus({preventScroll:true});
  // Al desplazarse el contenido cambia el ancho del tablero: recolocar cables/bloques.
  requestAnimationFrame(()=>window.dispatchEvent(new Event("resize")));
  setTimeout(()=>window.dispatchEvent(new Event("resize")),280);
}
menuButton.onclick=()=>setBlockMenu(!blockMenu.classList.contains("open"));
closeMenu.onclick=()=>setBlockMenu(false);
document.addEventListener("keydown",e=>{
  if(e.key==="Escape" && blockMenu.classList.contains("open")) setBlockMenu(false);
});
document.querySelectorAll(".menu-nav a").forEach(a=>a.addEventListener("click",()=>setBlockMenu(false,false)));
window.addEventListener("resize", () => {
  if(!diagramCustom) layoutMainLoop();
  else{
    for (const [,b] of blocks){
      b.x = Math.max(0, Math.min(b.x, board.clientWidth  - b.el.offsetWidth));
      b.y = Math.max(0, Math.min(b.y, board.clientHeight - b.el.offsetHeight));
      place(b);
    }
    drawWires();
  }
  drawPlot(1); drawLocus(); drawBode(); drawNyquist();
});


/* ---------------- Editor emergente de bloque (solo clic) ----------------
   Clic sin arrastrar abre un <dialog> con los valores del bloque. Todo cambio
   se aplica en vivo: parámetros, FT, respuesta, raíces, Bode y Nyquist.
   El controlador y la fuente se pueden cambiar por otro tipo desde aquí. */
const blockEditor=$("#blockEditor");
let editorBlockId=null, editorReturnFocus=null;
const SOURCE_FIELDS={
  step:["stepAmp"], ramp:["rampFinal","rampTime"],
  sine:["sineOffset","sineAmp","sineFreq"],
  pulse:["pulseAmp","pulsePeriod","pulseDuty"],
  constant:["constantValue"], clock:["clockFinal","clockTime"]
};
const SOURCE_NAMES={step:"Step (escalón)",ramp:"Ramp (rampa)",sine:"Sine Wave (senoidal)",
  pulse:"Pulse Generator (pulsos)",constant:"Constant (constante)",clock:"Clock (reloj)"};
const BLOCK_FIELDS={
  dist:["distAmp","distTime"], noise:["noiseAmp"], gain:["gainValue"],
  derivative:["derivativeTau"], transferFcn:["transferTau"],
  zeroPole:["zeroPoleZero","zeroPolePole"], leadLag:["leadZeroTau","leadPoleTau"],
  delay:["delayTau"], product:["productDepth","productFreq"], switchBlock:["switchFactor"],
  sat:["satLimit"], deadZone:["deadZoneWidth"], relay:["relayAmp"], rateLimiter:["rateLimit"],
  unitDelay:["unitDelayTs"], zoh:["zohTs"], discreteIntegrator:["discreteTs"], sensor:["sensorH"]
};
const BLOCK_INFO={
  ref:"Entrada del sistema. Cambia el tipo de fuente y sus valores; la referencia r(t) se redibuja en ámbar.",
  plant:"Planta de segundo orden con retardo de actuador. Estos son los mismos valores de los sliders de la izquierda.",
  sum:"Comparador de la retroalimentación negativa: e = r − yₘ. Sin sumador o sin sensor, el lazo queda abierto.",
  sensor:"Mide la salida y la regresa al sumador: yₘ = H·y. Con H ≠ 1 la FT de lazo L(s) incluye H.",
  integrator:"Integra la acción en serie: 1/s. Añade un polo en el origen.",
  abs:"Valor absoluto de la acción u. Es no lineal: la FT mostrada es la parte lineal.",
  scope:"Muestra r(t) e y(t) en la gráfica de respuesta temporal.",
  mux:"Agrupa r(t) e y(t) hacia el Scope.",
  display:"Reporta el valor final de y en la nota bajo el diagrama.",
  toWorkspace:"Descarga un CSV con t, r(t), y(t) de la simulación actual."
};
function editorFieldHTML(store,key){
  const spec=store==="P"
    ? {K:["Ganancia de planta K",0.1,10,0.05],zeta:["Amortiguamiento ζ",0.02,2,0.01],
       wn:["Frecuencia natural ωn (rad/s)",0.3,5,0.05],ta:["Retardo del actuador τa (s)",0.01,0.4,0.01],
       Kp:["Kp proporcional",0,15,0.05],Ki:["Ki integral",0,5,0.05],Kd:["Kd derivativo",0,2,0.01]}[key]
    : Q_SPECS[key];
  const [label,min,max,step]=spec, val=(store==="P"?P:Q)[key];
  return `<div class="editor-field">
    <label for="ed-num-${key}">${label}</label>
    <div class="editor-inputs">
      <input type="range" id="ed-range-${key}" data-store="${store}" data-key="${key}"
        min="${min}" max="${max}" step="${step}" value="${val}" aria-label="${label}">
      <input type="number" id="ed-num-${key}" data-store="${store}" data-key="${key}"
        min="${min}" max="${max}" step="${step}" value="${val}" inputmode="decimal" aria-label="${label} (valor)">
    </div>
  </div>`;
}
function blockTitle(id){
  const b=blocks.get(id);
  return b?b.el.querySelector(".t").textContent:id;
}
function openBlockEditor(id){
  const b=blocks.get(id); if(!b||!blockEditor)return;
  editorBlockId=id;
  if(!blockEditor.open)editorReturnFocus=document.activeElement;
  document.querySelectorAll(".block.selected").forEach(el=>el.classList.remove("selected"));
  b.el.classList.add("selected");

  let body="";
  if(b.ctrl){
    body+=`<div class="editor-field"><label for="ed-controller-type">Tipo de controlador</label>
      <select id="ed-controller-type">
        ${["P","PI","PD","PID"].map(t=>`<option value="${t}" ${t===b.ctrl?"selected":""}>Controlador ${t}</option>`).join("")}
      </select><p class="note">Al cambiar el tipo, el bloque se reemplaza en el mismo lugar y se ajustan sus ganancias aquí.</p></div>`;
    body+=editorFieldHTML("P","Kp");
    if(b.ctrl==="PI"||b.ctrl==="PID")body+=editorFieldHTML("P","Ki");
    if(b.ctrl==="PD"||b.ctrl==="PID")body+=editorFieldHTML("P","Kd")+editorFieldHTML("Q","pidFilterTau");
  }else if(id==="ref"||b.source){
    body+=`<div class="editor-field"><label for="ed-source-type">Tipo de entrada r(t)</label>
      <select id="ed-source-type">
        ${Object.keys(SOURCE_NAMES).map(t=>`<option value="${t}" ${t===sourceType?"selected":""}>${SOURCE_NAMES[t]}</option>`).join("")}
      </select></div>`;
    body+=SOURCE_FIELDS[sourceType].map(k=>editorFieldHTML("Q",k)).join("");
  }else if(id==="plant"){
    body+=["K","zeta","wn","ta"].map(k=>editorFieldHTML("P",k)).join("");
  }else if(BLOCK_FIELDS[id]){
    body+=BLOCK_FIELDS[id].map(k=>editorFieldHTML("Q",k)).join("");
  }
  const info=BLOCK_INFO[id]||"Ajusta sus valores; el cambio se aplica en vivo a la simulación y a las gráficas.";
  const canToggle=!(id==="ref");
  blockEditor.innerHTML=`
    <div class="editor-head">
      <div><h2 id="blockEditorTitle">${blockTitle(id)}</h2>
      <p class="note">${b.on?"Bloque activo":"Bloque desactivado"} · cambios en vivo</p></div>
      <button type="button" id="ed-close" aria-label="Cerrar editor">×</button>
    </div>
    <p class="note editor-info">${info}</p>
    <div class="editor-body">${body||'<p class="note">Este bloque no tiene parámetros numéricos; puedes activarlo, desactivarlo o quitarlo.</p>'}</div>
    <div class="editor-actions">
      ${canToggle?`<button type="button" id="ed-toggle">${b.on?"Desactivar bloque":"Activar bloque"}</button>`:""}
      ${id==="toWorkspace"?'<button type="button" id="ed-csv" class="primary">Descargar CSV</button>':""}
      ${!b.core?'<button type="button" id="ed-remove" class="danger">Quitar bloque</button>':""}
      <button type="button" id="ed-done" class="primary">Listo</button>
    </div>`;
  if(!blockEditor.open){
    if(typeof blockEditor.showModal==="function")blockEditor.showModal();
    else blockEditor.setAttribute("open","");
  }
  // Campos numéricos + sliders sincronizados, aplicados en vivo.
  blockEditor.querySelectorAll("input[data-key]").forEach(input=>{
    input.addEventListener("input",()=>{
      const store=input.dataset.store,key=input.dataset.key;
      const spec=store==="P"?null:Q_SPECS[key];
      let value=parseFloat(input.value);
      if(!Number.isFinite(value))return;
      const min=parseFloat(input.min),max=parseFloat(input.max);
      value=Math.max(min,Math.min(max,value));
      (store==="P"?P:Q)[key]=value;
      blockEditor.querySelectorAll(`input[data-key="${key}"]`).forEach(other=>{
        if(other!==input)other.value=value;
      });
      syncOutputs(); boardNote(); run(true);
    });
    input.addEventListener("change",()=>{input.value=(input.dataset.store==="P"?P:Q)[input.dataset.key];});
  });
  const ctrlSelect=blockEditor.querySelector("#ed-controller-type");
  if(ctrlSelect)ctrlSelect.addEventListener("change",()=>replaceController(id,ctrlSelect.value));
  const sourceSelect=blockEditor.querySelector("#ed-source-type");
  if(sourceSelect)sourceSelect.addEventListener("change",()=>replaceSource(id,sourceSelect.value));
  blockEditor.querySelector("#ed-close").onclick=closeBlockEditor;
  blockEditor.querySelector("#ed-done").onclick=closeBlockEditor;
  const toggle=blockEditor.querySelector("#ed-toggle");
  if(toggle)toggle.onclick=()=>{
    const btn=b.el.querySelector('[data-op="toggle"]');
    if(btn)btn.click();
    if(blocks.has(id))openBlockEditor(id);
  };
  const remove=blockEditor.querySelector("#ed-remove");
  if(remove)remove.onclick=()=>{
    const btn=b.el.querySelector('[data-op="remove"]');
    closeBlockEditor();
    if(btn)btn.click();
  };
  const csv=blockEditor.querySelector("#ed-csv");
  if(csv)csv.onclick=()=>{const btn=b.el.querySelector('[data-op="csv"]');if(btn)btn.click();};
  const first=blockEditor.querySelector("select,input,button");
  if(first)first.focus({preventScroll:true});
}
function closeBlockEditor(){
  if(!blockEditor)return;
  if(blockEditor.open&&typeof blockEditor.close==="function")blockEditor.close();
  else blockEditor.removeAttribute("open");
  document.querySelectorAll(".block.selected").forEach(el=>el.classList.remove("selected"));
  editorBlockId=null;
  if(editorReturnFocus&&document.contains(editorReturnFocus))editorReturnFocus.focus({preventScroll:true});
}
function closeBlockEditorIf(id){if(editorBlockId===id)closeBlockEditor();}
if(blockEditor){
  blockEditor.addEventListener("click",e=>{
    // Clic en el fondo (fuera de la tarjeta) cierra; clic dentro no.
    const r=blockEditor.getBoundingClientRect();
    if(e.clientX<r.left||e.clientX>r.right||e.clientY<r.top||e.clientY>r.bottom)closeBlockEditor();
  });
  blockEditor.addEventListener("cancel",e=>{e.preventDefault();closeBlockEditor();});
}
function replaceController(oldId,type){
  const old=blocks.get(oldId); if(!old||old.ctrl===type)return;
  const newId={P:"ctrlP",PI:"ctrlPI",PD:"ctrlPD",PID:"pid"}[type];
  const {x,y,on}=old;
  closeBlockEditorIf(oldId);
  blocks.delete(oldId); old.el.remove(); flags.pid=false; controllerType=null;
  makeBlock(newId,{...OPTIONAL[newId],x,y},false);
  const nb=blocks.get(newId); nb.x=x; nb.y=y; place(nb);
  if(!on){nb.on=false;flags.pid=false;nb.el.classList.add("off");
    const btn=nb.el.querySelector('[data-op="toggle"]');if(btn)btn.textContent="Activar";}
  if(!diagramCustom)layoutMainLoop(); else drawWires();
  refreshPalette(); refreshBlockLabels(); boardNote(); syncOutputs(); run(true);
  openBlockEditor(newId);
}
function replaceSource(fromId,type){
  const from=blocks.get(fromId);
  if(type===sourceType&&fromId!=="ref")return;
  // Quita cualquier bloque fuente anterior: una sola entrada a la vez.
  let oldPos=null, wasOn=true;
  for(const [oid,ob] of [...blocks])if(ob.source){
    oldPos={x:ob.x,y:ob.y}; wasOn=ob.on;
    blocks.delete(oid); ob.el.remove(); flags[oid]=false;
  }
  sourceType=type;
  if(type==="step"){
    refreshPalette(); refreshBlockLabels(); boardNote(); syncOutputs(); run(true);
    openBlockEditor("ref"); return;
  }
  const def={...OPTIONAL[type]};
  if(oldPos){def.x=oldPos.x;def.y=oldPos.y;}
  makeBlock(type,def,false);
  const nb=blocks.get(type);
  if(oldPos){nb.x=oldPos.x;nb.y=oldPos.y;place(nb);}
  if(!wasOn){nb.on=false;flags[type]=false;nb.el.classList.add("off");
    const btn=nb.el.querySelector('[data-op="toggle"]');if(btn)btn.textContent="Activar";}
  refreshPalette(); refreshBlockLabels(); boardNote(); syncOutputs(); run(true);
  openBlockEditor(type);
}
