/* 05-raices-bode-nyquist.js — parte del simulador; cargar en orden numérico (ámbito global compartido). */
/* ---------------- Lugar de las raíces + Bode + Nyquist ----------------
   L(s) = C(s)G(s) racional; μ multiplica la ganancia de lazo.
   Raíces por Durand–Kerner; respuesta en frecuencia evaluando L(jω). */
const cAdd=(a,b)=>[a[0]+b[0],a[1]+b[1]], cSub=(a,b)=>[a[0]-b[0],a[1]-b[1]],
      cMul=(a,b)=>[a[0]*b[0]-a[1]*b[1],a[0]*b[1]+a[1]*b[0]],
      cDiv=(a,b)=>{const d=b[0]*b[0]+b[1]*b[1];return [(a[0]*b[0]+a[1]*b[1])/d,(a[1]*b[0]-a[0]*b[1])/d];},
      cAbs=a=>Math.hypot(a[0],a[1]);
function trimPoly(c){
  const m=Math.max(...c.map(Math.abs),1e-12); let i=0;
  while(i<c.length-1 && Math.abs(c[i])<1e-10*m) i++;
  return c.slice(i);
}
function loopPolys(){
  const {K,zeta,wn,ta}=P, {Kp,Ki,Kd,none}=gains(), wn2=wn*wn;
  let cNum=!none?[Kp*Q.pidFilterTau+Kd,Kp+Ki*Q.pidFilterTau,Ki]:[1];
  let cDen=!none?[Q.pidFilterTau,1,0]:[1];
  // Bloques lineales en serie editables: también mueven raíces, Bode y Nyquist.
  let extraNum=[1], extraDen=[1];
  if(flags.gain)extraNum=polyMul(extraNum,[Q.gainValue]);
  if(flags.integrator)extraDen=polyMul(extraDen,[1,0]);
  if(flags.derivative){extraNum=polyMul(extraNum,[1,0]);extraDen=polyMul(extraDen,[Q.derivativeTau,1]);}
  if(flags.transferFcn)extraDen=polyMul(extraDen,[Q.transferTau,1]);
  if(flags.zeroPole){extraNum=polyMul(extraNum,[1,Q.zeroPoleZero]);extraDen=polyMul(extraDen,[1,Q.zeroPolePole]);}
  if(flags.leadLag){extraNum=polyMul(extraNum,[Q.leadZeroTau,1]);extraDen=polyMul(extraDen,[Q.leadPoleTau,1]);}
  const gNum=flags.plant?[K*wn2]:[0];
  const gDen=[ta,1+2*zeta*wn*ta,2*zeta*wn+ta*wn2,wn2];
  let num=trimPoly(polyMul(polyMul(cNum,extraNum),gNum));
  let den=trimPoly(polyMul(polyMul(cDen,extraDen),gDen));
  if(closedLoop())num=num.map(v=>v*Q.sensorH); // L(s)=C(s)G(s)H(s)
  // cancela factores s comunes (p. ej. Ki=0: el integrador no existe)
  const tz=c=>{let n=0;while(n<c.length-1&&Math.abs(c[c.length-1-n])<1e-12)n++;return n;};
  const k=Math.min(tz(num),tz(den));
  if(k){num=num.slice(0,-k);den=den.slice(0,-k);}
  return {num,den};
}
function polyRoots(cIn){
  const c=trimPoly(cIn), n=c.length-1;
  if(n<=0) return [];
  if(n===1) return [[-c[1]/c[0],0]];
  if(n===2){
    const a=c[0],b=c[1],d=c[2], disc=b*b-4*a*d;
    if(disc>=0){const r=Math.sqrt(disc);return [[(-b+r)/(2*a),0],[(-b-r)/(2*a),0]];}
    const r=Math.sqrt(-disc);return [[-b/(2*a),r/(2*a)],[-b/(2*a),-r/(2*a)]];
  }
  const a=c.map(v=>v/c[0]);
  const R=1+Math.max(...a.slice(1).map(Math.abs));
  let roots=Array.from({length:n},(_,i)=>{
    const t=2*Math.PI*i/n+0.4; return [R*Math.cos(t),R*Math.sin(t)];});
  const evalP=z=>{let r=[a[0],0];for(let i=1;i<a.length;i++)r=cAdd(cMul(r,z),[a[i],0]);return r;};
  for(let it=0;it<300;it++){
    let maxDelta=0;
    roots=roots.map((z,i)=>{
      let denom=[1,0];
      roots.forEach((w,j)=>{if(j!==i)denom=cMul(denom,cSub(z,w));});
      if(cAbs(denom)<1e-14) denom=[1e-14,1e-14];
      const delta=cDiv(evalP(z),denom);
      maxDelta=Math.max(maxDelta,cAbs(delta));
      return cSub(z,delta);
    });
    if(maxDelta<1e-12) break;
  }
  return roots;
}
let locusData=null, freqData=null;
function computeLocus(){
  const {num,den}=loopPolys();
  const openPoles=polyRoots(den), zeros=num.every(v=>Math.abs(v)<1e-12)?[]:polyRoots(num);
  const mus=[0];
  for(let i=0;i<=110;i++) mus.push(Math.pow(10,-2.5+(Math.log10(6)+2.5)*i/110));
  if(!mus.some(m=>Math.abs(m-1)<1e-9)) mus.push(1);
  mus.sort((a,b)=>a-b);
  const branches=openPoles.map(p=>[p]); let prev=openPoles;
  for(const mu of mus.slice(1)){
    const roots=polyRoots(polyAdd(den,num.map(v=>v*mu)));
    const used=new Set(), ordered=[];
    for(const p of prev){
      let best=-1,bd=1e99;
      roots.forEach((r,j)=>{if(!used.has(j)){const d=cAbs(cSub(r,p));if(d<bd){bd=d;best=j;}}});
      used.add(best); ordered.push(roots[best]);
    }
    ordered.forEach((r,i)=>branches[i].push(r)); prev=ordered;
  }
  const current=closedLoop()?polyRoots(polyAdd(den,num)):openPoles;
  // μ crítico: primer cruce al semiplano derecho
  const maxRe=mu=>Math.max(...polyRoots(polyAdd(den,num.map(v=>v*mu))).map(r=>r[0]));
  let muCrit=null, prevMu=1e-3, prevVal=maxRe(prevMu);
  for(let i=1;i<=160 && muCrit===null;i++){
    const mu=Math.pow(10,-3+5*i/160), val=maxRe(mu);
    if(prevVal<0 && val>=0){
      let lo=prevMu,hi=mu;
      for(let j=0;j<40;j++){const mid=(lo+hi)/2; (maxRe(mid)<0)?lo=mid:hi=mid;}
      muCrit=(lo+hi)/2;
    }
    prevMu=mu; prevVal=val;
  }
  locusData={num,den,openPoles,zeros,branches,mus,current,muCrit};
  // Texto: estado y lista de polos
  const fmt=z=>`${z[0].toFixed(2)}${Math.abs(z[1])>0.005?(z[1]>=0?" + ":" − ")+Math.abs(z[1]).toFixed(2)+"j":""}`;
  const stable=current.every(z=>z[0]<-1e-6), marginal=current.some(z=>Math.abs(z[0])<=1e-6);
  const st=$("#locusState"), why=$("#locusWhy");
  if(!flags.plant){st.textContent="Sin planta";st.style.color="#a9b8d8";why.textContent="Activa la planta para ver el lugar de las raíces.";}
  else if(!closedLoop()){st.textContent="Lazo abierto — polos en ✕";st.style.color="#f59e0b";
    why.textContent="Sin sumador + sensor no hay realimentación: los polos son los de lazo abierto y nadie los mueve.";}
  else if(!stable && !marginal){st.textContent="Inestable ⚠ — polo en el semiplano derecho";st.style.color="#fb7185";
    why.textContent=`La ganancia ya cruzó el eje imaginario${muCrit?` (μ crítico ≈ ${muCrit.toFixed(2)}; estás en μ = 1)`:""}. Baja K o Kp, o sube Kd.`;}
  else if(marginal){st.textContent="Marginal — polo sobre el eje imaginario";st.style.color="#f59e0b";
    why.textContent="Oscilación sostenida: estás justo en el borde.";}
  else{st.textContent="Estable — todos los polos a la izquierda";st.style.color="#34d399";
    why.textContent=muCrit?`Puedes multiplicar la ganancia de lazo por ≈ ${muCrit.toFixed(2)} antes de cruzar al semiplano derecho.`
      :"No hay cruce al semiplano derecho ni multiplicando la ganancia por 100.";}
  $("#poleList").innerHTML=flags.plant?
    "<b>Polos de lazo cerrado actuales:</b> "+current.map(fmt).join(" &nbsp;·&nbsp; ")+
    (zeros.length?`<br><b>Ceros:</b> `+zeros.map(fmt).join(" &nbsp;·&nbsp; "):"")+
    (flags.delay&&closedLoop()?`<br><span class='note'>Con retardo puro e<sup>−${Q.delayTau}s</sup> el lugar exacto se deforma; se dibuja la parte racional.</span>`:""):"";
}
function setupCanvas(cv){
  const dpr=window.devicePixelRatio||1,W=cv.clientWidth,H=cv.clientHeight;
  if(cv.width!==Math.round(W*dpr)){cv.width=W*dpr;cv.height=H*dpr;}
  const c=cv.getContext("2d");c.setTransform(dpr,0,0,dpr,0,0);c.clearRect(0,0,W,H);
  return [c,W,H];
}
let locusView=null, locusGeom=null;
const clampLocus=(v,lo,hi)=>Math.max(lo,Math.min(hi,v));
function niceLocusStep(span,target=8){
  const raw=Math.max(span,1e-12)/target, mag=Math.pow(10,Math.floor(Math.log10(raw))), norm=raw/mag;
  return (norm<=1?1:norm<=2?2:norm<=5?5:10)*mag;
}
function formatLocusTick(v,step){
  const decimals=step>=1?0:Math.min(6,Math.ceil(-Math.log10(step)));
  return Number(v.toFixed(decimals)).toString();
}
function drawLocus(){
  if(!locusData) return;
  const [c,W,H]=setupCanvas($("#locus"));
  const {openPoles,zeros,branches,current}=locusData;
  const core=[...openPoles,...zeros,...current,[0,0]];
  let autoXMin=Math.min(...core.map(z=>z[0]))-2, autoXMax=Math.max(...core.map(z=>z[0]),0)+1.5;
  let autoYMax=Math.max(...core.map(z=>Math.abs(z[1])),3)+1.5;
  autoXMin=Math.min(autoXMin,-5);
  const pad=42, top=14, iw=Math.max(80,W-pad-12), ih=Math.max(80,H-top-34);
  const autoScale=Math.min(iw/(autoXMax-autoXMin),ih/(2*autoYMax));
  const autoSpanX=iw/autoScale;
  const autoView={cx:(autoXMin+autoXMax)/2,cy:0,spanX:autoSpanX};
  const view=locusView?{...locusView}:{...autoView};
  view.spanX=clampLocus(view.spanX,0.01,1000);
  view.cx=clampLocus(view.cx,-1000,1000); view.cy=clampLocus(view.cy,-1000,1000);
  const spanY=view.spanX*ih/iw, scale=iw/view.spanX;
  const xMin=view.cx-view.spanX/2, xMax=view.cx+view.spanX/2;
  const yMin=view.cy-spanY/2, yMax=view.cy+spanY/2;
  locusGeom={pad,top,iw,ih,view,autoSpanX,scale};
  const zoomPct=autoSpanX/view.spanX*100;
  $("#locusZoomLevel").textContent=(zoomPct<10?zoomPct.toFixed(1):Math.round(zoomPct))+" %";
  const X=x=>pad+iw*(x-xMin)/view.spanX, Y=y=>top+ih*(yMax-y)/spanY;
  const xStep=niceLocusStep(view.spanX), yStep=niceLocusStep(spanY);

  c.save();
  c.beginPath(); c.rect(pad,top,iw,ih); c.clip();
  // semiplanos
  if(xMax>0){c.fillStyle="rgba(251,113,133,.10)";c.fillRect(Math.max(pad,X(0)),top,pad+iw-Math.max(pad,X(0)),ih);}
  if(xMin<0){c.fillStyle="rgba(52,211,153,.06)";c.fillRect(pad,top,Math.min(pad+iw,X(0))-pad,ih);}
  c.strokeStyle="#26355c";c.lineWidth=1;
  for(let x=Math.ceil(xMin/xStep)*xStep;x<=xMax+1e-12;x+=xStep){
    c.beginPath();c.moveTo(X(x),top);c.lineTo(X(x),top+ih);c.stroke();}
  for(let y=Math.ceil(yMin/yStep)*yStep;y<=yMax+1e-12;y+=yStep){
    c.beginPath();c.moveTo(pad,Y(y));c.lineTo(pad+iw,Y(y));c.stroke();}
  c.strokeStyle="#e8eefc";c.lineWidth=2;
  if(xMin<=0&&xMax>=0){c.beginPath();c.moveTo(X(0),top);c.lineTo(X(0),top+ih);c.stroke();}
  if(yMin<=0&&yMax>=0){c.beginPath();c.moveTo(pad,Y(0));c.lineTo(pad+iw,Y(0));c.stroke();}
  const cols=["#38bdf8","#f59e0b","#34d399","#c084fc","#fb7185","#facc15"];
  const clipSegment=(a,b)=>{
    let t0=0,t1=1; const dx=b[0]-a[0],dy=b[1]-a[1];
    for(const [p,q] of [[-dx,a[0]-xMin],[dx,xMax-a[0]],[-dy,a[1]-yMin],[dy,yMax-a[1]]]){
      if(Math.abs(p)<1e-15){if(q<0)return null;continue;}
      const r=q/p;
      if(p<0){if(r>t1)return null;if(r>t0)t0=r;}
      else{if(r<t0)return null;if(r<t1)t1=r;}
    }
    return [[a[0]+dx*t0,a[1]+dy*t0],[a[0]+dx*t1,a[1]+dy*t1]];
  };
  branches.forEach((br,i)=>{
    c.strokeStyle=cols[i%cols.length];c.lineWidth=2.4;c.lineJoin="round";c.beginPath();
    for(let j=1;j<br.length;j++){
      const seg=clipSegment(br[j-1],br[j]);
      if(!seg)continue;
      c.moveTo(X(seg[0][0]),Y(seg[0][1]));c.lineTo(X(seg[1][0]),Y(seg[1][1]));
    }
    c.stroke();
  });
  const visible=z=>z[0]>=xMin&&z[0]<=xMax&&z[1]>=yMin&&z[1]<=yMax;
  c.lineWidth=2.4;
  for(const z of openPoles){if(!visible(z))continue;c.strokeStyle="#e8eefc";const x=X(z[0]),y=Y(z[1]),r=6;
    c.beginPath();c.moveTo(x-r,y-r);c.lineTo(x+r,y+r);c.moveTo(x+r,y-r);c.lineTo(x-r,y+r);c.stroke();}
  for(const z of zeros){if(!visible(z))continue;c.strokeStyle="#facc15";c.beginPath();c.arc(X(z[0]),Y(z[1]),6,0,7);c.stroke();}
  for(const z of current){if(!visible(z))continue;c.fillStyle=z[0]>1e-6?"#fb7185":"#e8eefc";
    c.beginPath();c.arc(X(z[0]),Y(z[1]),6,0,7);c.fill();
    c.strokeStyle="#0b1224";c.lineWidth=2;c.stroke();}
  c.restore();

  c.fillStyle="#a9b8d8";c.font="11px system-ui";c.textAlign="center";
  for(let x=Math.ceil(xMin/xStep)*xStep;x<=xMax+1e-12;x+=xStep)
    c.fillText(formatLocusTick(x,xStep),X(x),H-16);
  c.textAlign="right";
  for(let y=Math.ceil(yMin/yStep)*yStep;y<=yMax+1e-12;y+=yStep)
    if(Math.abs(y)>yStep*1e-9)c.fillText(formatLocusTick(y,yStep)+"j",pad-6,Y(y)+4);
  c.textAlign="left";
  c.fillText("Re",pad+iw-24,top+ih-8);
  c.fillText("Im",clampLocus((xMin<=0&&xMax>=0?X(0):pad)+7,pad+7,pad+iw-24),top+13);
}
function currentLocusView(){
  if(locusView) return {...locusView};
  if(!locusGeom) drawLocus();
  return locusGeom?{...locusGeom.view}:{cx:0,cy:0,spanX:10};
}
function zoomLocus(factor,px=null,py=null){
  if(!locusGeom) drawLocus();
  if(!locusGeom) return;
  const {pad,top,iw,ih}=locusGeom, view=currentLocusView();
  const anchorX=px===null?pad+iw/2:clampLocus(px,pad,pad+iw);
  const anchorY=py===null?top+ih/2:clampLocus(py,top,top+ih);
  const oldScale=iw/view.spanX;
  const dataX=view.cx+(anchorX-pad-iw/2)/oldScale;
  const dataY=view.cy-(anchorY-top-ih/2)/oldScale;
  const spanX=clampLocus(view.spanX/Math.max(factor,1e-9),0.01,1000);
  const newScale=iw/spanX;
  locusView={
    cx:clampLocus(dataX-(anchorX-pad-iw/2)/newScale,-1000,1000),
    cy:clampLocus(dataY+(anchorY-top-ih/2)/newScale,-1000,1000),
    spanX
  };
  drawLocus();
}
function panLocus(dx,dy){
  if(!locusGeom) drawLocus();
  if(!locusGeom) return;
  const view=currentLocusView(), scale=locusGeom.iw/view.spanX;
  locusView={cx:clampLocus(view.cx-dx/scale,-1000,1000),
             cy:clampLocus(view.cy+dy/scale,-1000,1000),spanX:view.spanX};
  drawLocus();
}
function resetLocusView(){locusView=null;drawLocus();}
function initLocusZoom(){
  const cv=$("#locus"), pointers=new Map();
  const pos=e=>{const r=cv.getBoundingClientRect();return {x:e.clientX-r.left,y:e.clientY-r.top};};
  $("#locusZoomIn").onclick=()=>zoomLocus(1.45);
  $("#locusZoomOut").onclick=()=>zoomLocus(1/1.45);
  $("#locusResetView").onclick=resetLocusView;
  cv.addEventListener("wheel",e=>{
    e.preventDefault();
    const p=pos(e), factor=clampLocus(Math.exp(-e.deltaY*0.0015),0.2,5);
    zoomLocus(factor,p.x,p.y);
  },{passive:false});
  cv.addEventListener("dblclick",e=>{
    e.preventDefault(); const p=pos(e); zoomLocus(e.shiftKey?1/1.8:1.8,p.x,p.y);
  });
  cv.addEventListener("pointerdown",e=>{
    cv.focus({preventScroll:true});
    pointers.set(e.pointerId,pos(e));
    try{cv.setPointerCapture(e.pointerId);}catch(_){}
    e.preventDefault();
  });
  cv.addEventListener("pointermove",e=>{
    if(!pointers.has(e.pointerId))return;
    const before=[...pointers.values()], next=pos(e);
    pointers.set(e.pointerId,next);
    const after=[...pointers.values()];
    if(after.length===1){
      panLocus(next.x-before[0].x,next.y-before[0].y);
    }else if(after.length>=2&&before.length>=2){
      const mid=a=>({x:(a[0].x+a[1].x)/2,y:(a[0].y+a[1].y)/2});
      const dist=a=>Math.max(1,Math.hypot(a[0].x-a[1].x,a[0].y-a[1].y));
      const oldMid=mid(before), newMid=mid(after);
      panLocus(newMid.x-oldMid.x,newMid.y-oldMid.y);
      zoomLocus(clampLocus(dist(after)/dist(before),0.5,2),newMid.x,newMid.y);
    }
    e.preventDefault();
  });
  const release=e=>{pointers.delete(e.pointerId);};
  cv.addEventListener("pointerup",release);
  cv.addEventListener("pointercancel",release);
  cv.addEventListener("keydown",e=>{
    const stepPx=42;
    if(e.key==="+"||e.key==="="){zoomLocus(1.35);e.preventDefault();}
    else if(e.key==="-"||e.key==="_"){zoomLocus(1/1.35);e.preventDefault();}
    else if(e.key==="0"||e.key==="Home"){resetLocusView();e.preventDefault();}
    else if(e.key==="ArrowLeft"){panLocus(stepPx,0);e.preventDefault();}
    else if(e.key==="ArrowRight"){panLocus(-stepPx,0);e.preventDefault();}
    else if(e.key==="ArrowUp"){panLocus(0,stepPx);e.preventDefault();}
    else if(e.key==="ArrowDown"){panLocus(0,-stepPx);e.preventDefault();}
  });
}
initLocusZoom();

function evalLoop(w){
  const {num,den}=locusData, s=[0,w];
  const ev=coef=>{let r=[coef[0],0];for(let i=1;i<coef.length;i++)r=cAdd(cMul(r,s),[coef[i],0]);return r;};
  let L=cDiv(ev(num),ev(den));
  if(flags.delay&&closedLoop())L=cMul(L,[Math.cos(-Q.delayTau*w),Math.sin(-Q.delayTau*w)]);
  return L;
}
function computeFreq(){
  const ws=[],mag=[],phase=[],pts=[];
  let prevPh=null,offset=0;
  for(let i=0;i<=600;i++){
    const w=Math.pow(10,-2+4*i/600), L=evalLoop(w);
    let ph=Math.atan2(L[1],L[0])*180/Math.PI;
    if(prevPh!==null){
      while(ph+offset-prevPh>180)offset-=360;
      while(ph+offset-prevPh<-180)offset+=360;
    }
    ph+=offset; prevPh=ph;
    ws.push(w);mag.push(20*Math.log10(Math.max(cAbs(L),1e-12)));phase.push(ph);pts.push(L);
  }
  const cross=(arr,target)=>{
    const out=[];
    for(let i=1;i<arr.length;i++){
      if((arr[i-1]-target)*(arr[i]-target)<=0 && arr[i]!==arr[i-1]){
        const f=(target-arr[i-1])/(arr[i]-arr[i-1]);
        out.push({w:Math.pow(10,Math.log10(ws[i-1])+f*(Math.log10(ws[i])-Math.log10(ws[i-1]))),
                  mag:mag[i-1]+f*(mag[i]-mag[i-1]),phase:phase[i-1]+f*(phase[i]-phase[i-1])});
      }
    }return out;
  };
  const gc=cross(mag,0), pc=cross(phase,-180);
  const pmList=gc.map(g=>({...g,pm:180+g.phase}));
  const gmList=pc.map(g=>({...g,gm:-g.mag}));
  const pm=pmList.length?pmList.reduce((a,b)=>b.pm<a.pm?b:a):null;
  const gm=gmList.length?gmList.reduce((a,b)=>b.gm<a.gm?b:a):null;
  freqData={ws,mag,phase,pts,pm,gm};
  const st=$("#marginState"),why=$("#marginWhy");
  $("#mGM").textContent=gm?gm.gm.toFixed(1)+" dB":"∞ (sin cruce)";
  $("#mPM").textContent=pm?pm.pm.toFixed(0)+"°":"—";
  $("#mWgc").textContent=pm?pm.w.toFixed(2)+" rad/s":"—";
  $("#mWpc").textContent=gm?gm.w.toFixed(2)+" rad/s":"—";
  if(!flags.plant){st.textContent="Sin planta";st.style.color="#a9b8d8";why.textContent="Activa la planta para ver Bode y Nyquist.";}
  else if(!closedLoop()){st.textContent="Lazo abierto — márgenes no aplican";st.style.color="#f59e0b";
    why.textContent="Se dibuja L(jω), pero sin sumador + sensor no hay lazo que estabilizar.";}
  else if((pm&&pm.pm<0)||(gm&&gm.gm<0)){st.textContent="Inestable ⚠ — margen negativo";st.style.color="#fb7185";
    why.textContent="El Nyquist rodea el −1 y los polos ya están en el semiplano derecho.";}
  else if(pm&&pm.pm<30){st.textContent="Estable pero frágil";st.style.color="#f59e0b";
    why.textContent="Margen de fase menor de 30°: oscilará mucho y cualquier retardo extra lo inestabiliza.";}
  else{st.textContent="Estable con margen sano";st.style.color="#34d399";
    why.textContent="La curva de Nyquist pasa lejos del −1: hay holgura de ganancia y de fase.";}
  $("#nyquistNote").textContent=!closedLoop()?
    "Lazo abierto: la curva es solo L(jω); el criterio del −1 aplica al cerrar el lazo.":
    (pm&&pm.pm<0)||(gm&&gm.gm<0)?"La curva rodea el punto crítico −1: lazo cerrado inestable.":
    "La curva no rodea el −1: lazo cerrado estable. La distancia al −1 es tu margen.";
}
function drawBode(){
  if(!freqData)return;
  const [c,W,H]=setupCanvas($("#bode"));
  const {ws,mag,phase,pm,gm}=freqData;
  const padL=48,padR=12,iw=W-padL-padR,panelH=(H-52)/2;
  const X=w=>padL+iw*(Math.log10(w)+2)/4;
  let mMax=Math.min(80,Math.max(20,Math.ceil(Math.max(...mag)/20)*20));
  let mMin=Math.max(-100,Math.min(-40,Math.floor(Math.min(...mag)/20)*20));
  let pMax=Math.max(0,Math.ceil(Math.max(...phase)/90)*90);
  let pMin=Math.min(-180,Math.floor(Math.min(...phase)/90)*90);
  const panels=[
    {y0:22,h:panelH,arr:mag,min:mMin,max:mMax,unit:"dB",zero:0,col:"#38bdf8",label:"|L(jω)| dB"},
    {y0:34+panelH,h:panelH,arr:phase,min:pMin,max:pMax,unit:"°",zero:-180,col:"#f59e0b",label:"∠L(jω)"},
  ];
  c.font="11px system-ui";
  for(const pn of panels){
    const Y=v=>pn.y0+pn.h*(pn.max-v)/(pn.max-pn.min);
    c.strokeStyle="#26355c";c.fillStyle="#a9b8d8";c.lineWidth=1;
    for(let d=-2;d<=2;d++){const x=X(Math.pow(10,d));
      c.beginPath();c.moveTo(x,pn.y0);c.lineTo(x,pn.y0+pn.h);c.stroke();
      if(pn===panels[1])c.fillText((Math.pow(10,d))+"",x-8,H-8);}
    const stp=pn.unit==="dB"?20:90;
    for(let v=Math.ceil(pn.min/stp)*stp;v<=pn.max;v+=stp){
      c.beginPath();c.moveTo(padL,Y(v));c.lineTo(padL+iw,Y(v));c.stroke();
      c.fillText(v+pn.unit,4,Y(v)+4);}
    c.strokeStyle="#e8eefc";c.setLineDash([6,5]);c.lineWidth=1.6;
    c.beginPath();c.moveTo(padL,Y(pn.zero));c.lineTo(padL+iw,Y(pn.zero));c.stroke();c.setLineDash([]);
    c.strokeStyle=pn.col;c.lineWidth=2.6;c.lineJoin="round";c.beginPath();
    ws.forEach((w,i)=>{const v=Math.max(pn.min,Math.min(pn.max,pn.arr[i]));
      i===0?c.moveTo(X(w),Y(v)):c.lineTo(X(w),Y(v));});
    c.stroke();
    c.fillStyle="#a9b8d8";c.fillText(pn.label,padL+6,pn.y0+14);
    pn.Y=Y;
  }
  c.fillStyle="#a9b8d8";c.fillText("ω (rad/s)",padL+iw-58,H-8);
  const mark=(x,y,col)=>{c.fillStyle=col;c.beginPath();c.arc(x,y,5.5,0,7);c.fill();
    c.strokeStyle="#0b1224";c.lineWidth=2;c.stroke();};
  if(pm){mark(X(pm.w),panels[0].Y(0),"#34d399");mark(X(pm.w),panels[1].Y(pm.phase),"#34d399");}
  if(gm){mark(X(gm.w),panels[1].Y(-180),"#fb7185");mark(X(gm.w),panels[0].Y(gm.mag),"#fb7185");}
}
function drawNyquist(){
  if(!freqData)return;
  const [c,W,H]=setupCanvas($("#nyquist"));
  const {pts}=freqData, R=3, pad=36, iw=W-pad-14, ih=H-pad-16;
  const X=x=>pad+iw*(x+R)/(2*R), Y=y=>12+ih*(R-y)/(2*R);
  c.strokeStyle="#26355c";c.fillStyle="#a9b8d8";c.font="11px system-ui";c.lineWidth=1;
  for(let v=-3;v<=3;v++){
    c.beginPath();c.moveTo(X(v),12);c.lineTo(X(v),12+ih);c.stroke();
    c.beginPath();c.moveTo(pad,Y(v));c.lineTo(pad+iw,Y(v));c.stroke();
    c.fillText(String(v),X(v)-4,H-14); if(v!==0)c.fillText(v+"j",6,Y(v)+4);}
  c.strokeStyle="#47597f";c.setLineDash([5,5]);
  c.beginPath();c.ellipse(X(0),Y(0),iw/(2*R),ih/(2*R),0,0,7);c.stroke();c.setLineDash([]);
  c.fillText("círculo unidad",X(0.72),Y(0.78));
  c.strokeStyle="#e8eefc";c.lineWidth=1.6;
  c.beginPath();c.moveTo(X(0),12);c.lineTo(X(0),12+ih);c.stroke();
  c.beginPath();c.moveTo(pad,Y(0));c.lineTo(pad+iw,Y(0));c.stroke();
  const trace=(sign,col)=>{
    c.strokeStyle=col;c.lineWidth=2.6;c.lineJoin="round";c.beginPath();let pen=false;
    for(const L of pts){
      const x=L[0],y=sign*L[1];
      if(Math.abs(x)>R||Math.abs(y)>R){pen=false;continue;}
      pen?c.lineTo(X(x),Y(y)):c.moveTo(X(x),Y(y));pen=true;
    }c.stroke();
  };
  trace(-1,"#f59e0b"); trace(1,"#38bdf8");
  // punto crítico -1
  c.strokeStyle="#fb7185";c.lineWidth=3;const x=X(-1),y=Y(0),r=8;
  c.beginPath();c.moveTo(x-r,y-r);c.lineTo(x+r,y+r);c.moveTo(x+r,y-r);c.lineTo(x-r,y+r);c.stroke();
  c.fillStyle="#fb7185";c.font="bold 13px system-ui";c.fillText("−1",x-6,y-14);
  c.fillStyle="#a9b8d8";c.font="11px system-ui";
  c.fillText("Re L(jω)",pad+iw-62,Y(0)-8);c.fillText("Im",X(0)+7,24);
}

function run(animate){
  updateFormulas();
  computeLocus(); computeFreq();
  drawLocus(); drawBode(); drawNyquist();
  simulate();
  if (anim) cancelAnimationFrame(anim);
  if (!animate){ drawPlot(1); return; }
  const t0 = performance.now(), dur = 900;
  const frame = now => {
    const p = Math.min(1,(now-t0)/dur);
    drawPlot(p);
    if (p < 1) anim = requestAnimationFrame(frame);
  };
  anim = requestAnimationFrame(frame);
}
$("#replay").onclick = () => run(true);

