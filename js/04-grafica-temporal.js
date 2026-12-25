/* 04-grafica-temporal.js — parte del simulador; cargar en orden numérico (ámbito global compartido). */
/* ---------------- Gráfica con dibujo en vivo ---------------- */
const cv = $("#plot"), ctx = cv.getContext("2d");
let anim = null;
function drawPlot(progress){
  const dpr = window.devicePixelRatio || 1;
  const W = cv.clientWidth, H = cv.clientHeight;
  if (cv.width !== W*dpr){ cv.width = W*dpr; cv.height = H*dpr; }
  ctx.setTransform(dpr,0,0,dpr,0,0);
  ctx.clearRect(0,0,W,H);
  const padL=46,padR=14,padT=16,padB=34, iw=W-padL-padR, ih=H-padT-padB;
  const target=referenceTarget();
  let yMax = Math.max(1.4, target*1.25, Math.min(6, metrics.peak*1.08));
  let yMin = Math.min(-0.25, target*1.25, Math.max(-4, metrics.trough*1.08));
  const X = t => padL + iw*t/T, Y = y => padT + ih*(yMax-y)/(yMax-yMin);

  ctx.font = "12px system-ui"; ctx.fillStyle = "#a9b8d8"; ctx.strokeStyle = "#26355c";
  for (let t=0;t<=T;t+=2){ ctx.beginPath();ctx.moveTo(X(t),padT);ctx.lineTo(X(t),padT+ih);ctx.stroke();
    ctx.fillText(t+" s", X(t)-8, H-12); }
  const step = (yMax-yMin) > 3 ? 1 : 0.5;
  for (let y=Math.ceil(yMin/step)*step; y<=yMax; y+=step){
    ctx.beginPath();ctx.moveTo(padL,Y(y));ctx.lineTo(padL+iw,Y(y));ctx.stroke();
    ctx.fillText(y.toFixed(1), 12, Y(y)+4); }
  // banda ±2 % alrededor del valor objetivo de la entrada
  const band=Math.max(.02*Math.abs(target),.005);
  ctx.fillStyle = "rgba(52,211,153,.13)";
  ctx.fillRect(padL, Y(target+band), iw, Y(target-band)-Y(target+band));
  // referencia r(t): Step, Ramp, Sine Wave, Pulse, Constant o Clock
  ctx.strokeStyle = "#f59e0b"; ctx.lineWidth = 2; ctx.setLineDash([7,5]);
  ctx.beginPath();
  for(let i=0;i<series.length;i++){
    const t=series[i][0], r=Math.max(yMin,Math.min(yMax,referenceAt(t)));
    i===0?ctx.moveTo(X(t),Y(r)):ctx.lineTo(X(t),Y(r));
  }
  ctx.stroke(); ctx.setLineDash([]);
  // salida dibujándose
  const n = Math.max(2, Math.floor(series.length*progress));
  ctx.strokeStyle = "#38bdf8"; ctx.lineWidth = 3; ctx.lineJoin = "round";
  ctx.beginPath();
  for (let i=0;i<n;i++){
    const [t,y] = series[i];
    const yy = Math.max(yMin, Math.min(yMax,y));
    i===0 ? ctx.moveTo(X(t),Y(yy)) : ctx.lineTo(X(t),Y(yy));
  }
  ctx.stroke();
  const [lt,ly] = series[n-1];
  ctx.fillStyle = "#e8eefc";
  ctx.beginPath(); ctx.arc(X(lt), Y(Math.max(yMin,Math.min(yMax,ly))), 5, 0, 7); ctx.fill();
  ctx.fillStyle = "#a9b8d8"; ctx.fillText("y(t)", padL+6, padT+14);
}

