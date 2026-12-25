/* 03-simulacion.js — parte del simulador; cargar en orden numérico (ámbito global compartido). */
/* ---------------- Simulación RK4 ---------------- */
const T = 12, DT = 0.001; // filtro PID vigente: Q.pidFilterTau
let series = [], metrics = {};
function simulate(){
  const {K,zeta,wn,ta} = P, {Kp,Ki,Kd,none} = gains();
  // ∫e, filtro derivada, actuador, y, dy, Integrator, Derivative, Transfer Fcn, Zero-Pole, Lead, Rate Limiter
  let s = [0,0,0,0,0,0,0,0,0,0,0];
  const hist = [];                   // historial de y para el retardo puro
  const uHist=[]; let heldU=0, discreteIntegral=0, lastDiscreteStep=-1;
  series = [];
  const deriv = (st,t) => {
    let ym = closedLoop() ? Q.sensorH*st[3] : 0;
    if (flags.delay && closedLoop()){
      const back = Math.max(0, Math.round((t-Q.delayTau)/DT));
      ym = Q.sensorH*(hist[Math.min(back, hist.length-1)] ?? 0);
    }
    if (flags.unitDelay && closedLoop()){
      const back=Math.max(0,Math.round((t-Q.unitDelayTs)/DT));
      ym=Q.sensorH*(hist[Math.min(back,hist.length-1)] ?? 0);
    }
    if (flags.noise && closedLoop())
      ym += Q.noiseAmp*Math.sin(37*t) + 0.6*Q.noiseAmp*Math.sin(91*t+1.7);
    const r=referenceAt(t), e = r - ym;
    let u = none ? (closedLoop()?e:r) : Kp*e + Ki*st[0] + Kd*(e-st[1])/Q.pidFilterTau;
    if(flags.gain)u*=Q.gainValue;
    if(flags.product)u*=1+Q.productDepth*Math.sin(Q.productFreq*t);
    if(flags.abs)u=Math.abs(u);
    // Bloques continuos en serie: cada uno tiene su estado y entra de verdad en la dinámica.
    const dIntegrator=flags.integrator?u:0; if(flags.integrator)u=st[5];
    const dDerivative=flags.derivative?(u-st[6])/Q.derivativeTau:0; if(flags.derivative)u=(u-st[6])/Q.derivativeTau;
    const dTransfer=flags.transferFcn?(u-st[7])/Q.transferTau:0; if(flags.transferFcn)u=st[7];
    const dZeroPole=flags.zeroPole?(-Q.zeroPolePole*st[8]+u):0; if(flags.zeroPole)u=u+(Q.zeroPoleZero-Q.zeroPolePole)*st[8]; // (s+z)/(s+p)=1+(z−p)/(s+p)
    const dLead=flags.leadLag?(u-st[9])/Q.leadPoleTau:0; if(flags.leadLag)u=(Q.leadZeroTau*u+(Q.leadPoleTau-Q.leadZeroTau)*st[9])/Q.leadPoleTau;
    if(flags.discreteIntegrator)u=discreteIntegral;
    if(flags.deadZone)u=Math.abs(u)<Q.deadZoneWidth?0:u-Math.sign(u)*Q.deadZoneWidth;
    if(flags.relay)u=u>=0?Q.relayAmp:-Q.relayAmp;
    const dRate=flags.rateLimiter?Math.max(-Q.rateLimit,Math.min(Q.rateLimit,(u-st[10])/0.02)):0;
    if(flags.rateLimiter)u=st[10];
    if(flags.zoh)u=heldU;
    if (flags.sat) u = Math.max(-Q.satLimit, Math.min(Q.satLimit,u));
    const d = flags.dist && t >= Q.distTime ? Q.distAmp : 0;
    if (!flags.plant) return [e,(e-st[1])/Q.pidFilterTau,0,0,0,dIntegrator,dDerivative,dTransfer,dZeroPole,dLead,dRate];
    return [e, (e-st[1])/Q.pidFilterTau, (u+d-st[2])/ta, st[4],
            wn*wn*(K*st[2]-st[3]) - 2*zeta*wn*st[4],
            dIntegrator,dDerivative,dTransfer,dZeroPole,dLead,dRate];
  };
  for (let i=0;i<=T/DT;i++){
    const t = i*DT;
    if(flags.zoh && i%Math.max(1,Math.round(Q.zohTs/DT))===0){
      // retenedor: muestrea la acción actual sin retención y la mantiene Ts
      const ym0=closedLoop()?Q.sensorH*s[3]:0, e0=referenceAt(t)-ym0;
      heldU=none?(closedLoop()?e0:referenceAt(t)):Kp*e0+Ki*s[0]+Kd*(e0-s[1])/Q.pidFilterTau;
      if(flags.gain)heldU*=Q.gainValue;
    }
    if(flags.discreteIntegrator){
        const stepIndex=Math.floor(t/Q.discreteTs);
      if(stepIndex!==lastDiscreteStep){
        lastDiscreteStep=stepIndex;
        const ym0=closedLoop()?Q.sensorH*s[3]:0, e0=referenceAt(t)-ym0;
        let u0=none?(closedLoop()?e0:referenceAt(t)):Kp*e0+Ki*s[0]+Kd*(e0-s[1])/Q.pidFilterTau;
        if(flags.gain)u0*=Q.gainValue;
        discreteIntegral+=u0*Q.discreteTs;
      }
    }
    hist.push(s[3]);
    if (i % 10 === 0) series.push([t, flags.plant ? s[3] : 0]);
    if (Math.abs(s[3]) > 50) { // inestable: recorta para que la gráfica siga legible
      for (let j=i;j<=T/DT;j+=10) series.push([j*DT, Math.sign(s[3])*50]);
      break;
    }
    const k1=deriv(s,t), k2=deriv(s.map((v,j)=>v+DT/2*k1[j]),t+DT/2),
          k3=deriv(s.map((v,j)=>v+DT/2*k2[j]),t+DT/2), k4=deriv(s.map((v,j)=>v+DT*k3[j]),t+DT);
    s = s.map((v,j)=>v+DT/6*(k1[j]+2*k2[j]+2*k3[j]+k4[j]));
  }
  computeMetrics();
}
function computeMetrics(){
  const ys = series.map(p=>p[1]);
  const target = referenceTarget(), targetAbs=Math.max(Math.abs(target),0.05);
  const peak = Math.max(...ys), trough = Math.min(...ys);
  const over = Math.max(0,((target>=0?peak:-trough)-targetAbs)/targetAbs*100);
  const tAt = frac => { const level=target*frac;
    const p = series.find(p=>target>=0?p[1]>=level:p[1]<=level); return p ? p[0] : null; };
  const t10=tAt(.1), t90=tAt(.9);
  const band=Math.max(.02*targetAbs,.005);
  let settle = null;
  for (let i=series.length-1;i>=0;i--)
    if (Math.abs(series[i][1]-target) > band){ settle = i<series.length-1 ? series[i+1][0] : null; break; }
  if (settle === null && Math.abs(ys[ys.length-1]-target) <= band) settle = 0;
  const tail = series.filter(p=>p[0]>10).map(p=>Math.abs(p[1]-target));
  const tailMax = Math.max(...tail);
  const ess = target - ys.slice(-50).reduce((a,b)=>a+b,0)/50;
  metrics = {peak,trough,over,rise:(t10!==null&&t90!==null)?t90-t10:null,settle,tailMax,ess};

  let regime, why, color;
  if (!flags.plant){ regime="Sin planta"; why="El bloque de la planta está desactivado."; color="#a9b8d8"; }
  else if (!closedLoop()){ regime="Lazo abierto";
    why=`Fuente ${sourceLabel()}. Sin sumador + sensor no hay corrección: nadie mide y resta la salida.` +
      (gains().Ki>0 ? " Y ojo: el término integral sigue acumulando un error que nunca se corrige, por eso la salida se dispara." :
       " La salida llega a donde la planta quiera, no a la referencia.");
    color="#f59e0b"; }
  else if (peak >= 49 || tailMax > 2*targetAbs){ regime="Inestable ⚠";
    why="La oscilación crece sin parar: la ganancia del lazo es demasiado alta para el retardo presente. En un robot esto es el zigzag que se sale de la línea.";
    color="#fb7185"; }
  else if (tailMax > .25*targetAbs){ regime="Oscilación sostenida / casi inestable";
    why="La respuesta sigue oscilando al final de la ventana: el lazo está al borde de la inestabilidad.";
    color="#fb7185"; }
  else if (over > 25){ regime="Subamortiguado fuerte";
    why="Sobrepaso grande y varios cruces: rápido, pero se pasa de largo una y otra vez."; color="#f59e0b"; }
  else if (over > 2){ regime="Subamortiguado";
    why="Sobrepasa un poco y se asienta: suele ser el compromiso rápido y aceptable."; color="#38bdf8"; }
  else if (metrics.rise !== null && metrics.rise > 2.2){ regime="Sobreamortiguado lento";
    why="Sin sobrepaso, pero tarda en llegar: seguro y perezoso."; color="#a9b8d8"; }
  else { regime="Críticamente amortiguado / rápido sin sobrepaso";
    why="Llega pronto y sin pasarse: el punto dulce del ajuste."; color="#34d399"; }

  const r = $("#regime"); r.textContent = regime; r.style.color = color;
  $("#regimeWhy").textContent = why;
  $("#mOver").textContent = over.toFixed(1)+" %";
  $("#mRise").textContent = metrics.rise===null ? "—" : metrics.rise.toFixed(2)+" s";
  $("#mSettle").textContent = settle===null ? "> 12 s" : settle.toFixed(2)+" s";
  $("#mErr").textContent = Math.abs(ess) > 5 ? "—" : ess.toFixed(3);
  if(flags.display)$("#boardNote").textContent += ` Display: y final ≈ ${ys[ys.length-1].toFixed(3)}.`;
  if(flags.scope||flags.mux)$("#boardNote").textContent += " Scope/Mux: la gráfica muestra r(t) en ámbar e y(t) en azul.";
}

