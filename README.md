# Simulador de Función de Transferencia con Retroalimentación

Simulador didáctico e interactivo de sistemas de control, implementado con HTML5, CSS3 y JavaScript puro, sin dependencias externas. El diagrama a bloques se construye arrastrando elementos estilo MATLAB/Simulink y libros de control tipo Dorf; cada cambio actualiza en vivo la función de transferencia, la respuesta temporal, el lugar de las raíces y el análisis en frecuencia (Bode y Nyquist).

$$G(s)=\frac{K}{a s^2+b s+c},\qquad \frac{Y(s)}{R(s)}=\frac{L(s)}{1+L(s)},\qquad L(s)=C(s)G(s)H(s)$$

**▶ Pruébalo en línea:** <https://jcteacher-lab.github.io/transferfunction/>

> «Si no se puede medir, no se puede mejorar.»
>
> — Máxima de ingeniería, paráfrasis de Lord Kelvin (1883). En este simulador es el corazón del lazo cerrado: medir la salida, compararla con la referencia y corregir el error.

---

## Índice

1. [Descripción general](#1-descripción-general)
2. [Objetivos](#2-objetivos)
3. [Fundamento teórico](#3-fundamento-teórico)
4. [Características de la aplicación](#4-características-de-la-aplicación)
5. [Guía de uso](#5-guía-de-uso)
6. [Arquitectura del proyecto](#6-arquitectura-del-proyecto)
7. [Interfaz y salidas visuales](#7-interfaz-y-salidas-visuales)
8. [Instalación y ejecución](#8-instalación-y-ejecución)
9. [Compatibilidad](#9-compatibilidad)
10. [Limitaciones conocidas](#10-limitaciones-conocidas)
11. [Posibles extensiones](#11-posibles-extensiones)
12. [Referencias](#12-referencias)
13. [Licencia](#13-licencia)
14. [Créditos](#14-créditos)
15. [Proyectos relacionados](#15-proyectos-relacionados)

---

## 1. Descripción general

**Simulador de Función de Transferencia con Retroalimentación** es una aplicación web autocontenida para enseñar ingeniería de control con las manos en el diagrama: se agregan o quitan bloques, se mueven las ganancias y la respuesta se dibuja al momento.

Arranca en **lazo cerrado** —Referencia → Sumador Σ → PID → Planta G(s) → Sensor H(s) → retroalimentación al sumador con signo −— y el lazo se abre al quitar o desactivar el sumador o el sensor. La planta es de segundo orden con retardo de actuador, lo que permite mostrar de verdad todos los regímenes: sobreamortiguado lento, críticamente amortiguado rápido, subamortiguado, muy oscilatorio y, con ganancia muy elevada, oscilación creciente sin parar.

Todo lo que se ve ocurre en el modelo interno: la respuesta se integra numéricamente, los polos se calculan de la función de transferencia actual y los márgenes salen de la respuesta en frecuencia de $L(j\omega)$.

## 2. Objetivos

- **Comprender** qué es una función de transferencia y cómo se expresa, por ejemplo $1/(a s^2+b s+c)$.
- **Distinguir** sistemas de lazo abierto y de lazo cerrado, y qué cambia en la fórmula al cerrar el lazo.
- **Experimentar** con controladores P, PI, PD y PID variando $K_p$, $K_i$ y $K_d$ en vivo.
- **Reconocer** los regímenes de amortiguamiento en la respuesta al escalón.
- **Relacionar** el lugar de las raíces con la estabilidad: polos en el semiplano derecho, sistema inestable.
- **Leer** Bode y Nyquist con margen de ganancia y margen de fase.
- **Servir** como material de clase, demostración y autoestudio en cursos de control y robótica.

## 3. Fundamento teórico

### 3.1 La planta y su función de transferencia

La planta es de segundo orden con retardo de actuador de primer orden:

$$G(s)=\frac{K\,\omega_n^2}{s^2+2\zeta\omega_n s+\omega_n^2}\cdot\frac{1}{\tau_a s+1}
=\frac{K}{a s^2+b s+c}\cdot\frac{1}{\tau_a s+1},\quad a=\frac{1}{\omega_n^2},\ b=\frac{2\zeta}{\omega_n},\ c=1$$

donde $K$ es la ganancia, $\zeta$ el factor de amortiguamiento, $\omega_n$ la frecuencia natural y $\tau_a$ la constante del actuador. El retardo del actuador es el tercer polo que hace posible la inestabilidad real con ganancia alta: una planta de segundo orden con control P solo nunca se inestabiliza.

### 3.2 Lazo abierto y lazo cerrado

- **Lazo abierto:** $\dfrac{Y(s)}{R(s)}=L(s)$. Nadie mide la salida; una perturbación mueve el resultado y nadie lo corrige.
- **Lazo cerrado:** $\dfrac{Y(s)}{R(s)}=\dfrac{L(s)}{1+L(s)}$. El denominador $1+L(s)$ decide la estabilidad: sus raíces son los polos de lazo cerrado.

Es la retroalimentación negativa de Harold Black (1927): medir, comparar, corregir.

### 3.3 Controladores

$$C_P(s)=K_p,\qquad C_{PI}(s)=K_p+\frac{K_i}{s},\qquad C_{PD}(s)=K_p+K_d s,\qquad C_{PID}(s)=K_p+\frac{K_i}{s}+K_d s$$

con derivada filtrada en la simulación para no amplificar el ruido.

### 3.4 Lugar de las raíces y análisis en frecuencia

El lugar de las raíces muestra cómo migran los polos de lazo cerrado al crecer un multiplicador de ganancia $\mu$; el cruce al semiplano derecho marca el $\mu$ crítico. Bode y Nyquist analizan $L(j\omega)$: margen de ganancia, margen de fase y el punto crítico $-1$. Regla práctica: margen de fase mayor de 30–45° y margen de ganancia mayor de 6 dB.

## 4. Características de la aplicación

- **Diagrama a bloques en la ventana principal**, con lazo cerrado por defecto y retroalimentación ortogonal fiel: sensor bajo la planta y retorno por abajo al sumador con signo −, sin cruces ni encimes.
- **Menú ☰ de bloques** siempre accesible; el diagrama se desplaza con el scroll normal para ver todas las gráficas.
- **Biblioteca de 34 bloques estilo Simulink/Dorf** en 6 categorías: Fuentes, Continuo, Matemáticas, Discontinuidades, Discreto y Sensor/sumideros. Se arrastran o se tocan para agregarlos, se desactivan o se quitan, y afectan la simulación de verdad.
- **Editor emergente por bloque:** un **clic sin arrastrar** sobre cualquier bloque abre una ventana con sus valores (slider + número sincronizados) y los aplica en vivo. Desde ahí se cambia el controlador **P ↔ PI ↔ PD ↔ PID** ajustando $K_p$, $K_i$, $K_d$ y el filtro de la derivada; se cambia la entrada **Step/Ramp/Sine/Pulse/Constant/Clock** con su amplitud y demás valores; y se editan planta, sensor $H$, perturbación, ruido, Gain, Transfer Fcn, Zero-Pole, Lead, retardo, saturación, zona muerta, relé, limitadores y periodos discretos. Arrastrar sigue moviendo el bloque y no abre el editor.
- **Sliders en vivo:** planta $K$, $\zeta$, $\omega_n$, $\tau_a$; controlador $K_p$, $K_i$, $K_d$. Cada cambio redibuja la respuesta con animación de trazado.
- **Presets de régimen:** sobreamortiguado lento, crítico rápido, subamortiguado, muy oscilatorio, PID bien ajustado y «K muy elevada ⚠».
- **Función de transferencia simbólica y numérica en vivo:** $G(s)$ canónica, $C(s)$, lazo abierto $L(s)$ y lazo cerrado $Y(s)/R(s)$ con coeficientes sustituidos. Con elementos no lineales o discretos avisa que la fórmula mostrada es la parte lineal.
- **Respuesta temporal (Scope):** $r(t)$ contra $y(t)$, banda ±2 % y métricas: sobrepaso, tiempo de subida 10–90 %, establecimiento ±2 % y error en estado estable.
- **Lugar de las raíces con zoom**, desplazamiento y restablecimiento de vista; semiplano derecho sombreado, polos ✕, ceros ○ y polos actuales ●.
- **Bode** de magnitud y fase, **Nyquist** con círculo unidad y punto crítico $-1$, y tarjetas de márgenes con diagnóstico.
- **Descarga CSV** de $t$, $r(t)$, $y(t)$ desde el bloque To Workspace.

## 5. Guía de uso

### 5.1 Abrir y observar

Al abrir, el lazo cerrado ya está armado y la respuesta dibujada. Mueve $K_p$ y observa cómo cambian a la vez la curva, la función de transferencia, las raíces y los márgenes.

### 5.2 Agregar y quitar bloques

Abre el **☰ Menú de bloques**, elige una categoría y arrastra el elemento al diagrama (o tócalo). Cada bloque se conecta solo en su lugar. Para abrir el lazo, quita o desactiva el **Sumador Σ** o el **Sensor H(s)**; para cerrarlo, vuelve a agregarlos. «Restablecer lazo cerrado» regresa al diagrama inicial.

### 5.3 Editar un bloque con clic

Haz **clic en el bloque sin arrastrarlo** (o selecciónalo con Tab y pulsa Enter): se abre su editor emergente. Mueve el slider o escribe el número y el cambio se aplica al instante a la función de transferencia, la respuesta, las raíces, Bode y Nyquist. En el controlador puedes cambiar el tipo (P, PI, PD o PID) y ajustar solo las ganancias que usa ese tipo; en la Referencia puedes cambiar la entrada y sus valores. Desde el mismo editor puedes desactivar, activar o quitar el bloque. Se cierra con «Listo», con ×, con Esc o tocando fuera.

### 5.4 Recorrer los regímenes

Usa los presets en orden: sobreamortiguado → crítico → subamortiguado → muy oscilatorio → K muy elevada. En el último, los polos cruzan al semiplano derecho y la oscilación crece sin parar: es el zigzag del robot que se sale de la línea.

### 5.5 Leer las gráficas

- **Respuesta:** ¿sobrepasa?, ¿cuánto tarda en establecerse?, ¿queda error?
- **Raíces:** ¿los polos actuales ● están a la izquierda del eje imaginario? Haz zoom con rueda, pellizco o botones −/+.
- **Bode/Nyquist:** ¿cuánto margen queda antes del punto crítico $-1$?

### 5.6 Guardar resultados

Agrega el bloque **To Workspace** y descarga el CSV con $t$, $r(t)$ e $y(t)$ para analizarlo en hoja de cálculo.

## 6. Arquitectura del proyecto

### 6.1 Estructura modular

Sin dependencias ni red; se abre directo en el navegador (`file://`) o servido localmente.

```text
funcion-de-transferencia/
├── Simulador_Funcion_Transferencia.html   ← estructura y paneles
├── README.md
├── LICENSE                                ← GPL-3.0
├── css/
│   └── estilos.css                        ← todos los estilos
└── js/                                    ← cargar en orden numérico
    ├── 01-parametros-y-formulas.js        ← parámetros P/Q, sliders, polinomios, FT en vivo
    ├── 02-bloques-y-menu.js               ← presets, bloques, cables, menú ☰, editor emergente
    ├── 03-simulacion.js                   ← RK4 y métricas
    ├── 04-grafica-temporal.js             ← respuesta al escalón
    ├── 05-raices-bode-nyquist.js          ← lugar de las raíces, Bode, Nyquist
    └── 06-arranque.js                     ← inicialización
```

Los módulos JS comparten ámbito global y se cargan en orden numérico con `<script src>` clásicos (no módulos ES), para que el proyecto siga abriendo con doble clic sin servidor. Para mantener: edita el módulo de la parte que tocas; no renumeres sin actualizar el orden en el HTML.

### 6.2 Modelo y cálculo

- Integración **RK4** con paso de 1 ms durante 12 s; derivada filtrada.
- Polinomios de $L(s)$ y de lazo cerrado construidos desde los bloques activos; raíces por **Durand–Kerner**.
- Respuesta en frecuencia evaluando $L(j\omega)$ en barrido logarítmico; márgenes por búsqueda de cruces.
- Bloques no lineales (saturación, zona muerta, relevador, limitador de velocidad) y discretos ($z^{-1}$, ZOH) actúan en la simulación temporal; la fórmula mostrada es la parte lineal, y así se avisa.

### 6.3 Flujo de datos

Bloques y sliders → parámetros del modelo → función de transferencia → respuesta temporal, raíces, Bode y Nyquist. Un solo estado; cada cambio recalcula todo.

## 7. Interfaz y salidas visuales

- Barra superior fija con ☰ Menú de bloques y estado del lazo.
- Diagrama a bloques a todo el ancho, bloques arrastrables con ajuste a rejilla (snap) desactivable.
- Paneles en orden: función de transferencia, controles y presets, respuesta temporal, lugar de las raíces, Bode y Nyquist.
- Diseño responsive: en teléfono el menú sube como hoja inferior y los bloques se reacomodan sin encimarse.

## 8. Instalación y ejecución

No requiere instalación. Puedes usarlo directamente en línea en <https://jcteacher-lab.github.io/transferfunction/>.

Para ejecutarlo localmente, mantén juntas las carpetas `css/` y `js/` junto al HTML y ábrelo en el navegador:

```text
Simulador_Funcion_Transferencia.html
```

Opcionalmente, sírvelo localmente:

```bash
python -m http.server 8000
# Abre http://localhost:8000
```

Si ves una versión anterior tras actualizar el archivo, recarga con **Ctrl+F5**.

## 9. Compatibilidad

Navegadores modernos de escritorio y móvil (Chrome, Edge, Firefox, Safari). Sin conexión a internet: no carga fuentes, librerías ni imágenes externas.

## 10. Limitaciones conocidas

- La planta base es de segundo orden con retardo de actuador; no es un editor general de funciones de transferencia arbitrarias.
- Con retardo puro $e^{-0.25s}$ el lugar de las raíces dibuja la parte racional, y así se avisa.
- Con saturación, ruido, perturbación o bloques discretos no existe una sola función de transferencia lineal; la mostrada es la parte lineal.
- Un solo controlador a la vez: pegar PI reemplaza al PID anterior; desde el editor del controlador también se cambia el tipo en el mismo lugar.
- Los valores del editor tienen rangos didácticos acotados para evitar parámetros imposibles (por ejemplo, constantes de tiempo negativas).
- Los valores son de modelo calculado, no de un sistema físico medido.

## 11. Posibles extensiones

- Editor de planta general $G(s)=N(s)/D(s)$ con coeficientes libres.
- Respuesta a perturbación y sensibilidad $S(s)=1/(1+L(s))$ graficadas.
- Práctica de aula: sintonizar el PID de un seguidor de línea y comparar contra el robot real.
- Guardar y cargar diagramas en JSON.
- Versión en inglés para compartir.

## 12. Referencias

- Dorf, R. C. y Bishop, R. H. *Modern Control Systems*. Pearson.
- Ogata, K. *Modern Control Engineering*. Pearson.
- Black, H. S. (1934). *Stabilized Feed-Back Amplifiers*. Electrical Engineering, 53(1), 114–120.
- MathWorks. *Simulink Block Library* (referencia de nombres e iconos de bloques).
- MDN Web Docs. [Canvas API](https://developer.mozilla.org/es/docs/Web/API/Canvas_API).

## 13. Licencia

Este proyecto se distribuye bajo la **GNU General Public License v3.0 (GPL-3.0)**. Puedes usarlo, estudiarlo, modificarlo y redistribuirlo, siempre que las versiones derivadas se distribuyan bajo la misma licencia y se conserve el aviso de autoría. El texto completo de la licencia está en el archivo [`LICENSE`](LICENSE) y en <https://www.gnu.org/licenses/gpl-3.0.html>.

Este programa se distribuye con la esperanza de que sea útil, pero **sin ninguna garantía**; sin siquiera la garantía implícita de comerciabilidad o idoneidad para un propósito particular. Consulta la licencia para más detalles.

## 14. Créditos

Desarrollado con la asistencia de **Muse, agente de IA**, bajo la dirección y el criterio del autor.

## 15. Proyectos relacionados

Más proyectos del autor en GitHub: <https://github.com/jcteacher-lab>

- **Manual de Prácticas de Robótica con Arduino** — incluye el anexo «Función de transferencia» y la práctica 26B de lazo abierto contra lazo cerrado con la caja como obstáculo.
- [**Simulador Interactivo del Perceptrón Mark I**](https://github.com/jcteacher-lab/MarkI) — la otra cara de ajustar pesos: potenciómetros en 1958, gradiente hoy. [Pruébalo en línea](https://jcteacher-lab.github.io/MarkI/).
- [**Simulador del Sistema Solar**](https://github.com/jcteacher-lab/sistemasolar) — cuerpos con elementos orbitales reales y cinturón de asteroides. [Pruébalo en línea](https://jcteacher-lab.github.io/sistemasolar/).
- [**EduVideo**](https://github.com/jcteacher-lab/eduvideo) — herramienta didáctica de evaluación de videos educativos. [Pruébalo en línea](https://jcteacher-lab.github.io/eduvideo/).
- [**Simulador de Tiro Parabólico**](https://github.com/jcteacher-lab/tiroparabolico) — trayectoria animada ajustando velocidad y ángulo. [Pruébalo en línea](https://jcteacher-lab.github.io/tiroparabolico/).
