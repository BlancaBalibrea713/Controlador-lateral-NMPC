# Proyecto SCV: control lateral NMPC para un Formula Student Driverless

Proyecto individual de **Sistemas de Control de Vehículos** (Universidad de Málaga, curso 2026-2027).

El sistema sigue el esquema de la práctica 5. Todos los bloques son los del profesor salvo el **control lateral**, en el que el Pure Pursuit de la P4 se sustituye por un **controlador predictivo no lineal (NMPC)** con la misma interfaz.

```
sensores → estimadorEstado → controlLongitudinal → controlLateral → frenadoEmergencia → pasoDinamico
```

## Bloques del esquema

| Bloque | Archivo | Firma | Origen |
|---|---|---|---|
| Mediciones | `sensores.m` | `med = sensores(z, u, p, k)` | P5 (profesor) |
| Estimación del estado | `estimadorEstado.m` | `[est, mem] = estimadorEstado(med, u, p, mem, dt)` | P5 (profesor) |
| Control longitudinal | `controlLongitudinal.m` | `[Fx, mem] = controlLongitudinal(est, ref, p, mem)` | P3/P5 (profesor) |
| **Control lateral** | `controlLateral.m` | `[delta, mem] = controlLateral(est, path, p, mem)` | **NMPC propio** |
| Emergencia | `frenadoEmergencia.m` | `[stop, mem] = frenadoEmergencia(est, obst, p, mem)` | P5 (profesor) |
| Modelo | `pasoDinamico.m` | `z_next = pasoDinamico(z, u, p, dt)` | P2/P5 (profesor) |
| Parámetros | `parametros.m` | `p = parametros()` | P5 (profesor) |

Las subfunciones del NMPC están en `nmpc/`. `controlLateral` añade esa carpeta al path la primera vez que se llama, así que basta con tener en el path la carpeta principal.

## Requisitos

- MATLAB R2025a (versión con la que se ha probado).
- No hace falta ninguna toolbox: el problema de optimización se resuelve con un solver propio (`nmpc/qpIPM.m`).
- Solo la comparación de solvers (`comparacion_solvers/`) necesita Optimization Toolbox, porque compara con `quadprog`.

## Cómo se ejecuta

### Ver las pruebas

Abrir `simulacion/pruebas_SCV.mlx` y ejecutarlo. No hace falta preparar el path: el script localiza sus carpetas aunque MATLAB esté en otra carpeta, y también se puede ejecutar una sección suelta con *Run Section*.

Simula el sistema completo, con sensores ruidosos y el EKF de la P5, y repite cada prueba con el Pure Pursuit original de la P4 para comparar:

1. Aceleración (P1)
2. Skidpad (P2)
3. Autocross (P4)
4. Trackdrive: 10 vueltas a un circuito tipo FS
5. ADAS: seguimiento de un líder (P3)
6. ADAS: frenada de emergencia (P5)
7. Integración: quién decide la fuerza longitudinal
8. Efecto del estimador de estado (estado real frente a EKF)
9. Planta más realista de 4 ruedas (solo para comparar)

### Usar el controlador en otra simulación

1. Añadir la carpeta principal del proyecto al path: `addpath('ruta/Proyecto SCV')`.
2. En el bucle de la P5, `controlLateral` se llama igual que antes:

```matlab
mem_a = struct();                                      % antes del bucle
...
[Fx, mem_l] = controlLongitudinal(est, ref, p, mem_l);
mem_a.Fx_ext = Fx;                                     % opcional (ver abajo)
[delta, mem_a] = controlLateral(est, centro, p, mem_a);
```

`centro` es la lista de puntos `[x y]` de la línea central, como en la P4. El NMPC calcula también una fuerza longitudinal. Hay dos formas de usarlo:

| Modo | Qué se añade al bucle | Efecto |
|---|---|---|
| Solo dirección | `mem_a.Fx_ext = Fx;` antes de `controlLateral` | La fuerza la decide `controlLongitudinal`; el NMPC la tiene en cuenta y solo optimiza el volante |
| Completo | `Fx = mem_a.Fx;` después de `controlLateral` | El NMPC decide volante y fuerza |

Sin ninguna de las dos líneas también funciona, pero el NMPC planifica con una fuerza distinta de la aplicada (sección 7 de las pruebas).

## Cómo funciona el NMPC

Al recibir la pista por primera vez, el controlador construye una ruta suave a partir de los puntos `[x y]` y calcula sobre ella un **perfil de velocidad**: la velocidad máxima de cada curva, limitada después por lo que el coche puede acelerar y frenar (pasadas hacia delante y hacia atrás con la elipse de fricción). Se calcula una sola vez.

Después, cada 50 ms, el controlador:

1. Pasa el estado estimado a coordenadas de Frenet respecto a la línea central (s, n, μ).
2. Predice 1,5 s (30 pasos) con un modelo de bicicleta dinámica en coordenadas de Frenet y neumático suavizado (tangente hiperbólica).
3. Optimiza el volante y la fuerza con un SQP de Gauss-Newton (dos iteraciones, arranque en caliente) y un solver QP de punto interior propio.
4. Aplica el primer mando.

El coste penaliza el error lateral, el de orientación, el de velocidad respecto a un perfil limitado por la adherencia, la guiñada, la velocidad lateral, salirse del carril, la deriva excesiva del neumático delantero y los cambios bruscos de los mandos. Los límites del volante, de su velocidad de giro y de la fuerza son restricciones duras.

## Resultados

Simulación con la planta del profesor, sensores con ruido y el EKF de la P5. Pure Pursuit va a 10,87 m/s, la velocidad máxima que la P4 da para mantener el error lateral por debajo de 1 m.

| Prueba | Pure Pursuit (P4) | NMPC |
|---|---|---|
| Aceleración: tiempo a 75 m | 4,46 s | 4,46 s |
| Skidpad: segunda vuelta | 5,64 s | 5,62 s |
| Autocross P4: una vuelta | 20,0 s (el CG sale del carril) | **11,7 s** (el CG no sale) |
| Trackdrive: 10 vueltas | 432,1 s | **246,4 s** |
| ADAS seguimiento: error lateral máximo | 0,53 m | 0,76 m |
| Frenada de emergencia: distancia al obstáculo | 15,1 m | 15,2 m |

- En autocross y trackdrive el NMPC es alrededor de un **40 % más rápido**, con aproximadamente la mitad de error lateral máximo.
- En aceleración, skidpad y frenada de emergencia los resultados son prácticamente iguales: en recta o en un círculo constante Pure Pursuit ya funciona bien, y la frenada la deciden los bloques del profesor.
- En el seguimiento del líder (recta a baja velocidad) el NMPC tiene algo más de error lateral, sobre todo por el error de posición del estimador; los dos van dentro del carril.
- El tiempo de cálculo del NMPC es de unos **5,5 ms** de media (máximo del orden de 14 ms), por debajo del periodo de 50 ms.
- Con el estado real en lugar del estimado, el error lateral máximo del NMPC baja a 0,35 m (autocross) y 0,68 m (circuito FS): la principal limitación es el error del estimador (unos 0,3 m de media). En el trackdrive hay una salida breve del CG por este motivo.

## Estructura

```
Proyecto SCV/
  parametros.m              parámetros (P5)
  sensores.m                bloques del profesor (P5)
  estimadorEstado.m
  controlLongitudinal.m
  frenadoEmergencia.m
  pasoDinamico.m
  controlLateral.m          NMPC (punto de entrada)
  nmpc/                     subfunciones del NMPC
    nmpcResolver.m            SQP de Gauss-Newton
    nmpcDinamica.m            modelo de predicción en coordenadas de Frenet
    nmpcResiduos.m            función de coste
    nmpcRK4.m, nmpcSimular.m  integración del modelo
    qpIPM.m                   solver QP de punto interior
    crearRuta.m, rutaFrenet.m, interpRuta.m  pista y coordenadas de Frenet
    perfilVelocidad.m, fijarReferencia.m     referencia de velocidad
    completarParametros.m, parametrosNMPC.m  parámetros del NMPC
  planta/                   planta de 4 ruedas (solo para comparar, no para la competición)
    pasoDinamico7DOF.m        misma firma que pasoDinamico
    neumaticoPacejka.m        neumático de Pacejka con deslizamiento combinado
    cargasRuedas.m            transferencia de carga
    parametrosPlanta.m        datos propios de este modelo
  simulacion/
    pruebas_SCV.mlx         pruebas del sistema completo
    pruebas_SCV.m           el mismo script en texto plano
    simularCompeticion.m    bucle de la P5 con los seis bloques
    pistasSCV.m             pistas de las pruebas
    controlLateralPP.m      Pure Pursuit de la P4 (solo para comparar)
    liderVel.m              perfil del coche líder (P3)
  comparacion_solvers/      comparación de qpIPM con quadprog (independiente del proyecto)
    comparar_solvers.mlx    la comparación con sus resultados
    resolverQP.m            elige el solver (propio o quadprog)
    ...                     copias de los archivos del proyecto que necesita
```

## Parámetros

- **Vehículo:** el controlador usa siempre los parámetros del `p` que recibe (los del profesor). Si falta alguno de los que necesita el modelo de predicción, se para con un error que dice cuál.
- **Dónde se cambian:** los datos del coche en `parametros.m` (los usan a la vez la planta y el modelo de predicción del NMPC); los ajustes del controlador en `nmpc/parametrosNMPC.m`; los de la planta de 4 ruedas en `planta/parametrosPlanta.m`. Para probar otro ajuste del NMPC en una sola simulación sin tocar los archivos, se pasa un `p` modificado en `opc.pCtrl` de `simularCompeticion` (así se usa `f = 0,95` en el skidpad).
- **Controlador:** los ajustes propios del NMPC están en `nmpc/parametrosNMPC.m`. Son decisiones de diseño, no datos del vehículo: horizonte, pesos, agresividad del perfil de velocidad, velocidad máxima de giro que se permite pedir al volante (250°/s), ancho reservado para el coche al calcular el corredor (1,4 m) y ancho del carril si `p` no trae `p.ancho_pista` (3 m, como en la P4 y la P5).
- **Agresividad `f`:** fracción de la adherencia que usa el perfil de velocidad (1,10 por defecto). Se ajustó por simulación: se aumentó hasta que el coche empezaba a salirse y se tomó un valor algo menor, comprobado en dos pistas distintas. Puede superar 1 porque el perfil usa la adherencia del eje delantero (la menor de las dos) y es solo una referencia: el NMPC puede ir más despacio si su modelo predice que no hay agarre suficiente.

## Planta más realista (7DOF)

La competición se simula con la planta del curso (`pasoDinamico`, modelo bicicleta). Aparte, la carpeta `planta/` tiene un modelo de 4 ruedas con 7 grados de libertad (avance, deriva, guiñada y giro de cada rueda), con:

- neumático no lineal (fórmula mágica de Pacejka) con deslizamiento combinado: acelerar o frenar quita fuerza lateral;
- transferencia de carga longitudinal y lateral, con sensibilidad del neumático a la carga;
- tracción trasera, reparto de frenada y control de tracción/ABS ideales.

Usa los datos del vehículo de `p` (la rigidez de deriva de cada eje coincide con `Cad` y `Cat`). Los datos que la bicicleta no necesita (altura del CG, vías, radio e inercia de rueda, repartos, forma del neumático) son hipótesis propias con valores típicos de un FS eléctrico, en `planta/parametrosPlanta.m`, y se pueden cambiar con `p.planta`.

Sirve solo para ver cómo se comporta el controlador con un coche más realista: en `simularCompeticion` se elige con `opc.planta = @pasoDinamico7DOF` y la sección 9 del `.mlx` compara las dos plantas. El NMPC no se cambia: sigue prediciendo con su modelo bicicleta.

Resultado: con la planta 7DOF el agarre real es menor (aceleración lateral máxima de unos 11,7 m/s² frente a unos 14 m/s² de la bicicleta). Con su agresividad por defecto (`f = 1,10`) el NMPC planifica velocidades que este coche no puede seguir y se sale. Con `f = 0,70` vuelve a ir dentro del carril (autocross 13,7 s, circuito FS 31,2 s) y sigue siendo más rápido que Pure Pursuit (20,6 s y 45,1 s, saliéndose del carril). El controlador funciona si conoce el agarre real del coche.

## Comparación del solver propio con quadprog

En cada iteración el NMPC resuelve un problema cuadrático (QP) con el solver propio `qpIPM` (punto interior primal-dual con predictor-corrector de Mehrotra). La carpeta `comparacion_solvers/` lo compara con `quadprog` de Optimization Toolbox (algoritmo `interior-point-convex`). Se ejecuta abriendo `comparar_solvers.mlx`.

La carpeta es independiente del proyecto:

- **Por qué hay archivos repetidos:** contiene sus propias copias de los archivos que necesita (NMPC, bloques de la P5 y pistas) para poder cambiar de solver sin modificar el controlador del proyecto. Ningún archivo del proyecto se usa ni se modifica.
- **Qué copias son distintas:**
    - `nmpcResolver.m` llama a `resolverQP.m` en lugar de llamar directamente a `qpIPM`; `resolverQP.m` (nuevo) elige el solver;
    - `parametrosNMPC.m` añade el ajuste `solver` (`'propio'`, `'quadprog'` o `'ambos'`);
    - `pistasSCV.m` y `simularCompeticion.m` no tienen las líneas que añaden las carpetas del proyecto al path, para no usar nada de fuera.

    El resto de copias son idénticas a las del proyecto.
- **No se actualizan solas:** si se cambian los parámetros o el código del proyecto, la comparación sigue usando sus propias copias; habría que cambiarlas también dentro de esta carpeta.

| | qpIPM (propio) | quadprog |
|---|---|---|
| QP resueltos en una vuelta de autocross | 469 de 469 | 469 de 469 |
| Tiempo medio por QP | **0,67 ms** | 2,05 ms |
| Diferencia relativa entre soluciones | 1,6·10⁻⁵ de media | |
| Autocross P4: vuelta / cálculo medio del NMPC | 11,74 s / 5,8 ms | 11,75 s / 8,8 ms |
| Circuito FS: vuelta / cálculo medio del NMPC | 25,53 s / 5,8 ms | 25,56 s / 8,6 ms |

Los dos solvers dan la misma solución, porque el QP es convexo y su solución es única, y el coche conduce igual con los dos. El propio es unas 3 veces más rápido por QP, porque no tiene el coste fijo por llamada de un solver de propósito general. Por eso el NMPC usa el propio: mismo resultado, menos tiempo de cálculo y sin depender de ninguna toolbox.

## Bibliografía

Referencias de las técnicas utilizadas, agrupadas por la parte del proyecto en la que se aplican.

**Material del curso**
- Prácticas P1–P5 de Sistemas de Control de Vehículos (prof. David Rodríguez Martínez, Universidad de Málaga): planta, parámetros, bloques del esquema y Pure Pursuit de referencia.

**NMPC y horizonte deslizante**
- Rawlings, J. B., Mayne, D. Q., Diehl, M. *Model Predictive Control: Theory, Computation, and Design*, 2ª ed. Nob Hill Publishing, 2017.

**Resolución en tiempo real (pocas iteraciones por paso, arranque en caliente)**
- Diehl, M., Bock, H. G., Schlöder, J. P. "A real-time iteration scheme for nonlinear optimization in optimal feedback control". *SIAM Journal on Control and Optimization*, 43(5), 2005.

**SQP de Gauss-Newton y búsqueda en línea**
- Nocedal, J., Wright, S. J. *Numerical Optimization*, 2ª ed. Springer, 2006.

**Solver QP de punto interior (`nmpc/qpIPM.m`)**
- Mehrotra, S. "On the implementation of a primal-dual interior point method". *SIAM Journal on Optimization*, 2(4), 1992.
- Wright, S. J. *Primal-Dual Interior-Point Methods*. SIAM, 1997.

**Coordenadas de Frenet y MPC para carreras**
- Liniger, A., Domahidi, A., Morari, M. "Optimization-based autonomous racing of 1:43 scale RC cars". *Optimal Control Applications and Methods*, 36(5), 2015.
- Kloeser, D., Schoels, T., Sartor, T., Zanelli, A., Frison, G., Diehl, M. "NMPC for racing using a singularity-free path-parametric model with obstacle avoidance". IFAC World Congress, 2020.
- Werling, M., Ziegler, J., Kammel, S., Thrun, S. "Optimal trajectory generation for dynamic street scenarios in a Frenét frame". IEEE International Conference on Robotics and Automation (ICRA), 2010.

**Contexto Formula Student Driverless**
- Kabzan, J., et al. "AMZ Driverless: The full autonomous racing system". *Journal of Field Robotics*, 37(7), 2020.

**Perfil de velocidad (`nmpc/perfilVelocidad.m`)**
- Kapania, N. R., Subosits, J., Gerdes, J. C. "A sequential two-step algorithm for fast generation of vehicle racing trajectories". *Journal of Dynamic Systems, Measurement, and Control*, 138(9), 2016.

**Modelo bicicleta (modelo de predicción)**
- Rajamani, R. *Vehicle Dynamics and Control*, 2ª ed. Springer, 2012.

**Planta de 4 ruedas: neumático de Pacejka y transferencia de carga (`planta/`)**
- Pacejka, H. B. *Tire and Vehicle Dynamics*, 3ª ed. Butterworth-Heinemann, 2012.
- Bakker, E., Nyborg, L., Pacejka, H. B. "Tyre modelling for use in vehicle dynamics studies". SAE Technical Paper 870421, 1987.
- Milliken, W. F., Milliken, D. L. *Race Car Vehicle Dynamics*. SAE International, 1995.

**Pure Pursuit (comparación)**
- Coulter, R. C. "Implementation of the Pure Pursuit Path Tracking Algorithm". Technical Report CMU-RI-TR-92-01, Carnegie Mellon University, 1992.

**Decisiones de diseño propias** (no tomadas de una referencia concreta): el neumático con saturación suave (tanh) del modelo de predicción, los pesos del coste, la penalización a la deriva delantera por encima de 8°, el factor de agresividad `f` del perfil de velocidad y los valores de `planta/parametrosPlanta.m` (típicos de un FS eléctrico, no medidos).
