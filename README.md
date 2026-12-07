# Ascensor de 3 pisos

Proyecto final de Sistemas Digitales con FPGA. Controlador de un ascensor de
3 pisos en Verilog para la Tang Primer 25K (reloj de 50 MHz).

## Funciones
- Control de un motor DC mediante un puente H o un modulo de 2 reles, con
  proteccion (IN1 e IN2 nunca activos a la vez) y tiempo muerto al invertir el giro.
- 3 finales de carrera, uno por piso. El piso se lee de los sensores al encender.
- Botones de piso con cola de peticiones: se guardan aunque la cabina se mueva
  y se detiene en los pisos intermedios que tengan peticion.
- Boton de paro (alterna): apaga el motor, congela el estado y sigue guardando
  peticiones. Al soltarlo continua donde estaba.
- Boton de reset: reinicia el sistema y borra las peticiones.
- Homing: si al arrancar la cabina esta entre pisos, baja hasta encontrar un sensor.
- Fallo por timeout de un tramo, homing sin encontrar piso, o dos sensores a la
  vez. Motor apagado y solo se sale con reset.
- Display de 7 segmentos (1, 2, 3, "-" si no conoce el piso, "E" en fallo),
  3 LEDs de piso, LED de paro (parpadeo lento) y LED de fallo (parpadeo rapido).

## Estructura
- `src/debounce.v`       filtro de rebotes con sincronizador y pulso de flanco
- `src/puente_h.v`       proteccion del puente H y tiempo muerto
- `src/ascensor_top.v`   modulo top: FSM, cola de peticiones, display y LEDs
- `tb/`                  un testbench por modulo
- `docs/cableado.md`     conexiones del motor, botones y sensores
- `constraints/`         asignacion de pines

## Estados de la FSM
INIT (espera a los sensores) -> HOMING (si esta entre pisos) -> IDLE -> SUBE / BAJA
-> PARADA (espera en el piso) -> IDLE. FALLO se alcanza desde cualquier estado.

## Parametros del top (`ascensor_top`)
- `CLK_HZ` (50 000 000), `DEBOUNCE_MS` (10), `FC_DEBOUNCE_MS` (5)
- `DWELL_MS` (1000): espera al llegar a un piso
- `DEAD_MS` (50): tiempo muerto del puente H
- `MOVE_TIMEOUT_MS` (10000): maximo por tramo antes de FALLO
- `FC_ACTIVE_LOW` (0): 1 si los finales de carrera son activos en bajo
- `SEG_ACTIVE_LOW` (0): 1 si el display es de anodo comun

## Polaridades supuestas
Botones activos en bajo (pulsador a GND con pull-up), finales de carrera activos
en alto, display de catodo comun.

## Simulacion
Requiere `iverilog` y `gtkwave`.

    make sim      # corre los tres testbenches
    make wave     # abre las formas de onda del ascensor

Los testbenches usan un reloj lento (`CLK_HZ=10000`) y un modelo simple de la
cabina para comprobar subir y bajar, cola de peticiones, paro, fallos, homing,
display y que el puente H nunca active ambas salidas.

## Creditos
Desarrollado como proyecto de la asignatura, con asistencia de Claude (Anthropic)
para la escritura y revision del codigo.# Ascensor de 3 pisos
Proyecto final de Sistemas Digitales con FPGA.
