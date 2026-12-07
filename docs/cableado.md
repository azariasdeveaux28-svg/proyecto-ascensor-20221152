# Cableado

## Motor con modulo de 2 reles
| FPGA | Modulo de reles |
|---|---|
| motor_in1 | IN1 (rele de subir) |
| motor_in2 | IN2 (rele de bajar) |
| motor_en | sin conectar |
| GND | GND |

El VCC del modulo (5 V) alimenta las bobinas. El GND del FPGA va unido al GND
del modulo.

Potencia (configuracion en H):
- Fuente + a los contactos NO de los dos reles.
- Fuente - a los contactos NC de los dos reles.
- COM del rele 1 y COM del rele 2 a los dos cables del motor.

Resultado: ambos apagados = parado; solo el rele 1 = sube; solo el rele 2 = baja.
Si el motor gira al reves, intercambiar los dos cables del motor.

Recomendaciones: fusible en serie con el + de la fuente del motor, condensador
de 100 nF entre los cables del motor, y un interruptor de emergencia en serie
con el + de la fuente. Probar primero con el motor desconectado, escuchando los
reles.

## Botones (piso 1, 2, 3, paro y reset)
Un lado del pulsador al pin del FPGA y el otro a GND. El pin usa pull-up
(se declara en el archivo de pines), asi que lee 1 en reposo y 0 al pulsar.

## Finales de carrera (uno por piso)
Activos en alto: el sensor entrega 3.3 V al pin cuando se activa, y el pin usa
pull-down. Si fueran activos en bajo, usar `FC_ACTIVE_LOW = 1` y pull-up.
Nunca llevar 5 V a un pin del FPGA.

## Display y LEDs
Display de 7 segmentos con una resistencia en serie por segmento. Segmentos
a..g en el orden {a,b,c,d,e,f,g}. Para anodo comun usar `SEG_ACTIVE_LOW = 1`.
Cada LED con su resistencia en serie.

## Pendiente de verificar
Que los reles se activen con nivel alto. Si el modulo es activo en bajo
(el rele hace clic al llevar IN a GND), hay que invertir las salidas del motor.
