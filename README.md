# Sistema de confort térmico y control de acceso (Arduino Mega 2560)

Proyecto final de **Arquitectura Computacional** – Universidad del Cauca.

## Qué hace
1. **Acceso en dos pasos**: primero tarjeta RFID (3 usuarios) y después clave numérica individual por teclado. Usuarios, UID, claves y perfiles se guardan en **EEPROM**.
2. **3 intentos fallidos** → estado `BLOQUEADO` (LED rojo parpadeando + sonido + espera de 15 s).
3. **Monitoreo ambiental** (DHT11 + fotorresistencia) y cálculo del **PMV** (modelo de Fanger, ISO 7730).
4. Según el **perfil** del usuario se activan los actuadores: ventilador (relé) 7 s si PMV alto; si PMV bajo se muestra el aviso con LED azul 4 s.
5. **Alarma** (5 s) si T > 40 °C, luz < 10 o puerta abierta > 10 s (sensor de efecto Hall).
6. Todo sin `delay()`: tareas con **AsyncTaskLib** y estados con **StateMachineLib** (Luis Llamas). Tiempo con `millis()`.

## Librerías
StateMachineLib, AsyncTaskLib (luisllamasbinaburo), LiquidCrystal, Keypad, MFRC522, DHT sensor library, EEPROM, SPI.

## Pines (Arduino Mega)
| Elemento | Pin | Elemento | Pin |
|---|---|---|---|
| LED R / G / B | 25 / 23 / 24 | LCD RS,EN,D4-D7 | 12,11,5,4,3,2 |
| DHT11 | 22 | Teclado filas | 28,30,32,34 |
| Fotorresistencia | A0 | Teclado columnas | 36,38,40,42 |
| Buzzer | 7 | RFID SS / RST | 53 / 33 |
| Ventilador (relé) | 8 | Sensor Hall (LOW = puerta cerrada) | 26 |
| | | SPI RFID | 50,51,52 |

## Usuarios por defecto
| Perfil | Preferencia | Clave inicial |
|---|---|---|
| Administrador | Confort estándar (ventilador PMV>1.0, aviso PMV<-1.0) | 2269 |
| Operario | Prefiere fresco (PMV>0.5 / aviso PMV<-1.5) | 1234 |
| Gerente | Prefiere cálido (PMV>1.5 / aviso PMV<-0.5) | 4321 |

El UID del tercer usuario (`DE AD BE EF`) es un marcador: abra el monitor serie, pase su tarjeta, copie el UID en `USUARIOS_INICIALES` y cambie `EEPROM_MAGIC` para volver a grabar la EEPROM.

## Documentación (Doxygen)
```
doxygen Doxyfile      # genera docs/html/index.html
```
