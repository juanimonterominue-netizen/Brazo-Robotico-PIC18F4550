# Brazo-Robótico-PIC-18F4550
Brazo robótico de 5 GDL (6 servos) con PIC18F4550

Prototipo funcional de manipulador robótico articulado de cinco grados de libertad (5 GDL) más pinza de sujeción, desarrollado como Proyecto Final Integrador para la asignatura **Técnicas Digitales II** — Ingeniería Electrónica, **UTN Facultad Regional La Rioja** (2026).

---

## Características Principales

- **Arquitectura Distribuida:** Control principal en **PIC18F4550** (48 MHz), gestión de interfaz gráfica local en **PIC16F887** (8 MHz) y pasarela inalámbrica BLE-a-UART en **ESP32-WROOM-32**.
- **Control Suave de 6 Servomotores:** Generación de señales PWM de 12 bits a 50 Hz mediante controlador **PCA9685** por bus I²C, con interpolación gradual no bloqueante (base de tiempo de 1 ms por Timer1) y límites angulares de protección mecánica (`lim_min` y `lim_max`).
- **3 Modos de Operación (seleccionables mediante encoder rotativo KY-040):**
  - **Manual:** Control local en tiempo real mediante dos joysticks analógicos (ADC de 10 bits con zona muerta), potenciómetro deslizante para la pinza y pulsadores físicos para la base.
  - **Secuencia (Teach & Repeat):** Grabación de hasta 100 poses en memoria EEPROM externa **AT24C256** (no volátil) y reproducción automática ante cortes de energía.
  - **Remoto:** Operación inalámbrica por **Bluetooth Low Energy (BLE)** desde app Android y por **USB CDC** desde estación de escritorio en PC.
- **Telemetría en Tiempo Real:** Visualización continua cada 125 ms de los ángulos articulares, modo activo, conteo de poses y estado de enlaces en pantalla **OLED 1.3" (SH1106)** y en gemelo digital cinemático 2D en PC.

---

## Demostración del Sistema

### 1. Manipulación y Ejecución de Movimientos
Accionamiento coordinado de las articulaciones y prensión mediante la pinza en prueba funcional:

![Brazo agarrando y trasladando un objeto](Videos/1.gif)


### 2. Sincronización en Tiempo Real con Interfaz de Escritorio (Processing)
Comunicación bidireccional por USB CDC: el gemelo digital cinemático 2D y el dashboard de telemetría reflejan instantáneamente el movimiento físico del brazo:

![Sincronización entre el brazo físico y la app de Processing](Videos/2.gif)



---

## Arquitectura del Hardware

| Subsistema | Componente / Tecnología | Función |
| :--- | :--- | :--- |
| **Control Principal** | PIC18F4550 (Cristal 20 MHz / PLL 48 MHz) | Adquisición ADC, máquina de estados, interpolación PWM, USB CDC y gestión I²C/UART. |
| **Interfaz Visual Local** | PIC16F887 (8 MHz) + OLED 1.3" SH1106 | Recepción de telemetría por UART (9600 bps) y renderizado I²C (400 kHz). |
| **Actuadores y Driver** | PCA9685 + Servos MG996R y MG90S | Control PWM independiente de las 6 articulaciones con fuente dedicada de 5 V / 5 A. |
| **Almacenamiento** | Memoria EEPROM AT24C256 (32 KB) | Persistencia no volátil de secuencias de movimiento vía I²C. |
| **App Móvil (BLE)** | ESP32-WROOM-32 + MIT App Inventor | Puente GATT (Nordic UART Service) hacia UART del PIC18F4550. |
| **App Escritorio (USB)** | Processing (Java) + `processing.serial` | Control articular, exportación/importación `.txt` y gemelo cinemático 2D. |
| **Alimentación Dual** | Regulador LM7805 (1 A) + Fuente 5 V (5 A) | Etapas independientes con masa común (GND) y capacitor de desacoplo de 2200 µF. |

---

## Protocolo de Comunicación (ASCII)

Tanto la interfaz inalámbrica BLE como el puerto serie virtual USB CDC comparten un protocolo unificado de tramas ASCII delimitadas por punto y coma (`;`) a **9600 baudios (8N1)**:

| Comando | Ejemplo | Función en el sistema |
| :--- | :--- | :--- |
| `<id>:<ángulo>;` | `2:120;` | Mueve la articulación (`1`: Base, `2`: Brazo, `3`: Antebrazo, `4`: Codo, `5`: Muñeca, `6`: Pinza) al ángulo indicado. |
| `A:<a1>,...,<a6>;` | `A:90,90,90,90,90,50;` | Envía de forma simultánea las seis posiciones objetivo en un único paquete. |
| `HOME;` | `HOME;` | Desplaza suavemente todas las articulaciones hacia la postura de referencia (`60°, 100°, 120°, 110°, 45°, 60°`). |
| `SAVE;` | `SAVE;` | Almacena la posición angular actual de los seis servomotores en la memoria EEPROM. |
| `RUN;` | `RUN;` | Inicia o reanuda la reproducción automática de la secuencia guardada. |
| `PAUSE;` | `PAUSE;` | Detiene temporalmente la reproducción conservando el paso actual. |
| `STOP;` | `STOP;` | Interrumpe de inmediato cualquier movimiento en curso y cancela la secuencia. |
| `RESET;` | `RESET;` | Borra el registro de posiciones almacenadas en la memoria EEPROM externa. |
| `ss<ms>;` | `ss30;` | Ajusta el retardo entre pasos de interpolación (en ms) para regular la velocidad del brazo. |

---

## Contenido del Repositorio

- **Documentación:**
  - Informe técnico completo del proyecto.
  - Presentación del proyecto final.
- **Firmware:**
  - Firmware del microcontrolador principal (CCS C Compiler).
  - Firmware de gestión de pantalla OLED (CCS C Compiler).
  - Firmware puente Bluetooth Low Energy (BLE) a UART.
- **Software de Control Remoto:**
  - Aplicación de escritorio con gemelo cinemático 2D y telemetría USB CDC (Processing).
  - Proyecto de aplicación móvil Android con conectividad BLE (MIT App Inventor).
- **Simulación:**
  - Archivos de simulación del circuito electrónico en Proteus 8.
- **Videos:**
  - Demostración de agarre y traslado de objetos.
  - Demostración de sincronización en tiempo real entre el brazo físico y la app en Processing.

---

## Autores y Cátedra

- **Alumnos:** Acevedo Loyola, Matías Daniel · Montero Minué, Juan Ignacio · Reinoso, Nery Jair
- **Docentes:** Ing. Bustos, Gustavo Rafael (Titular) · Dr. Ing. Vacca Sisterna, Carlos A. (JTP)
- **Institución:** Universidad Tecnológica Nacional — Facultad Regional La Rioja (UTN FRLR)

### Mi participación

**Juan Montero:**
- Aplicación móvil Android (MIT App Inventor) para controlar el brazo por Bluetooth: joysticks virtuales, control de la pinza y telemetría.
- Aplicación de escritorio en Processing: comunicación USB CDC, gemelo cinemático 2D y panel de telemetría.
- Conexionado de algunas partes del hardware.
