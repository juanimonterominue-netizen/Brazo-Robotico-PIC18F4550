/* ==============================================================================
 * PROYECTO: BRAZO ROBOTICO ARTICULADO DE 5 GRADOS DE LIBERTAD
 * CONTROLADOR: PIC18F4550 @ 48 MHz
 * COMPILADOR: CCS PIC C Compiler
 * ARCHIVO: pic4550_mejorado.c
 * VERSION: Desarrollo y optimizacion
 *
 * DESCRIPCION GENERAL:
 * ------------------------------------------------------------------------------
 * Firmware principal para el control de un brazo robotico de 5 GDL,
 * compuesto por seis servomotores:
 *
 *  1. Base
 *  2. Brazo
 *  3. Antebrazo
 *  4. Codo
 *  5. Muneca
 *  6. Pinza
 *
 * El sistema utiliza un PIC18F4550 como controlador principal,
 * un PCA9685 para generar las senales PWM y una EEPROM externa
 * 24LC256 para almacenar las posiciones del brazo.
 *
 * MODOS DE OPERACION:
 * ------------------------------------------------------------------------------
 *  MODO_MANUAL:
 *     Control mediante joysticks, potenciometro y botones.
 *
 *  MODO_REMOTO:
 *     Control mediante comandos recibidos por USB CDC o Bluetooth UART.
 *
 *  MODO_SECUENCIA:
 *     Manipulacion manual, almacenamiento de poses y reproduccion de secuencias.
 *
 * COMUNICACIONES:
 * ------------------------------------------------------------------------------
 *  USB CDC:
 *     Comunicacion bidireccional con la aplicacion de PC.
 *
 *  UART:
 *     Recepcion de comandos Bluetooth y transmision de telemetria
 *     hacia el PIC16F887 con pantalla OLED.
 *     PIC4550 TX --> ENVIA PIC16887 PANTALLA 
 *     PIC4550 RX <-- MODULO HC-06
 *
 * CONTROL DE MOVIMIENTO:
 * ------------------------------------------------------------------------------
 *  El movimiento de los servos se realiza mediante un sistema no bloqueante,
 *  con interpolacion gradual entre posiciones actuales y objetivos.
 *
 * ==============================================================================
 */

#include <18F4550.h>
#device ADC=10

// Fuses de configuracion para cristal de 20 MHz con multiplicador PLL para USB Full Speed (48 MHz)
#fuses HSPLL, NOWDT, NOPROTECT, NOLVP, PUT, BROWNOUT, VREGEN, CPUDIV1, PLL5, USBDIV
#use delay(clock=48000000)
#use fast_io(B)
#use fast_io(C)
#use fast_io(D)

#include <usb_cdc.h>

// Bus I2C Hardware (MSSP Mestro): SDA = RB0 , SCL = RB1 - 100 kHz
#use i2c(MASTER, SDA=PIN_B0, SCL=PIN_B1, FAST=100000, STREAM=I2C_BUS)

// Bus UART Hardware (EUSART): TX = RC6 , RX = RC7 - 9600 baudios (Hacia PIC16F887 y HC-06)
#use rs232(baud=9600, bits=8, parity=N, xmit=PIN_C6, rcv=PIN_C7, stream=UART_BT, ERRORS)

// ==============================================================================
// PINES DE LA CONSOLA FISICA DEL CONTROL Y PERIFERICOS
// ==============================================================================

// Entradas Digitales de Botones en PORTD (con Pull-Up Externa)
#define BTN_BASE_IZQ        PIN_D0  // Pin 19: Giro manual de Base a la Izquierda -> Servo 1
#define BTN_BASE_DER        PIN_D1  // Pin 20: Giro manual de Base a la Derecha -> Servo 1
#define BTN_JST1_HOME       PIN_D3  // HOME: mantener 2 segundos (Modo Manual y Modo Secuencia)
#define BTN_JST2_PLAY_PAUSE PIN_D4  // Iniciar / Parar reproduccion (Modo Secuencia)

#define PIN_BT_STATE        PIN_C0  // Pin 15: Entrada digital de estado de conexion BT del HC-06

// Modulo Encoder Rotativo KY-040 en PORTB (Seleccion de Modo)
#define ENCODER_CLK         PIN_B2  // Seleccion de modo
#define ENCODER_SW          PIN_B3  // Guardar pose / Borrar registro (ModO Secuencia)
#define ENCODER_DT          PIN_B4  // Direccion del encoder

// =============================================================================
// CANALES ANALOGICOS ADC (10 BITS) - JOYSTICKS Y PINZA
// =============================================================================

#define ADC_CH_BRAZO        0       // AN0 (Pin 2): Joystick 1 X -> Servo 2
#define ADC_CH_ANTEBRAZO    1       // AN1 (Pin 3): Joystick 1 Y -> Servo 3
#define ADC_CH_CODO         2       // AN2 (Pin 4): Joystick 2 X -> Servo 4
#define ADC_CH_MUNECA       3       // AN3 (Pin 5): Joystick 2 Y -> Servo 5
#define ADC_CH_PINZA        4       // AN4 (Pin 7): Potenciometro deslizable -> Servo 6

// =============================================================================
// CONSTANTES DE HARDWARE Y ALMACENAMIENTO
// =============================================================================

// Direcciones I2C de los esclavos
#define PCA9685_ADDR        0x80    // Controlador PWM PCA9685
#define EEPROM_ADDR         0xA0    // Memoria EEPROM externa 24LC256
#define EEPROM_MAGIC_BYTE   0xA5    // Firma para validar inicializacion de EEPROM

// Registros principales del PCA9685.
#define PCA9685_MODE1       0x00
#define PCA9685_MODE2       0x01
#define PCA9685_PRESCALE    0xFE
#define LED0_ON_L           0x06    // Registro inicial de los canales PWM

// Rango de pulsos PWM utilizado para controlar los servomotores
// Aproximadamente 102 ticks = 0,5 ms
#define PCA9685_MIN_TICKS   102

// Configuracion general del brazo
#define NUM_SERVOS          6       // Cantidad total de servomotores.
#define MAX_POSES           100     // Maximo de posiciones almacenables.

// Correspondencia de indices del arreglo angulos_actuales[]:
// 0: Base | 1: Brazo  | 2: Antebrazo
// 3: Codo | 4: Muneca | 5: Pinza

// Zona muerta de los Joysticks
#define JST_CENTRO_MIN 470
#define JST_CENTRO_MAX 550

// =============================================================================
// MODOS DE OPERACION
// =============================================================================

#define MODO_MANUAL         1       // Control local mediante joysticks y botones.
#define MODO_REMOTO         2       // Control mediante USB CDC o Bluetooth UART.
#define MODO_SECUENCIA      3       // Grabacion y reproduccion de poses.

// =============================================================================
// LIMITES MECANICOS DE LOS SERVOMOTORES
// =============================================================================

// Limite minimo permitido para cada servo
const signed int16 SERVO_MIN_LIMIT[NUM_SERVOS] = {
   20, 50, 20, 60, 40, 20
};

// Limite maximo permitido para cada servo
const signed int16 SERVO_MAX_LIMIT[NUM_SERVOS] = {
   100, 100, 150, 130, 140, 70
};

// =============================================================================
// VARIABLES GLOBALES DE ESTADO
// =============================================================================

// -----------------------------------------------------------------------------
// Estado del brazo y configuracion de funcionamiento
// Estas variables se utilizan desde el programa principal
// -----------------------------------------------------------------------------

signed int16 angulos_actuales[NUM_SERVOS] = {60, 100, 120, 110, 45, 60};
signed int16 angulos_objetivo[NUM_SERVOS]  = {60, 100, 120, 110, 45, 60};

int8 modo_actual = MODO_MANUAL;
int16 cantidad_poses_guardadas = 0;
int8 secuencia_en_reproduccion = 0;
int16 intervalo_entre_pasos = 30;   // Intervalo entre pasos de movimiento (ms)

// Estado de reproduccion de secuencias
int16 indice_secuencia = 0;
int1 secuencia_en_espera = 0;
int32 inicio_espera_secuencia_ms = 0;
int1 secuencia_iniciada = 0;

// -----------------------------------------------------------------------------
// Recepcion de comandos USB CDC
// Buffer y banderas administrados desde el programa principal
// -----------------------------------------------------------------------------

char buffer_recepcion_usb[32];
int8 indice_recepcion_usb = 0;
int8    nuevo_comando_usb_listo = 0;

// Buffer auxiliar utilizado por el parser de comandos
char buffer_comando_procesar[32];

// Control de errores en la recepcion USB
int1 desbordamiento_usb = 0;

// -----------------------------------------------------------------------------
// Recepcion de comandos UART via Bluetooth
// Variables son compartidas entre la interrupcion UART y main
// -----------------------------------------------------------------------------

#define UART_QUEUE_SIZE 4

volatile char uart_command_queue[UART_QUEUE_SIZE][32];

volatile int8 uart_queue_head = 0;
volatile int8 uart_queue_tail = 0;
volatile int8 uart_queue_count = 0;

// Buffer temporal de recepcion de caracteres UART.
volatile char uart_rx_line[32];
volatile int8 uart_rx_index = 0;
volatile int1 uart_line_overflow = 0;

// -----------------------------------------------------------------------------
// Variables del motor de movimiento no bloqueante
// Administradas desde el programa principal
// -----------------------------------------------------------------------------

int1 movimiento_activo = 0;
int32 ultimo_paso_servo_ms = 0;

// -----------------------------------------------------------------------------
// Temporizacion de tareas periodicas del programa principal
// -----------------------------------------------------------------------------

int32 ultima_telemetria_ms = 0;
int32 ultima_lectura_joystick_ms = 0;

// -----------------------------------------------------------------------------
// Base de tiempo del sistema - Timer1.
// -----------------------------------------------------------------------------

volatile int32 milliseg_sistema = 0;

// ==============================================================================
// PROTOTIPOS DE FUNCIONES
// ==============================================================================

void pca9685_write_reg(int8 reg, int8 data); // Escribe un registro del PCA9685 por I2C
void pca9685_init(void); // Configura el PCA9685 y su frecuencia PWM
void pca9685_set_pwm(int8 channel, int16 on_tick, int16 off_tick); // Configura la senal PWM de un canal individual
signed int16 clamp_angle(signed int8 servo_idx, signed int16 angle); // Limita cada servo a sus angulos minimo y maximo
void set_servo_angle(signed int8 servo_num, signed int16 angle); // Version normal de la funcion anterior, sin forzar la actualizacion
void update_all_servos(void); // Envia las posiciones iniciales de los seis servos

void eeprom_write_byte(int16 address, int8 data); // Escribe un byte en la EEPROM externa
int8 eeprom_read_byte(int16 address); // Lee un byte de la EEPROM
void eeprom_clear_all_poses(void); // Reinicia el contador de poses almacenadas
void eeprom_init_pose_count(void); // Comprueba si la memoria esta inicializada y recupera la cantidad de poses
void eeprom_save_pose(int16 pose_index, signed int16 *angles); // Guarda los seis angulos de una posicion
void eeprom_load_pose(int16 pose_index, signed int16 *angles); // Recupera una posicion guardada

void joysticks_init(void); // Configura los canales ADC
void process_manual_joysticks(void); // Lee los joysticks, botones de base y potenciometro de pinza
void process_joystick_axis(int8 adc_channel, int8 servo_index);

void check_usb_input(void); // Recibe comandos desde USB CDC
void parse_serial_buffer(void); // Interpreta los comandos recibidos y ejecuta las acciones correspondientes
void process_incoming_commands(void); // Extrae los comandos de los buffers y los envia al parser
void send_telemetry_data_msg(int8 msg_code); // Envia posiciones, modo, memoria y estados de conexion
void send_telemetry_data(void); // Envia telemetria sin codigo de evento

void handle_extra_buttons(void); // Gestiona HOME y guardado mediante RD3
void run_teach_repeat_mode(void); // Gestiona el boton del encoder, el boton de reproduccion y la secuencia automatica

void request_servo_motion(signed int16 *target); // Recibe seis posiciones objetivo y las almacena
void service_servo_motion(int32 now_ms); // Mueve gradualmente los servos hacia sus objetivos

void cancel_sequence(void);
void request_home_position(void);

// ==============================================================================
// INTERRUPCION TIMER1 - BASE DE TIEMPO DEL SISTEMA (1 ms)
// ==============================================================================

#define TIMER1_PRELOAD  0xFA24

//Interrupcion que incrementa el reloj del sistema cada milisegundo
#INT_TIMER1
void timer1_isr(void) {

   // Recargar el temporizador.
   set_timer1(TIMER1_PRELOAD);

   // Actualizar reloj global del sistema.
   milliseg_sistema++;
}

// ==============================================================================
// LECTURA SEGURA DEL RELOJ DEL SISTEMA
// ==============================================================================

int32 get_milliseg_sistema(void) {

   int32 time_snapshot;

   // Evitar que Timer1 modifique el contador durante la lectura.
   disable_interrupts(INT_TIMER1);

   time_snapshot = milliseg_sistema;

   // Volver a habilitar Timer1.
   enable_interrupts(INT_TIMER1);

   return time_snapshot;
}

// ==============================================================================
// INTERRUPCION POR RECEPCION UART (BLUETOOTH HC-05 / ESP32)
// ==============================================================================

//Recibe caracteres Bluetooth mediante interrupcion UART y arma comandos completos
#INT_RDA
void uart_rx_isr(void) {

   char c;
   int8 i;
   int8 last_index;
   int1 is_motion_command;

   c = fgetc(UART_BT);

   // Detectar fin de comando
   if (c == ';') {

      if (uart_rx_index > 0 && !uart_line_overflow) {

         uart_rx_line[uart_rx_index] = '\0';

         // Identificar paquetes de movimiento A:
         is_motion_command =
            (uart_rx_index >= 2 &&
            uart_rx_line[0] == 'A' &&
            uart_rx_line[1] == ':');

         // Si hay comandos pendientes, revisar el ultimo
         if (uart_queue_count > 0) {

            if (uart_queue_head == 0)
               last_index = UART_QUEUE_SIZE - 1;
            else
               last_index = uart_queue_head - 1;

            // Reemplazar solamente si el ultimo tambien es A:
            if (is_motion_command &&
                uart_command_queue[last_index][0] == 'A' &&
                uart_command_queue[last_index][1] == ':') {

               for (i = 0; i <= uart_rx_index; i++) {
                  uart_command_queue[last_index][i] =
                     uart_rx_line[i];
               }

            } else if (uart_queue_count < UART_QUEUE_SIZE) {

               // Agregar nuevo comando al final de la cola
               for (i = 0; i <= uart_rx_index; i++) {
                  uart_command_queue[uart_queue_head][i] =
                     uart_rx_line[i];
               }

               uart_queue_head++;

               if (uart_queue_head >= UART_QUEUE_SIZE)
                  uart_queue_head = 0;

               uart_queue_count++;

            }
         } else {

            // Cola vacia: agregar primer comando
            for (i = 0; i <= uart_rx_index; i++) {
               uart_command_queue[uart_queue_head][i] =
                  uart_rx_line[i];
            }

            uart_queue_head++;

            if (uart_queue_head >= UART_QUEUE_SIZE)
               uart_queue_head = 0;

            uart_queue_count++;
         }
      }

      // Preparar recepcion del siguiente comando
      uart_rx_index = 0;
      uart_line_overflow = 0;

   } else if (c == '\n' || c == '\r'){ 
      // Ignorar saltos de linea
   } else {
      if (!uart_line_overflow) {

         if (uart_rx_index < 31) {

            uart_rx_line[uart_rx_index++] = c;

         } else {

            // Linea demasiado larga: descartar hasta el delimitador.
            uart_line_overflow = 1;
            uart_rx_index = 0;

         }
   }
   }
}

void pca9685_write_reg(int8 reg, int8 data) {
   i2c_start(I2C_BUS);
   i2c_write(I2C_BUS, PCA9685_ADDR);
   i2c_write(I2C_BUS, reg);
   i2c_write(I2C_BUS, data);
   i2c_stop(I2C_BUS);
}

void pca9685_init(void) {
   pca9685_write_reg(PCA9685_MODE1, 0x10);    // Entrar en modo Sleep para configurar prescaler
   pca9685_write_reg(PCA9685_PRESCALE, 0x79); // Prescaler calculado para frecuencia de 50 Hz
   pca9685_write_reg(PCA9685_MODE1, 0x20);    // Modo auto-incremento habilitado
   delay_ms(5);
   pca9685_write_reg(PCA9685_MODE2, 0x04);    // Salida en configuracion Totem-Pole
}

signed int16 clamp_angle(signed int8 servo_idx, signed int16 angle) {
   if (servo_idx < 0 || servo_idx >= NUM_SERVOS) return 90;
   if (angle < SERVO_MIN_LIMIT[servo_idx]) return SERVO_MIN_LIMIT[servo_idx];
   if (angle > SERVO_MAX_LIMIT[servo_idx]) return SERVO_MAX_LIMIT[servo_idx];
   return angle;
}

void pca9685_set_pwm(int8 channel, int16 on_tick, int16 off_tick) {
   int8 reg_base;
   reg_base = LED0_ON_L + (channel * 4);
   i2c_start(I2C_BUS);
   i2c_write(I2C_BUS, PCA9685_ADDR);
   i2c_write(I2C_BUS, reg_base);
   i2c_write(I2C_BUS, (int8)(on_tick & 0xFF));
   i2c_write(I2C_BUS, (int8)((on_tick >> 8) & 0xFF));
   i2c_write(I2C_BUS, (int8)(off_tick & 0xFF));
   i2c_write(I2C_BUS, (int8)((off_tick >> 8) & 0xFF));
   i2c_stop(I2C_BUS);
}

void pca9685_update_servos_batch(void) {

   int8 i;
   int16 off_tick;

   // Iniciar una unica transaccion I2C
   i2c_start(I2C_BUS);

   i2c_write(I2C_BUS, PCA9685_ADDR);

   // Primer registro: LED0_ON_L
   i2c_write(I2C_BUS, LED0_ON_L);

   // Actualizar los seis canales consecutivamente
   for (i = 0; i < NUM_SERVOS; i++) {

      off_tick = PCA9685_MIN_TICKS +
                 (int16)(((int32)angulos_actuales[i] * 410) / 180);

      // ON_L
      i2c_write(I2C_BUS, 0);

      // ON_H
      i2c_write(I2C_BUS, 0);

      // OFF_L
      i2c_write(I2C_BUS, (int8)(off_tick & 0xFF));

      // OFF_H
      i2c_write(I2C_BUS, (int8)((off_tick >> 8) & 0xFF));
   }

   i2c_stop(I2C_BUS);
}

void set_servo_angle(signed int8 servo_num, signed int16 angle) {

   int16 off_tick;

   if (servo_num < 0 || servo_num >= NUM_SERVOS)
      return;

   angle = clamp_angle(servo_num, angle);

   // Evitar escrituras I2C innecesarias
   if (angle == angulos_actuales[servo_num])
      return;

   angulos_actuales[servo_num] = angle;

   off_tick = PCA9685_MIN_TICKS +
              (int16)(((int32)angle * 410) / 180);

   pca9685_set_pwm(servo_num, 0, off_tick);
}

void update_all_servos(void) {
   pca9685_update_servos_batch();
}

void eeprom_write_byte(int16 address, int8 data) {
   i2c_start(I2C_BUS);
   i2c_write(I2C_BUS, EEPROM_ADDR);
   i2c_write(I2C_BUS, (int8)((address >> 8) & 0xFF));
   i2c_write(I2C_BUS, (int8)(address & 0xFF));
   i2c_write(I2C_BUS, data);
   i2c_stop(I2C_BUS);
   delay_ms(5); // Tiempo de ciclo de escritura tWR de la EEPROM
}

int8 eeprom_read_byte(int16 address) {
   int8 data = 0;
   i2c_start(I2C_BUS);
   i2c_write(I2C_BUS, EEPROM_ADDR);
   i2c_write(I2C_BUS, (int8)((address >> 8) & 0xFF));
   i2c_write(I2C_BUS, (int8)(address & 0xFF));
   i2c_start(I2C_BUS);
   i2c_write(I2C_BUS, EEPROM_ADDR | 0x01);
   data = i2c_read(I2C_BUS, 0);
   i2c_stop(I2C_BUS);
   return data;
}

void eeprom_clear_all_poses(void) {

   eeprom_write_byte(0, EEPROM_MAGIC_BYTE);
   eeprom_write_byte(1, 0);
   eeprom_write_byte(2, 0);

   cantidad_poses_guardadas = 0;
}

void eeprom_init_pose_count(void) {
   int8 magic = eeprom_read_byte(0);
   if (magic != EEPROM_MAGIC_BYTE) {
      eeprom_clear_all_poses();
   } else {
      int8 low_b = eeprom_read_byte(1);
      int8 high_b = eeprom_read_byte(2);
      cantidad_poses_guardadas = (int16)low_b | ((int16)high_b << 8);
      if (cantidad_poses_guardadas > MAX_POSES) {
         eeprom_clear_all_poses();
      }
   }
}

void eeprom_save_pose(int16 pose_index, signed int16 *angles) {
   int16 base_addr;
   signed int8 s;

   if (pose_index >= MAX_POSES) return;

   base_addr = 10 + (pose_index * NUM_SERVOS);
   for (s = 0; s < NUM_SERVOS; s++) {
      eeprom_write_byte(base_addr + s, (int8)angles[s]);
   }

   if (pose_index == cantidad_poses_guardadas) {
      cantidad_poses_guardadas++;
      eeprom_write_byte(1, (int8)(cantidad_poses_guardadas & 0xFF));
      eeprom_write_byte(2, (int8)((cantidad_poses_guardadas >> 8) & 0xFF));
   }

   send_telemetry_data_msg(1); // Notificar a la OLED: POSICION GUARDADA
}

void eeprom_load_pose(int16 pose_index, signed int16 *angles) {
   int16 base_addr;
   signed int8 s;

   if (pose_index >= cantidad_poses_guardadas) return;

   base_addr = 10 + (pose_index * NUM_SERVOS);
   for (s = 0; s < NUM_SERVOS; s++) {
      angles[s] = (signed int16)eeprom_read_byte(base_addr + s);
      angles[s] = clamp_angle(s, angles[s]);
   }
}

void joysticks_init(void) {
   setup_adc_ports(AN0_TO_AN4);
   setup_adc(ADC_CLOCK_DIV_64);
}

void process_joystick_axis(int8 adc_channel, int8 servo_index) {

   int16 adc_val;
   int16 step;

   // Seleccionar y leer el canal ADC
   set_adc_channel(adc_channel);
   delay_us(20);
   adc_val = read_adc();

   /*
   // Movimiento hacia un extremo
   if (adc_val < JST_CENTER_MIN) {

      step = (JST_CENTER_MIN - adc_val) / 60 + 1;

      set_servo_angle(
         servo_index,
         angulos_actuales[servo_index] - step
      );

   }

   // Movimiento hacia el extremo opuesto
   else if (adc_val > JST_CENTER_MAX) {

      step = (adc_val - JST_CENTER_MAX) / 60 + 1;

      set_servo_angle(
         servo_index,
         angulos_actuales[servo_index] + step
      );
   }
   */

   // Movimiento hacia un extremo
   if (adc_val < JST_CENTRO_MIN) {

      step = 1;

      // Aumentar ligeramente la velocidad
      // cuando el joystick se aleja bastante del centro
      if ((JST_CENTRO_MIN - adc_val) > 250) {
         step = 2;
      }

      set_servo_angle(
         servo_index,
         angulos_actuales[servo_index] - step
      );
   }

   // Movimiento hacia el extremo opuesto
   else if (adc_val > JST_CENTRO_MAX) {

      step = 1;

      if ((adc_val - JST_CENTRO_MAX) > 250) {
         step = 2;
      }

      set_servo_angle(
         servo_index,
         angulos_actuales[servo_index] + step
      );
   }

}

void process_manual_joysticks(void) {

   int16 adc_val;
   signed int16 target_pinza;

   // =====================================================
   // 1. CONTROL DE BASE MEDIANTE BOTONES FISICOS
   // =====================================================

   if (!input(BTN_BASE_IZQ)) {

      set_servo_angle(0, angulos_actuales[0] - 2);

   } else if (!input(BTN_BASE_DER)) {

      set_servo_angle(0, angulos_actuales[0] + 2);
   }

   // =====================================================
   // 2. CONTROL DE BRAZO, ANTEBRAZO, CODO Y MUNECA
   // =====================================================

   process_joystick_axis(ADC_CH_BRAZO, 1);
   process_joystick_axis(ADC_CH_ANTEBRAZO, 2);
   process_joystick_axis(ADC_CH_CODO, 3);
   process_joystick_axis(ADC_CH_MUNECA, 4);

   // =====================================================
   // 3. CONTROL DE LA PINZA MEDIANTE POTENCIOMETRO
   // =====================================================

   set_adc_channel(ADC_CH_PINZA);
   delay_us(20);

   adc_val = read_adc();

   target_pinza = 10 + (signed int16)(((int32)adc_val * 110) / 1023);

   if (abs(target_pinza - angulos_actuales[5]) >= 2) {

      set_servo_angle(5, target_pinza);
   }
}

void check_usb_input(void) {

   char c;

   usb_task();

   if (usb_cdc_connected()) {

      while (!   nuevo_comando_usb_listo && usb_cdc_kbhit()) {

         c = usb_cdc_getc();

         // Fin de comando
         if (c == ';') {

            // Procesar solamente comandos completos y validos
            if (!desbordamiento_usb && indice_recepcion_usb > 0) {

               buffer_recepcion_usb[indice_recepcion_usb] = '\0';
                  nuevo_comando_usb_listo = 1;
            }

            indice_recepcion_usb = 0;
            desbordamiento_usb = 0;

         } else if (c == '\r' || c == '\n') {

            // Ignorar saltos de linea

         } else {

            // Almacenar caracteres solamente si no hubo desbordamiento
            if (!desbordamiento_usb) {

               if (indice_recepcion_usb < 31) {

                  buffer_recepcion_usb[indice_recepcion_usb++] = c;

               } else {

                  // Buffer lleno: descartar todo hasta recibir ';'
                  desbordamiento_usb = 1;
                  indice_recepcion_usb = 0;
               }
            }
         }
      }

   } else {

      // Si se desconecta USB, descartar cualquier comando incompleto
      if (!   nuevo_comando_usb_listo) {
         indice_recepcion_usb = 0;
         desbordamiento_usb = 0;
      }
   }
}

void parse_serial_buffer(void) {
   // Variables para interpretar el paquete de seis servos
   signed int16 batch_angles[NUM_SERVOS];
   int16 parsed_angle;
   int8 pos;
   int8 servo;
   int8 batch_digits;
   int1 valid_batch;

   signed int16 val = 0;
   int8 i = 0;
   int8 digit_count = 0;

   // --------------------------------------------------------------------------
   // 0. Comando conjunto de seis servos
   //    Formato: A:30,45,80,90,120,60;
   // --------------------------------------------------------------------------

   if (buffer_comando_procesar[0] == 'A') {

      // Verificar el prefijo
      if (buffer_comando_procesar[1] != ':') {
         printf("\r\n[ERROR: Formato de paquete incorrecto]\r\n");
         return;
      }

      pos = 2;
      valid_batch = 1;

      // Leer los seis angulos
      for (servo = 0; servo < NUM_SERVOS; servo++) {

         parsed_angle = 0;
         batch_digits = 0;

         // Leer los digitos del angulo actual
         while (pos < 31 &&
                buffer_comando_procesar[pos] >= '0' &&
                buffer_comando_procesar[pos] <= '9') {

            parsed_angle = (parsed_angle * 10) +
                           (buffer_comando_procesar[pos] - '0');

            batch_digits++;
            pos++;

            // Los angulos validos de entrada son de 0 a 180
            if (parsed_angle > 180) {
               valid_batch = 0;
               break;
            }
         }

         // Debe existir al menos un digito
         if (batch_digits == 0 || !valid_batch) {
            valid_batch = 0;
            break;
         }

         // Aplicar los limites mecanicos de cada servo
         batch_angles[servo] = clamp_angle(servo, parsed_angle);

         // Verificar separadores
         if (servo < (NUM_SERVOS - 1)) {

            if (buffer_comando_procesar[pos] != ',') {
               valid_batch = 0;
               break;
            }

            pos++;

         } else {

            // Despues del sexto angulo debe terminar el comando
            if (buffer_comando_procesar[pos] != '\0') {
               valid_batch = 0;
               break;
            }
         }
      }

      // Ejecutar solamente si el paquete completo es correcto
      if (valid_batch) {

         request_servo_motion(batch_angles);

         printf("\r\n[PAQUETE ACEPTADO: SEIS SERVOS]\r\n");

      } else {

         printf("\r\n[ERROR: PAQUETE DE SERVOS INVALIDO]\r\n");
      }

      return;
   }

   // --------------------------------------------------------------------------
   // 2. Comandos de Control y Poses (SAVE, RESET, RUN, PAUSE, HOME, STOP, ss<ms>) //UART BLUETOOTH (SAVE;)
   // --------------------------------------------------------------------------
   if (  buffer_comando_procesar[0] == 'S' &&
         buffer_comando_procesar[1] == 'A' &&
         buffer_comando_procesar[2] == 'V' &&
         buffer_comando_procesar[3] == 'E' &&
         buffer_comando_procesar[4] == '\0'  ) {

      if (cantidad_poses_guardadas < MAX_POSES) eeprom_save_pose(cantidad_poses_guardadas, angulos_actuales);
      printf("\r\n[PARSER EXITO: Pose Guardada]\r\n");
      return;
   }

   if (  buffer_comando_procesar[0] == 'R' &&
         buffer_comando_procesar[1] == 'E' &&
         buffer_comando_procesar[2] == 'S' &&
         buffer_comando_procesar[3] == 'E' &&
         buffer_comando_procesar[4] == 'T' &&
         buffer_comando_procesar[5] == '\0') {

      cancel_sequence();

      movimiento_activo = 0;

      eeprom_clear_all_poses();

      printf("\r\n[PARSER EXITO: EEPROM Borrada]\r\n");

      send_telemetry_data_msg(2);

      return;
   }

   if (  buffer_comando_procesar[0] == 'R' &&
         buffer_comando_procesar[1] == 'U' &&
         buffer_comando_procesar[2] == 'N' &&
         buffer_comando_procesar[3] == '\0') {
      if (cantidad_poses_guardadas > 0) {

            // Si no habia una secuencia iniciada, comenzar desde la primera pose
            if (!secuencia_iniciada) {

               indice_secuencia = 0;
               secuencia_en_espera = 0;

               eeprom_load_pose(indice_secuencia, angulos_objetivo);

               secuencia_iniciada = 1;
            }

            // Activar o reanudar la reproduccion
            request_servo_motion(angulos_objetivo);
            secuencia_en_reproduccion = 1;

            send_telemetry_data_msg(3);

            printf("\r\n[SECUENCIA INICIADA]\r\n");

         } else {

            printf("\r\n[ERROR: NO HAY POSES GUARDADAS]\r\n");
         }

         return;
   }

   if (  buffer_comando_procesar[0] == 'P' &&
         buffer_comando_procesar[1] == 'A' &&
         buffer_comando_procesar[2] == 'U' &&
         buffer_comando_procesar[3] == 'S' &&
         buffer_comando_procesar[4] == 'E' &&
         buffer_comando_procesar[5] == '\0') {

      secuencia_en_reproduccion = 0;
      movimiento_activo = 0;
      secuencia_en_espera = 0;

      // Conservar angulos_objetivo para poder reanudar
      printf("\r\n[SECUENCIA PAUSADA]\r\n");

      send_telemetry_data();

      return;
   }

   if (buffer_comando_procesar[0] == 'H' &&
      buffer_comando_procesar[1] == 'O' &&
      buffer_comando_procesar[2] == 'M' &&
      buffer_comando_procesar[3] == 'E' &&
      buffer_comando_procesar[4] == '\0') {

      request_home_position();

      printf("\r\n[HOME ACTIVADO]\r\n");

      return;
   }

   if (buffer_comando_procesar[0] == 'S' &&
       buffer_comando_procesar[1] == 'T' &&
       buffer_comando_procesar[2] == 'O' &&
       buffer_comando_procesar[3] == 'P' &&
       buffer_comando_procesar[4] == '\0') {

      cancel_sequence();

      // Detener en la posicion actual
      movimiento_activo = 0;

      for (pos = 0; pos < NUM_SERVOS; pos++) {
         angulos_objetivo[pos] = angulos_actuales[pos];
      }

      printf("\r\n[STOP: MOVIMIENTO DETENIDO]\r\n");
      send_telemetry_data();

      return;
   }


   if (buffer_comando_procesar[0] == 's' && buffer_comando_procesar[1] == 's') {

      val = 0;
      i = 2;
      digit_count = 0;

      while (i < 10 &&
            buffer_comando_procesar[i] >= '0' &&
            buffer_comando_procesar[i] <= '9') {

         val = (val * 10) + (buffer_comando_procesar[i] - '0');
         digit_count++;
         i++;

         if (val >= 200) {
            break;
         }
      }

      if (digit_count > 0 &&
         buffer_comando_procesar[i] == '\0' &&
         val > 0 &&
         val < 200) {

         intervalo_entre_pasos = val;
         printf("Velocidad actualizada: %Lu ms\r\n", val);

      } else {
         printf("Error: comando ss invalido\r\n");
      }

      return;
   }


   // --------------------------------------------------------------------------
   // 1. Control individual: formato 1:90, 2:120, etc. 1:40;
   // --------------------------------------------------------------------------

   if (buffer_comando_procesar[0] >= '1' &&
       buffer_comando_procesar[0] <= '6' &&
       buffer_comando_procesar[1] == ':') {

      int8 servo_id;
      int1 valid_command = 1;

      servo_id = buffer_comando_procesar[0] - '1';
      val = 0;
      pos = 2;
      digit_count = 0;

      // Leer el angulo
      while (buffer_comando_procesar[pos] != '\0') {

         if (buffer_comando_procesar[pos] < '0' ||
             buffer_comando_procesar[pos] > '9' ||
             digit_count >= 3) {

            valid_command = 0;
            break;
         }

         val = (val * 10) + (buffer_comando_procesar[pos] - '0');
         digit_count++;
         pos++;

         if (val > 180) {
            valid_command = 0;
            break;
         }
      }

      if (valid_command && digit_count > 0) {

         // Conservar los objetivos de los otros servos
         for (pos = 0; pos < NUM_SERVOS; pos++) {
            batch_angles[pos] = movimiento_activo ?
                                angulos_objetivo[pos] :
                                angulos_actuales[pos];
         }

         // Modificar solamente el servo solicitado
         batch_angles[servo_id] = clamp_angle(servo_id, val);

         request_servo_motion(batch_angles);

         printf("\r\n[OK: SERVO %u -> %ld]\r\n",
                servo_id + 1, val);

      } else {

         printf("\r\n[ERROR: COMANDO INDIVIDUAL INVALIDO]\r\n");
      }

      return;
   }

}

void process_incoming_commands(void) {

   int8 i;
   int1 uart_command_available = 0;

   if (modo_actual == MODO_REMOTO) {

      // Procesar comando USB
      if (   nuevo_comando_usb_listo) {

         for (i = 0; i < 32; i++) {
            buffer_comando_procesar[i] = buffer_recepcion_usb[i];

            if (buffer_recepcion_usb[i] == '\0')
               break;
         }

         buffer_comando_procesar[31] = '\0';

         parse_serial_buffer();

            nuevo_comando_usb_listo = 0;
      }

      // Extraer un comando de la cola UART
      disable_interrupts(INT_RDA);

      if (uart_queue_count > 0) {

         for (i = 0; i < 32; i++) {

            buffer_comando_procesar[i] =
               uart_command_queue[uart_queue_tail][i];

            if (buffer_comando_procesar[i] == '\0')
               break;
         }

         buffer_comando_procesar[31] = '\0';

         uart_queue_tail++;

         if (uart_queue_tail >= UART_QUEUE_SIZE)
            uart_queue_tail = 0;

         uart_queue_count--;

         uart_command_available = 1;
      }

      enable_interrupts(INT_RDA);

      // Procesar fuera de la zona critica
      if (uart_command_available) {
         parse_serial_buffer();
      }

   } else {

         nuevo_comando_usb_listo = 0;

      // Vaciar cola UART cuando no estamos en modo remoto
      disable_interrupts(INT_RDA);

      uart_queue_tail = uart_queue_head;
      uart_queue_count = 0;
      uart_rx_index = 0;
      uart_line_overflow = 0;

      enable_interrupts(INT_RDA);
   }
}

void send_telemetry_data_msg(int8 msg_code) {
   int1 is_usb = usb_cdc_connected();
   int1 is_bt = input(PIN_BT_STATE); // Leer Pin RC0 (Pin 15 del PIC18F4550)

   // CANAL 1: Transmision por UART Hardware TX (RC6) hacia el PIC16F887 (Pantalla OLED)
   printf("ANGLES:%ld,%ld,%ld,%ld,%ld,%ld,MODE:%u,REC:%ld,MSG:%u,BT:%u,USB:%u\r\n",
          (signed int16)angulos_actuales[0], (signed int16)angulos_actuales[1],
          (signed int16)angulos_actuales[2], (signed int16)angulos_actuales[3],
          (signed int16)angulos_actuales[4], (signed int16)angulos_actuales[5],
          modo_actual, (signed int16)cantidad_poses_guardadas, msg_code, is_bt, is_usb);

   // CANAL 2: Transmision por USB CDC Nativo (RC4/RC5) hacia la PC 
   if (is_usb) {
      printf(usb_cdc_putc, "ANGLES:%ld,%ld,%ld,%ld,%ld,%ld\r\n",
             (signed int16)angulos_actuales[0], (signed int16)angulos_actuales[1],
             (signed int16)angulos_actuales[2], (signed int16)angulos_actuales[3],
             (signed int16)angulos_actuales[4], (signed int16)angulos_actuales[5]);
   }

   //MSG: 0 estado normal
   //MSG: 1 borrado de memroia
   //MSG: 2 reproduciendo secuencia
   //MSG: 3 GUARDO UNA UNA POSE
}

void send_telemetry_data(void) {
   send_telemetry_data_msg(0);
}

void request_home_position(void) {

   signed int16 home_pose[NUM_SERVOS] = {
      60, 100, 120, 110, 45, 60
   };

   cancel_sequence();

   request_servo_motion(home_pose);
}

void cancel_sequence(void) {

   secuencia_en_reproduccion = 0;
   secuencia_iniciada = 0;
   secuencia_en_espera = 0;
}

void request_servo_motion(signed int16 *target) {
   int8 s;

   for (s = 0; s < NUM_SERVOS; s++) {
      angulos_objetivo[s] = clamp_angle(s, target[s]);
   }

   movimiento_activo = 0;

   for (s = 0; s < NUM_SERVOS; s++) {
      if (angulos_actuales[s] != angulos_objetivo[s]) {
         movimiento_activo = 1;
      }
   }

   ultimo_paso_servo_ms = get_milliseg_sistema();
}

void service_servo_motion(int32 now_ms) {

   signed int8 s;
   int1 reached = 1;

   if (!movimiento_activo) {
      return;
   }

   // Esperar el intervalo configurado entre pasos
   if ((int32)(now_ms - ultimo_paso_servo_ms) < intervalo_entre_pasos) {
      return;
   }

   ultimo_paso_servo_ms = now_ms;

   // Actualizar individualmente cada servo
   for (s = 0; s < NUM_SERVOS; s++) {
      if (angulos_actuales[s] < angulos_objetivo[s]) {

         angulos_actuales[s]++;
         reached = 0;

      } else if (angulos_actuales[s] > angulos_objetivo[s]) {

         angulos_actuales[s]--;
         reached = 0;
      }
   }

   // Actualizar todos los canales conjuntamente
   // Enviar las posiciones de los seis servos en una sola transaccion
   if (!reached) {
      pca9685_update_servos_batch();
   }

   // Finalizar cuando todos alcanzaron sus posiciones
   if (reached) {
      movimiento_activo = 0;
   }
}

void handle_extra_buttons(void) {

   static int32 home_press_start_ms = 0;
   static int1 home_was_pressed = 0;
   static int1 home_handled = 0;

   // Variables del pulsador del encoder
   static int32 enc_sw_press_start_ms = 0;
   static int1 enc_sw_was_pressed = 0;
   static int1 enc_sw_handled = 0;

   // Copia de la pose en el instante de pulsar RB3
   static signed int16 enc_pose_snapshot[NUM_SERVOS];

   int32 now_ms;
   int32 elapsed_ms;
   int8 i;

   now_ms = get_milliseg_sistema();

   // =====================================================
   // BOTON HOME (RD3): mantener presionado durante 2s
   // =====================================================

   if (!input(BTN_JST1_HOME)) {

      if (!home_was_pressed) {
         home_press_start_ms = now_ms;
         home_was_pressed = 1;
      }

      elapsed_ms = now_ms - home_press_start_ms;

      if (elapsed_ms >= 2000 && !home_handled) {

         home_handled = 1;

         request_home_position();
      }

   } else {

      home_was_pressed = 0;
      home_handled = 0;
   }

   // =====================================================
   // ENCODER (RB3)
   // Pulsacion corta: guardar pose actual.
   // Mantener 2s: borrar registro.
   // =====================================================

   if (!input(ENCODER_SW)) {

      // Detectar el inicio de la pulsacion
      if (!enc_sw_was_pressed) {

         enc_sw_press_start_ms = now_ms;
         enc_sw_was_pressed = 1;

         // Capturar los seis angulos actuales
         for (i = 0; i < NUM_SERVOS; i++) {
            enc_pose_snapshot[i] = angulos_actuales[i];
         }
      }

      elapsed_ms = now_ms - enc_sw_press_start_ms;

      // Pulsacion larga: borrar registro
      if (elapsed_ms >= 2000 && !enc_sw_handled) {

         enc_sw_handled = 1;

         cancel_sequence();
         movimiento_activo = 0;

         eeprom_clear_all_poses();

         send_telemetry_data_msg(2);
      }

   } else {

      // Detectar liberacion
      if (enc_sw_was_pressed) {

         elapsed_ms = now_ms - enc_sw_press_start_ms;

         // Pulsacion corta: guardar pose capturada
         if (elapsed_ms >= 40 &&
             elapsed_ms < 2000 &&
             !enc_sw_handled) {

            if (cantidad_poses_guardadas < MAX_POSES) {

               eeprom_save_pose(
                  cantidad_poses_guardadas,
                  enc_pose_snapshot
               );

            }
         }
      }

      enc_sw_was_pressed = 0;
      enc_sw_handled = 0;
   }
}

void run_teach_repeat_mode(void) {
   
   int32 now_ms;

   static int1 btn_play_raw = 1;
   static int1 btn_play_stable = 1;
   static int32 btn_play_change_ms = 0;

   int1 btn_play_curr;

   signed int16 pose_buffer[NUM_SERVOS];

   now_ms = get_milliseg_sistema();

   // Iniciar / Abortar Reproduccion de Secuencia con BTN_JST2_PLAY_PAUSE (RD4) por flanco de bajada
   // ==============================================================================
   // INICIAR / ABORTAR REPRODUCCION DE SECUENCIA
   // ==============================================================================

   if (modo_actual == MODO_SECUENCIA) {

      btn_play_curr = input(BTN_JST2_PLAY_PAUSE);

      // Detectar cambios electricos del pulsador
      if (btn_play_curr != btn_play_raw) {

         btn_play_raw = btn_play_curr;
         btn_play_change_ms = now_ms;
      }

      // Aceptar el cambio solamente si permanece estable 40 ms
      if ((int32)(now_ms - btn_play_change_ms) >= 40 &&
         btn_play_stable != btn_play_raw) {

         btn_play_stable = btn_play_raw;

         // Flanco de bajada: boton presionado
         if (btn_play_stable == 0) {

            if (!secuencia_en_reproduccion && cantidad_poses_guardadas > 0) {

               secuencia_en_reproduccion = 1;
               indice_secuencia = 0;
               secuencia_en_espera = 0;
               secuencia_iniciada = 1;

               eeprom_load_pose(indice_secuencia, pose_buffer);
               request_servo_motion(pose_buffer);

               send_telemetry_data_msg(3);

            } else if (secuencia_en_reproduccion) {

               secuencia_en_reproduccion = 0;
               movimiento_activo = 0;
               secuencia_en_espera = 0;

               send_telemetry_data();
            }
         }
      }
   }

   // ==============================================================================
   // GESTION DE LA REPRODUCCION
   // ==============================================================================

   if (secuencia_en_reproduccion) {

      // Esperar a que termine el movimiento actual
      if (!movimiento_activo) {

         // Comenzar espera entre posiciones
         if (!secuencia_en_espera) {

            secuencia_en_espera = 1;
            inicio_espera_secuencia_ms = now_ms;

         }

         // Esperar 200 ms antes de cargar la siguiente posicion
         else if ((int32)(now_ms - inicio_espera_secuencia_ms) >= 200) {

            secuencia_en_espera = 0;

            indice_secuencia++;

            // Comprobar si quedan posiciones
            if (indice_secuencia < cantidad_poses_guardadas) {

               eeprom_load_pose(indice_secuencia, angulos_objetivo);

               request_servo_motion(angulos_objetivo);

            } else {

               // Finalizar reproduccion
               secuencia_en_reproduccion = 0;

               send_telemetry_data_msg(4);

               secuencia_iniciada = 0;
            }
         }
      }
   }
}

void main(void) {
   int1 prev_clk;
   int1 curr_clk;
   int32 now_ms;

   // 1. Configuracion de puertos de E/S
   joysticks_init();
   port_b_pullups(TRUE); // Habilitar resistencias internas de pull-up de PORTB

   // Configuracion de direcciones de puertos
   set_tris_b(0xFF);  // PORT B: I2C (RB0/RB1) y encoder (RB2/RB3/RB4)
   set_tris_c(0x81);  // PORT C: RC0 y RC7 entradas; RC6 salida UART; RC4 y RC5 reservados para USB
   set_tris_d(0xFF);  // PORT D: botones y entradas digitales

   // 2. Inicializar coprocesador PWM PCA9685 y posicionar servos en Home (90 deg)
   pca9685_init();
   update_all_servos();

   // 3. Inicializar contador de memoria EEPROM 24LC256 / AT24C256
   eeprom_init_pose_count();

   // 4. Inicializar pila USB CDC Nativa
   usb_init();
   usb_cdc_init();

   // ---------------------------------------------------------------------------
   // CONFIGURACION DEL TIMER1
   // ---------------------------------------------------------------------------

   // Deshabilitar Timer1 durante su configuracion.
   setup_timer_1(T1_DISABLED);

   // Cargar el valor inicial para obtener aproximadamente 1 ms.
   set_timer1(TIMER1_PRELOAD);

   // Configurar Timer1 con reloj interno Fosc/4 y prescaler 1:8.
   setup_timer_1(T1_INTERNAL | T1_DIV_BY_8);

   // Limpiar el indicador de interrupcion pendiente.
   clear_interrupt(INT_TIMER1);

   // Habilitar interrupcion de Timer1.
   enable_interrupts(INT_TIMER1);

   // Habilitar interrupcion de recepcion UART.
   enable_interrupts(INT_RDA);

   // Habilitar interrupciones globales.
   enable_interrupts(GLOBAL);


   //inicializa la marca temporal
   ultima_telemetria_ms = get_milliseg_sistema(); 
   ultima_lectura_joystick_ms = get_milliseg_sistema();

   // Inicializar el estado anterior del encoder
   prev_clk = input(ENCODER_CLK);

   // ---------------------------------------------------------------------------
   // BUCLE PRINCIPAL DE EJECUCION CONTINUA (MAIN LOOP)
   // ---------------------------------------------------------------------------
   while (TRUE) {
      // Paso A: Atencion a la pila USB CDC y procesamiento de buferes de comunicacion
      check_usb_input();

      // Paso B: Monitoreo de botones (Home / Save / Play-Pause)
      handle_extra_buttons();

      // ---------------------------------------------------------------------------
      // SELECCION DE MODO MEDIANTE ENCODER
      // ---------------------------------------------------------------------------

      curr_clk = input(ENCODER_CLK);

      // Detectar flanco de bajada
      if (prev_clk == 1 && curr_clk == 0) {

         if (input(ENCODER_DT)) {

            // Avanzar: MANUAL -> REMOTE -> TEACH_REPEAT -> MANUAL
            if (modo_actual >= MODO_SECUENCIA) {
               modo_actual = MODO_MANUAL;
            } else {
               modo_actual++;
            }

         } else {

            // Retroceder: MANUAL -> TEACH_REPEAT -> REMOTE -> MANUAL
            if (modo_actual <= MODO_MANUAL) {
               modo_actual = MODO_SECUENCIA;
            } else {
               modo_actual--;
            }
         }

         // Informar inmediatamente el nuevo modo
         send_telemetry_data();
      }

      // Actualizar estado anterior
      prev_clk = curr_clk;

         // Obtener tiempo actual
         now_ms = get_milliseg_sistema();

         // Actualizar el motor de movimiento de los seis servos
         service_servo_motion(now_ms);

         // Paso D: Ejecucion de la Maquina de Estados Finitos (FSM)
         switch (modo_actual) {
            case MODO_MANUAL:

               if (!movimiento_activo) {
                  if ((now_ms - ultima_lectura_joystick_ms) >= 20UL) {
                     ultima_lectura_joystick_ms = now_ms;
                     process_manual_joysticks();
                  }
               }
               break;


            case MODO_REMOTO:

               // Los movimientos manuales se reciben por USB o Bluetooth.
               // Tambien se permite ejecutar la maquina de reproduccion.
               process_incoming_commands();
               break;

            case MODO_SECUENCIA:

               // Leer joysticks solamente si no hay movimiento automatico
               if (!movimiento_activo && !secuencia_en_reproduccion) {

                  if ((now_ms - ultima_lectura_joystick_ms) >= 20UL) {
                     ultima_lectura_joystick_ms = now_ms;
                     process_manual_joysticks();
                  }
               }

               // Permite ejecutar la maquina de reproduccion
               run_teach_repeat_mode();

               break;
         }

      // ---------------------------------------------------------------------------
      // SCHEDULER - TAREA PERIODICA DE TELEMETRIA
      // ---------------------------------------------------------------------------

      now_ms = get_milliseg_sistema();

      if ((int32)(now_ms - ultima_telemetria_ms) >= 125) {

         ultima_telemetria_ms = now_ms;

         send_telemetry_data();
      }
      
      delay_ms(10);
      
   }
}
