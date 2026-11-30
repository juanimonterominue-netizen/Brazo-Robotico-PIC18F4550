/* ==============================================================================
 * APLICACIÓN: CONTROL Y TELEMETRÍA DE BRAZO ROBÓTICO 5-DOF PIC18F4550
 * ENTORNO: PROCESSING 3.x / 4.x (Java 17 Compatible)
 * VERSIÓN: v11.0 (Auto-Escáner Inteligente de Puertos USB COM para Proteus)
 * ==============================================================================
 */

import processing.serial.Serial;
import java.io.PrintWriter;
import java.io.File;

// Comunicacion Serie
processing.serial.Serial myPort;
String selectedPort = "BUSCANDO...";
boolean isConnected = false;
String telemetryRaw = "ANGLES:90,90,90,90,90,90";

// Datos de Servos y Limites Mecanicos
int NUM_SERVOS = 6;
int[] currentAngles = {90, 90, 90, 90, 90, 90};

int[] SERVO_MIN = {20,   50,  20,  60,   40,   20};
int[] SERVO_MAX = {100, 100, 150, 170, 140, 70};

String[] servoNames = {
  "SERVO 1: BASE",
  "SERVO 2: BRAZO",
  "SERVO 3: ANTEBRAZO",
  "SERVO 4: CODO",
  "SERVO 5: MUÑECA",
  "SERVO 6: PINZA"
};

// Secuencia Grabada de Posiciones (Teach & Repeat)
ArrayList<int[]> recordedPoses = new ArrayList<int[]>();
boolean isPlaying = false;
int playIndex = 0;
int lastPlayTime = 0;
int lastStepTime = 0;
int playDelayMs = 1000;
String statusMessage = "BUSCANDO PUERTO USB DE PROTEUS...";
int statusMessageColor = color(241, 196, 15);

// Estado UI
boolean showPortDropdown = false;
int activeSlider = -1;

void setup() {
  size(1080, 680);
  surface.setTitle("BRAZO ROBÓTICO 5-DOF PIC18F4550 - SISTEMA DE CONTROL v11.0 (AUTO-SCAN)");
  autoScanAndConnect();
}

void draw() {
  background(10, 13, 18); // Fondo Oscuro Elegante
  
  // 1. Encabezado y Marca del Proyecto
  drawHeader();
  
  // 2. Panel Izquierdo: Puerto COM y Control de Secuencias
  drawLeftPanel();
  
  // 3. Area Central: Render 2D del Brazo Robótico (Geometría Corregida)
  drawCenterArm();
  
  // 4. Panel Derecho: Sliders e Indicadores de Ángulos
  drawRightSliders();
  
  // 5. Panel Inferior: Telemetría de Alta Visibilidad (Dashboard)
  drawTelemetryDashboard();
  
  // 6. Menu Desplegable de Puertos COM
  if (showPortDropdown) {
    drawPortDropdownMenu();
  }
  
  // Manejo de Reproduccion de Poses
  handlePlayback();
}

// ==============================================================================
// AUTO-ESCÁNER INTELIGENTE DE PUERTOS COM
// ==============================================================================
void autoScanAndConnect() {
  String[] ports = processing.serial.Serial.list();
  if (ports.length > 0) {
    // Tomar el ultimo puerto registrado (que suele ser el nuevo USB virtual creado por Proteus)
    String targetPort = ports[ports.length - 1];
    selectedPort = targetPort;
    autoConnectPort(selectedPort);
  } else {
    isConnected = false;
    selectedPort = "SIN PUERTOS";
    statusMessage = "NO SE DETECTA NINGÚN PUERTO COM ACTIVO";
    statusMessageColor = color(231, 76, 60);
  }
}

// ==============================================================================
// 1. ENCABEZADO DE LA APLICACIÓN
// ==============================================================================
void drawHeader() {
  fill(18, 24, 33);
  noStroke();
  rect(0, 0, width, 55);
  stroke(0, 173, 181, 100);
  strokeWeight(1);
  line(0, 55, width, 55);
  
  // Titulo Principal del Proyecto
  fill(255);
  textSize(20);
  textAlign(LEFT, CENTER);
  text("BRAZO ROBÓTICO 5-DOF", 25, 27);
  
  fill(0, 173, 181);
  textSize(12);
  text("PIC18F4550 CONTROL & TELEMETRY SYSTEM v11.0", 270, 28);
  
  // Estado del Sistema
  fill(statusMessageColor);
  textSize(12);
  textAlign(RIGHT, CENTER);
  text(statusMessage, 900, 28);
  
  // Boton Salir
  drawButton(930, 12, 125, 32, "SALIR", color(180, 40, 40), color(255));
}

// ==============================================================================
// 2. PANEL IZQUIERDO (CONTROLES DE SECUENCIA Y CONEXIÓN)
// ==============================================================================
void drawLeftPanel() {
  int x = 20;
  
  // Contenedor Panel Izquierdo
  fill(15, 19, 26);
  stroke(35, 45, 60);
  strokeWeight(1);
  rect(x, 70, 200, 440, 8);
  
  // Titulo Seccion
  fill(0, 173, 181);
  textSize(11);
  textAlign(LEFT, CENTER);
  text("COMUNICACIÓN & MODO", x + 15, 88);
  
  // Selector de Puerto / Estado
  fill(22, 28, 38);
  stroke(showPortDropdown ? color(0, 173, 181) : color(50, 65, 85));
  strokeWeight(1.5);
  rect(x + 12, 105, 120, 34, 5);
  noStroke();
  
  fill(230);
  textSize(11);
  textAlign(LEFT, CENTER);
  text("PUERTO: " + selectedPort, x + 18, 122);
  
  // Boton ESCANEAR (Auto-Scan)
  drawButton(x + 136, 105, 52, 34, "ESCANEAR", color(0, 173, 181), color(255));
  
  // Indicador LED de Conexion
  fill(isConnected ? color(46, 204, 113) : color(231, 76, 60));
  ellipse(x + 188, 88, 10, 10);
  
  // Separador
  stroke(30, 40, 55);
  line(x + 15, 150, x + 185, 150);
  
  // Titulo Secuencias
  fill(0, 173, 181);
  textSize(11);
  textAlign(LEFT, CENTER);
  text("SECUENCIAS (TEACH & REPEAT)", x + 15, 168);
  
  // Botones de Accion
  drawButton(x + 12, 185, 176, 40, "GRABAR POSE", color(28, 36, 48), color(255));
  drawButton(x + 12, 235, 176, 40, isPlaying ? "DETENER" : "REPRODUCIR", isPlaying ? color(231, 76, 60) : color(46, 204, 113), color(255));
  drawButton(x + 12, 285, 176, 36, "RESET HOME (90°)", color(28, 36, 48), color(200));
  drawButton(x + 12, 330, 176, 36, "EXPORTAR TXT", color(28, 36, 48), color(200));
  drawButton(x + 12, 375, 176, 36, "IMPORTAR TXT", color(28, 36, 48), color(200));
  
  // Ajuste de Delay de Reproduccion
  fill(22, 28, 38);
  stroke(45, 55, 70);
  rect(x + 12, 425, 176, 36, 5);
  
  fill(180);
  textSize(11);
  textAlign(LEFT, CENTER);
  text("RETARDO:", x + 20, 443);
  
  fill(0, 173, 181);
  textSize(13);
  textAlign(RIGHT, CENTER);
  text(playDelayMs + " ms", x + 180, 443);
  
  // Contador de Poses
  fill(255);
  textSize(12);
  textAlign(CENTER, CENTER);
  text("POSES EN MEMORIA: " + recordedPoses.size(), x + 100, 482);
}

// ==============================================================================
// 3. AREA CENTRAL (RENDER 2D DEL BRAZO CON PINZA CORREGIDA)
// ==============================================================================
void drawCenterArm() {
  float baseCenterX = 400;
  float baseCenterY = 430;
  
  // Contenedor Canvas 2D
  fill(14, 18, 24);
  stroke(30, 40, 55);
  strokeWeight(1);
  rect(235, 70, 330, 440, 8);
  
  // Cuadricula / Grid Robotico
  stroke(22, 30, 42);
  strokeWeight(1);
  for (int r = 50; r <= 250; r += 50) {
    noFill();
    ellipse(baseCenterX, baseCenterY - 45, r * 2, r * 2);
  }
  
  // Longitudes mecanicas de eslabones
  float L1 = 75; // Hombro 1
  float L2 = 65; // Hombro 2 / Codo 1
  float L3 = 50; // Codo 2
  float L4 = 38; // Muneca
  float Lg = 24; // Pinza
  
  // Servo 1: Rotacion / Desplazamiento Base
  float baseOffset = map(currentAngles[0], 0, 180, -30, 30);
  float x0 = baseCenterX + baseOffset;
  float y0 = baseCenterY - 45;
  
  // Servo 2: Hombro 1
  float a1 = radians(currentAngles[1] - 90);
  float x1 = x0 + L1 * sin(a1);
  float y1 = y0 - L1 * cos(a1);
  
  // Servo 3: Hombro 2 / Codo 1
  float a2 = a1 + radians(currentAngles[2] - 90);
  float x2 = x1 + L2 * sin(a2);
  float y2 = y1 - L2 * cos(a2);
  
  // Servo 4: Codo 2
  float a3 = a2 + radians(currentAngles[3] - 90);
  float x3 = x2 + L3 * sin(a3);
  float y3 = y2 - L3 * cos(a3);

  // Servo 5: Muneca
  float a4 = a3 + radians(currentAngles[4] - 90);
  float x4 = x3 + L4 * sin(a4);
  float y4 = y3 - L4 * cos(a4);
  
  // GEOMETRÍA DE LA PINZA (GRIPPER)
  float gripGap = map(currentAngles[5], 10, 120, 6, 28);
  float perpAngle = a4 + HALF_PI;
  
  // Dedo Izquierdo
  float f1x_start = x4 + (gripGap / 2.0) * sin(perpAngle);
  float f1y_start = y4 - (gripGap / 2.0) * cos(perpAngle);
  float f1x_tip   = f1x_start + Lg * sin(a4);
  float f1y_tip   = f1y_start - Lg * cos(a4);
  float f1x_claw  = f1x_tip - 7 * sin(perpAngle);
  float f1y_claw  = f1y_tip + 7 * cos(perpAngle);
  
  // Dedo Derecho
  float f2x_start = x4 - (gripGap / 2.0) * sin(perpAngle);
  float f2y_start = y4 + (gripGap / 2.0) * cos(perpAngle);
  float f2x_tip   = f2x_start + Lg * sin(a4);
  float f2y_tip   = f2y_start - Lg * cos(a4);
  float f2x_claw  = f2x_tip + 7 * sin(perpAngle);
  float f2y_claw  = f2y_tip - 7 * cos(perpAngle);

  // DIBUJO DE LA BASE Y PEDESTAL
  fill(25, 32, 45);
  stroke(50, 65, 85);
  strokeWeight(2);
  rect(baseCenterX - 50, baseCenterY, 100, 30, 6);
  
  fill(0, 173, 181, 40);
  stroke(0, 173, 181);
  strokeWeight(2);
  ellipse(baseCenterX, baseCenterY - 5, 85, 20);
  
  // BRÚJULA DE BASE
  float baseRad = radians(map(currentAngles[0], 0, 180, 180, 0));
  stroke(241, 196, 15);
  strokeWeight(3);
  line(baseCenterX, baseCenterY - 5, baseCenterX + 35 * cos(baseRad), baseCenterY - 5 - 7 * sin(baseRad));
  
  // Torre Central
  fill(32, 42, 56);
  stroke(0, 173, 181, 180);
  strokeWeight(2);
  triangle(x0 - 22, baseCenterY - 5, x0 + 22, baseCenterY - 5, x0, y0);

  // DIBUJO DE ESLABONES
  strokeWeight(7);
  stroke(0, 173, 181, 230); // Link 1
  line(x0, y0, x1, y1);
  
  strokeWeight(6);
  stroke(52, 152, 219, 230); // Link 2
  line(x1, y1, x2, y2);
  
  strokeWeight(5);
  stroke(155, 89, 182, 240); // Link 3
  line(x2, y2, x3, y3);
  
  strokeWeight(4);
  stroke(46, 204, 113, 240); // Link 4
  line(x3, y3, x4, y4);

  // DIBUJO DE PINZA
  strokeWeight(3);
  stroke(231, 76, 60);
  line(f1x_start, f1y_start, f2x_start, f2y_start);
  line(f1x_start, f1y_start, f1x_tip, f1y_tip);
  line(f1x_tip, f1y_tip, f1x_claw, f1y_claw);
  
  line(f2x_start, f2y_start, f2x_tip, f2y_tip);
  line(f2x_tip, f2y_tip, f2x_claw, f2y_claw);

  // ARTICULACIONES
  noStroke();
  fill(255);
  ellipse(x0, y0, 16, 16);
  fill(0, 173, 181);
  ellipse(x0, y0, 8, 8);
  
  fill(255);
  ellipse(x1, y1, 14, 14);
  fill(52, 152, 219);
  ellipse(x1, y1, 7, 7);
  
  fill(255);
  ellipse(x2, y2, 12, 12);
  fill(155, 89, 182);
  ellipse(x2, y2, 6, 6);
  
  fill(255);
  ellipse(x3, y3, 10, 10);
  fill(46, 204, 113);
  ellipse(x3, y3, 5, 5);
  
  fill(231, 76, 60);
  ellipse(x4, y4, 8, 8);
}

// ==============================================================================
// 4. PANEL DERECHO (SLIDERS INTERACTIVOS DE SERVOS)
// ==============================================================================
void drawRightSliders() {
  int panelX = 580;
  int panelW = 480;
  
  fill(15, 19, 26);
  stroke(35, 45, 60);
  strokeWeight(1);
  rect(panelX, 70, panelW, 440, 8);
  
  fill(0, 173, 181);
  textSize(11);
  textAlign(LEFT, CENTER);
  text("CONTROL INDEPENDIENTE DE SERVOS (0° - 180°)", panelX + 15, 88);

  int sliderX = panelX + 130;
  int trackW = 210;

  for (int i = 0; i < NUM_SERVOS; i++) {
    int sy = 112 + (i * 63);
    
    fill(22, 28, 38);
    stroke(activeSlider == i ? color(0, 173, 181) : color(38, 48, 64));
    strokeWeight(1);
    rect(panelX + 10, sy - 8, panelW - 20, 56, 6);
    
    fill(230);
    textSize(11);
    textAlign(LEFT, CENTER);
    text(servoNames[i], panelX + 20, sy + 8);
    
    fill(130, 145, 165);
    textSize(9);
    text("RANGO: " + SERVO_MIN[i] + "° - " + SERVO_MAX[i] + "°", panelX + 20, sy + 24);
    
    fill(12, 16, 22);
    rect(sliderX, sy + 12, trackW, 10, 5);
    
    float norm = map(currentAngles[i], SERVO_MIN[i], SERVO_MAX[i], 0, 1);
    norm = constrain(norm, 0, 1);
    
    fill(0, 173, 181);
    rect(sliderX, sy + 12, trackW * norm, 10, 5);
    
    fill(255);
    stroke(0, 173, 181);
    strokeWeight(2);
    ellipse(sliderX + (trackW * norm), sy + 17, 18, 18);
    noStroke();
    
    fill(0, 173, 181, 30);
    stroke(0, 173, 181);
    strokeWeight(1);
    rect(panelX + panelW - 75, sy + 2, 60, 32, 4);
    noStroke();
    
    fill(255);
    textSize(14);
    textAlign(CENTER, CENTER);
    text(currentAngles[i] + "°", panelX + panelW - 45, sy + 17);
  }
}

// ==============================================================================
// 5. PANEL INFERIOR: DASHBOARD DE TELEMETRÍA DE ALTA VISIBILIDAD
// ==============================================================================
void drawTelemetryDashboard() {
  int y = 520;
  int h = 145;
  
  fill(12, 16, 22);
  stroke(0, 173, 181, 120);
  strokeWeight(1.5);
  rect(20, y, width - 40, h, 8);
  
  fill(0, 173, 181);
  textSize(12);
  textAlign(LEFT, CENTER);
  text("DASHBOARD DE TELEMETRÍA EN TIEMPO REAL (RECEPTOR PIC18F4550)", 35, y + 20);
  
  boolean pulse = (millis() / 500) % 2 == 0;
  fill(pulse ? color(46, 204, 113) : color(30, 100, 60));
  ellipse(width - 160, y + 20, 10, 10);
  fill(255);
  textSize(11);
  textAlign(LEFT, CENTER);
  text(isConnected ? "LIVE STREAM" : "DESCONECTADO", width - 145, y + 20);
  
  fill(20, 26, 36);
  stroke(40, 50, 68);
  rect(35, y + 38, width - 70, 28, 4);
  
  fill(241, 196, 15);
  textSize(12);
  textAlign(LEFT, CENTER);
  text("TRAMA RECIBIDA:  " + telemetryRaw, 45, y + 51);
  
  int cardW = 158;
  int startX = 35;
  
  for (int i = 0; i < NUM_SERVOS; i++) {
    int cx = startX + (i * 170);
    
    fill(20, 26, 36);
    stroke(0, 173, 181, 80);
    strokeWeight(1);
    rect(cx, y + 74, cardW, 55, 6);
    
    fill(140, 155, 175);
    textSize(9);
    textAlign(CENTER, CENTER);
    text("SERVO " + (i + 1), cx + cardW/2, y + 87);
    
    fill(0, 173, 181);
    textSize(18);
    textAlign(CENTER, CENTER);
    text(currentAngles[i] + "°", cx + cardW/2, y + 110);
  }
}

// ==============================================================================
// COMPONENTE BOTON
// ==============================================================================
void drawButton(int x, int y, int w, int h, String label, color bg, color fg) {
  boolean hover = mouseX >= x && mouseX <= x + w && mouseY >= y && mouseY <= y + h;
  
  fill(hover ? lerpColor(bg, color(0, 173, 181), 0.35) : bg);
  stroke(hover ? color(0, 173, 181) : color(50, 65, 85));
  strokeWeight(1);
  rect(x, y, w, h, 5);
  noStroke();
  
  fill(fg);
  textSize(11);
  textAlign(CENTER, CENTER);
  text(label, x + w/2, y + h/2);
}

// ==============================================================================
// MANEJO DE EVENTOS MOUSE
// ==============================================================================
void mousePressed() {
  if (isClicked(930, 12, 125, 32)) exit();
  
  // Boton ESCANEAR (Auto-Scan)
  if (isClicked(156, 105, 52, 34)) {
    autoScanAndConnect();
    return;
  }
  
  // Selector de Puerto
  if (isClicked(32, 105, 120, 34)) {
    showPortDropdown = !showPortDropdown;
    return;
  }
  
  if (showPortDropdown) {
    String[] ports = processing.serial.Serial.list();
    for (int i = 0; i < ports.length; i++) {
      if (isClicked(32, 140 + (i * 30), 176, 30)) {
        selectedPort = ports[i];
        showPortDropdown = false;
        autoConnectPort(selectedPort);
        return;
      }
    }
    showPortDropdown = false;
  }
  
  // Botones Panel Izquierdo
  if (isClicked(32, 185, 176, 40)) saveCurrentPosition();
  else if (isClicked(32, 235, 176, 40)) {
    if (recordedPoses.size() > 0) {
      isPlaying = !isPlaying;
      playIndex = 0;
      lastPlayTime = millis();
      statusMessage = isPlaying ? "REPRODUCIENDO..." : "REPRODUCCIÓN DETENIDA";
      statusMessageColor = isPlaying ? color(46, 204, 113) : color(231, 76, 60);
    }
  }
  else if (isClicked(32, 285, 176, 36)) resetPositionsHome();
  else if (isClicked(32, 330, 176, 36)) exportPositionsToFile();
  else if (isClicked(32, 375, 176, 36)) importPositionsFromFile();
  
  // Deteccion de Clic en Sliders
  int panelX = 580;
  int sliderX = panelX + 130;
  int trackW = 210;
  
  for (int i = 0; i < NUM_SERVOS; i++) {
    int sy = 112 + (i * 63);
    if (mouseX >= sliderX - 15 && mouseX <= sliderX + trackW + 15 &&
        mouseY >= sy - 5 && mouseY <= sy + 40) {
      activeSlider = i;
      updateSliderValue(i, mouseX);
    }
  }
}

void mouseDragged() {
  if (activeSlider != -1) {
    updateSliderValue(activeSlider, mouseX);
  }
}

void mouseReleased() {
  activeSlider = -1;
}

void updateSliderValue(int servoIdx, int mx) {
  int panelX = 580;
  int trackX = panelX + 130;
  int trackW = 210;
  
  float norm = (float)(mx - trackX) / (float)trackW;
  norm = constrain(norm, 0.0, 1.0);
  
  int val = round(map(norm, 0.0, 1.0, SERVO_MIN[servoIdx], SERVO_MAX[servoIdx]));
  val = constrain(val, SERVO_MIN[servoIdx], SERVO_MAX[servoIdx]);
  
  if (currentAngles[servoIdx] != val) {
    currentAngles[servoIdx] = val;
    sendServoCommand(servoIdx + 1, val);
  }
}

// ==============================================================================
// FUNCIONES TEACH & REPEAT Y ARCHIVOS
// ==============================================================================
void saveCurrentPosition() {
  int[] pose = new int[NUM_SERVOS];
  for (int i = 0; i < NUM_SERVOS; i++) pose[i] = currentAngles[i];
  recordedPoses.add(pose);
  statusMessage = "¡POSE " + recordedPoses.size() + " GUARDADA!";
  statusMessageColor = color(46, 204, 113);
}

void handlePlayback() {
  if (isPlaying && recordedPoses.size() > 0) {
    if (millis() - lastStepTime >= 35) {
      lastStepTime = millis();
      int[] target = recordedPoses.get(playIndex);
      boolean poseReached = true;
      
      for (int i = 0; i < NUM_SERVOS; i++) {
        if (currentAngles[i] < target[i]) {
          currentAngles[i]++;
          sendServoCommand(i + 1, currentAngles[i]);
          poseReached = false;
        } else if (currentAngles[i] > target[i]) {
          currentAngles[i]--;
          sendServoCommand(i + 1, currentAngles[i]);
          poseReached = false;
        }
      }
      
      if (poseReached) {
        if (millis() - lastPlayTime >= playDelayMs) {
          playIndex = (playIndex + 1) % recordedPoses.size();
          lastPlayTime = millis();
          statusMessage = "EJECUTANDO POSE " + (playIndex + 1) + "/" + recordedPoses.size();
        }
      } else {
        lastPlayTime = millis();
      }
    }
  }
}

void resetPositionsHome() {
  isPlaying = false;
  recordedPoses.clear();
  for (int i = 0; i < NUM_SERVOS; i++) {
    currentAngles[i] = 90;
    sendServoCommand(i + 1, 90);
  }
  statusMessage = "POSICIÓN HOME RESTABLECIDA";
  statusMessageColor = color(0, 173, 181);
}

void exportPositionsToFile() {
  try {
    PrintWriter output = createWriter("movimientos.txt");
    for (int[] pose : recordedPoses) {
      output.println(pose[0] + "," + pose[1] + "," + pose[2] + "," + pose[3] + "," + pose[4] + "," + pose[5]);
    }
    output.flush();
    output.close();
    statusMessage = "EXPORTADO A MOVIMIENTOS.TXT";
    statusMessageColor = color(46, 204, 113);
  } catch (Exception e) {
    statusMessage = "ERROR AL EXPORTAR";
    statusMessageColor = color(231, 76, 60);
  }
}

void importPositionsFromFile() {
  try {
    String[] lines = loadStrings("movimientos.txt");
    if (lines != null) {
      recordedPoses.clear();
      for (String line : lines) {
        String[] parts = split(trim(line), ',');
        if (parts.length == NUM_SERVOS) {
          int[] pose = new int[NUM_SERVOS];
          for (int i = 0; i < NUM_SERVOS; i++) pose[i] = int(parts[i]);
          recordedPoses.add(pose);
        }
      }
      statusMessage = "IMPORTADAS " + recordedPoses.size() + " POSES";
      statusMessageColor = color(46, 204, 113);
    }
  } catch (Exception e) {
    statusMessage = "ERROR AL IMPORTAR ARCHIVO";
    statusMessageColor = color(231, 76, 60);
  }
}

// ==============================================================================
// COMUNICACION SERIE Y TELEMETRIA
// ==============================================================================
void autoConnectPort(String portName) {
  if (myPort != null) {
    try { myPort.stop(); } catch(Exception e) {}
  }
  
  try {
    myPort = new processing.serial.Serial(this, portName, 9600);
    myPort.bufferUntil(10);
    isConnected = true;
    statusMessage = "CONECTADO A " + portName;
    statusMessageColor = color(46, 204, 113);
  } catch (Exception e) {
    isConnected = false;
    statusMessage = "PUERTO " + portName + " NO DISPONIBLE";
    statusMessageColor = color(231, 76, 60);
  }
}

void sendServoCommand(int servoNum, int angle) {
  if (myPort != null && isConnected) {
    String cmd = servoNum + ":" + angle + ";\r\n";
    myPort.write(cmd);
  }
}

void serialEvent(processing.serial.Serial p) {
  String inString = p.readString();
  if (inString != null) {
    inString = trim(inString);
    if (inString.startsWith("ANGLES:")) {
      telemetryRaw = inString;
      String[] parts = split(inString.substring(7), ',');
      if (parts.length >= NUM_SERVOS) {
        for (int i = 0; i < NUM_SERVOS; i++) {
          if (activeSlider != i && !isPlaying) {
            currentAngles[i] = int(parts[i]);
          }
        }
      }
    }
  }
}

void drawPortDropdownMenu() {
  String[] ports = processing.serial.Serial.list();
  int x = 32;
  int y = 140;
  
  fill(22, 28, 38);
  stroke(0, 173, 181);
  strokeWeight(1);
  rect(x, y, 176, max(30, ports.length * 30), 5);
  
  for (int i = 0; i < ports.length; i++) {
    boolean hover = mouseX >= x && mouseX <= x + 176 && mouseY >= y + (i * 30) && mouseY <= y + (i * 30) + 30;
    fill(hover ? color(0, 173, 181) : color(22, 28, 38));
    rect(x, y + (i * 30), 176, 30);
    
    fill(255);
    textSize(11);
    textAlign(LEFT, CENTER);
    text(ports[i], x + 12, y + (i * 30) + 15);
  }
}

boolean isClicked(int x, int y, int w, int h) {
  return mouseX >= x && mouseX <= x + w && mouseY >= y && mouseY <= y + h;
}
