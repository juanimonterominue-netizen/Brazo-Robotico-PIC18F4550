
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>

// ========================================
// CONFIGURACION DE PINES
// ========================================

#define UART_RX 16
#define UART_TX 17
#define PIN_ESTADO_BLE 25

// ========================================
// UUID BLUETOOTH BLE - NORDIC UART
// ========================================

#define SERVICE_UUID \
"6E400001-B5A3-F393-E0A9-E50E24DCCA9E"

#define CHARACTERISTIC_UUID_RX \
"6E400002-B5A3-F393-E0A9-E50E24DCCA9E"

bool dispositivoConectado = false;

// ========================================
// ESTADO DE CONEXION BLE
// ========================================

class ServerCallbacks : public BLEServerCallbacks {

  void onConnect(BLEServer *server) override {

    dispositivoConectado = true;
    digitalWrite(PIN_ESTADO_BLE, HIGH);

  }

  void onDisconnect(BLEServer *server) override {

    dispositivoConectado = false;
    digitalWrite(PIN_ESTADO_BLE, LOW);

    BLEDevice::startAdvertising();

  }

};

// ========================================
// RECEPCION DE COMANDOS BLE
// ========================================

class RXCallbacks : public BLECharacteristicCallbacks {

  void onWrite(BLECharacteristic *characteristic) override {

    String comando = characteristic->getValue();

    if (comando.length() > 0) {

      Serial2.write(
        (const uint8_t*)comando.c_str(),
        comando.length()
      );

    }

  }

};

// ========================================
// CONFIGURACION INICIAL
// ========================================

void setup() {

  // Salida digital de estado BLE
  pinMode(PIN_ESTADO_BLE, OUTPUT);
  digitalWrite(PIN_ESTADO_BLE, LOW);

  // UART hacia PIC18F4550
  Serial2.begin(9600, SERIAL_8N1, UART_RX, UART_TX);

  // Inicializacion BLE
  BLEDevice::init("BRAZO_ROBOTICO");

  // Crear servidor
  BLEServer *server = BLEDevice::createServer();
  server->setCallbacks(new ServerCallbacks());

  // Crear servicio UART
  BLEService *service = server->createService(SERVICE_UUID);

  // Caracteristica de recepcion BLE
  BLECharacteristic *rxCharacteristic =
    service->createCharacteristic(
      CHARACTERISTIC_UUID_RX,
      BLECharacteristic::PROPERTY_WRITE |
      BLECharacteristic::PROPERTY_WRITE_NR
    );

  rxCharacteristic->setCallbacks(new RXCallbacks());

  // Iniciar servicio y publicidad
  service->start();

  BLEAdvertising *advertising = BLEDevice::getAdvertising();
  advertising->addServiceUUID(SERVICE_UUID);
  advertising->setScanResponse(true);

  BLEDevice::startAdvertising();

}

// ========================================
// BUCLE PRINCIPAL
// ========================================

void loop() {

  delay(10);

}
