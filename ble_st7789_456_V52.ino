
// =============================================================================
// MIDI CONTROLLER W&R - VERSÃO 5.1 BLE COMPLETO CORRIGIDO
// Dual PC System + CC4 Cíclico + MIDI Bluetooth LE
// ESP32-S3 + Display ST7789 + Neopixel + Web Interface
// Correções: Monitor removido, salvamento EEPROM, update OTA, filtro BLE MIDI
// =============================================================================

#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <ArduinoOTA.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7789.h>
#include <Adafruit_NeoPixel.h>
#include <HardwareSerial.h>
#include <Update.h>

// BLE MIDI Libraries
#include <BLEDevice.h>
#include <BLEUtils.h>
#include <BLEScan.h>
#include <BLEClient.h>
#include <BLEServer.h>
#include <BLE2902.h>

// ============================ CONFIGURAÇÃO DE BOTÕES ============================
#define NUM_BUTTONS 6  // Ajustar: 4, 5, 6 ou 8
// ================================================================================

// Configurações WiFi
const char* ssid = "W&R-MIDI-CONFIG";
const char* password = "password";

IPAddress local_IP(192, 168, 4, 1);
IPAddress gateway(192, 168, 4, 1);
IPAddress subnet(255, 255, 255, 0);

// Display ST7789
#define SCREEN_WIDTH 320
#define SCREEN_HEIGHT 170
#define TFT_RST 7
#define TFT_DC 8
#define TFT_CS 9
#define TFT_MOSI 16
#define TFT_SCLK 15

SPIClass SPI_DISPLAY(HSPI);
Adafruit_ST7789 tft = Adafruit_ST7789(&SPI_DISPLAY, TFT_CS, TFT_DC, TFT_RST);

// Neopixel
#define NEOPIXEL_PIN 14
#define NUMPIXELS NUM_BUTTONS
Adafruit_NeoPixel pixels = Adafruit_NeoPixel(NUMPIXELS, NEOPIXEL_PIN, NEO_GRB + NEO_KHZ800);

// Cores customizadas
#define ST77XX_GRAY 0x4208
#define ST77XX_DARKGRAY 0x2104
#define ST77XX_LIGHTGRAY 0xC618
#define ST77XX_BANK_BLUE 0x025A

// MIDI BLE UUIDs (Padrão MIDI BLE)
#define MIDI_SERVICE_UUID "03b80e5a-ede8-4b33-a751-6ce34ec4c700"
#define MIDI_CHARACTERISTIC_UUID "7772e5db-3868-4112-a1a9-f2669d106bf3"

// BLE Device Name
#define BLE_DEVICE_NAME "MIDI W&R v5.1"

// Constantes de Tempo para BLE
#define BLE_SCAN_TIME 5
#define BUTTON1_SCAN_HOLD_TIME 3000
#define BLE_AUTO_RECONNECT_INTERVAL 10000

// ============================================================================
// ESTRUTURAS DE DADOS
// ============================================================================

struct CCConfig {
  bool enabled;
  uint8_t cc;
  uint8_t value1;
  uint8_t value2;
  uint8_t value3;
  uint8_t currentState;
  bool cyclicMode;
  uint8_t channel;
  bool toggleMode;
  bool toggleState;
  bool pressureMode;
  uint8_t pressureMax;
  uint8_t pressureMin;
};

struct ButtonConfig {
  char name[20];
  uint32_t color;

  // PC1 - PRINCIPAL
  bool pc1Enabled;
  uint8_t pc1Channel;
  int8_t pc1;
  int8_t pc2;
  bool pc1ToggleState;
  bool pc1ToggleMode;

  // PC2 - SECUNDÁRIO
  bool pc2Enabled;
  uint8_t pc2Channel;
  int8_t pc3;
  int8_t pc4;
  bool pc2ToggleState;
  bool pc2ToggleMode;

  // CC Extra
  bool ccExtraEnabled;
  uint8_t ccExtraNumber;
  uint8_t ccExtraValue;
  uint8_t ccExtraChannel;

  CCConfig ccs[4];
};

struct BankConfig {
  ButtonConfig buttons[NUM_BUTTONS];
  char bankName[20];
  uint32_t bankColor;
};

struct BLEDeviceInfo {
  String name;
  String address;
  int rssi;
};

struct BLEConfig {
  bool autoConnect;
  char lastDeviceMAC[18];
  char lastDeviceName[32];
  bool enabledOnBoot;
};

// ============================================================================
// VARIÁVEIS GLOBAIS
// ============================================================================

// Bancos
BankConfig bankA;
BankConfig bankB;
uint8_t currentBankIndex = 0;
BankConfig* currentBank = &bankA;

// Preferences
Preferences preferences;

// Botões físicos
#if NUM_BUTTONS == 4
const int buttonPins[NUM_BUTTONS] = { 1, 2, 3, 4 };
#elif NUM_BUTTONS == 5
const int buttonPins[NUM_BUTTONS] = { 1, 2, 3, 4, 5 };
#elif NUM_BUTTONS == 6
const int buttonPins[NUM_BUTTONS] = { 1, 2, 3, 4, 5, 6 };
#else
const int buttonPins[NUM_BUTTONS] = { 1, 2, 3, 4, 5, 6, 17, 18 };
#endif

bool buttonStates[NUM_BUTTONS] = { false };
bool lastButtonStates[NUM_BUTTONS] = { false };
unsigned long lastDebounceTime[NUM_BUTTONS] = { 0 };
unsigned long buttonPressStartTime[NUM_BUTTONS] = { 0 };
const unsigned long debounceDelay = 50;
const unsigned long bankSwitchHoldTime = 2000;

const int BANK_SWITCH_BUTTON = NUM_BUTTONS - 1;

// MIDI Serial
const int midiTxPin = 39;
#define MIDI_SERIAL_NUM 1
#define MIDI_SERIAL_TX 39
HardwareSerial MIDI_SERIAL(MIDI_SERIAL_NUM);

// BLE MIDI
BLEServer* pServer = nullptr;
BLECharacteristic* pCharacteristic = nullptr;
BLEScan* pBLEScan = nullptr;
BLEClient* pBLEClient = nullptr;
BLERemoteCharacteristic* pRemoteCharacteristic = nullptr;

bool bleEnabled = false;
bool bleServerConnected = false;
bool bleClientConnected = false;
bool bleScanning = false;
bool bleScanMode = false;
int bleScanSelectedIndex = 0;
char bleDeviceName[32] = "";
std::vector<BLEDeviceInfo> bleDevices;
BLEConfig bleConfig;

unsigned long lastBLEReconnectAttempt = 0;

// Web Server
WebServer server(80);

// Display
int currentDisplayButton = 0;
bool displayNeedsUpdate = true;

// OTA
bool updateInProgress = false;
unsigned long updateStartTime = 0;
const size_t OTA_UPDATE_SIZE = 0x140000;

// ============================================================================
// DECLARAÇÕES FORWARD
// ============================================================================

// Funções auxiliares
int min(int a, int b);
int max(int a, int b);

// Funções HTML
String getMainHTML();
String getBankAHTML();
String getBankBHTML();
String getBankHTML(String bankLetter, String configEndpoint, String saveEndpoint);
String getUpdateHTML();

// ============================================================================
// BLE CALLBACKS
// ============================================================================

class ServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer* pServer) {
    bleServerConnected = true;
    strncpy(bleDeviceName, "App Conectado", 31);
    displayNeedsUpdate = true;
    Serial.println("✅ BLE: Cliente conectado (Server Mode)");
  }

  void onDisconnect(BLEServer* pServer) {
    bleServerConnected = false;
    bleDeviceName[0] = '\0';
    displayNeedsUpdate = true;
    Serial.println("❌ BLE: Cliente desconectado (Server Mode)");

    BLEDevice::startAdvertising();
  }
};

class ClientCallbacks : public BLEClientCallbacks {
  void onConnect(BLEClient* pclient) {
    bleClientConnected = true;
    displayNeedsUpdate = true;
    Serial.println("✅ BLE: Conectado a dispositivo (Client Mode)");
  }

  void onDisconnect(BLEClient* pclient) {
    bleClientConnected = false;
    bleDeviceName[0] = '\0';
    displayNeedsUpdate = true;
    Serial.println("❌ BLE: Desconectado de dispositivo (Client Mode)");
  }
};

// ============================================================================
// FUNÇÕES BLE - CONFIGURAÇÃO
// ============================================================================

void saveBLEConfig() {
  preferences.putBool("ble_enabled", bleConfig.enabledOnBoot);
  preferences.putBool("ble_auto", bleConfig.autoConnect);
  preferences.putString("ble_mac", bleConfig.lastDeviceMAC);
  preferences.putString("ble_name", bleConfig.lastDeviceName);
  Serial.println("✅ Configuração BLE salva na EEPROM");
}

void loadBLEConfig() {
  bleConfig.enabledOnBoot = preferences.getBool("ble_enabled", false);
  bleConfig.autoConnect = preferences.getBool("ble_auto", false);

  String mac = preferences.getString("ble_mac", "");
  String name = preferences.getString("ble_name", "");

  strncpy(bleConfig.lastDeviceMAC, mac.c_str(), 17);
  bleConfig.lastDeviceMAC[17] = '\0';

  strncpy(bleConfig.lastDeviceName, name.c_str(), 31);
  bleConfig.lastDeviceName[31] = '\0';

  Serial.println("📋 Configuração BLE carregada da EEPROM:");
  Serial.print("  Enabled on Boot: ");
  Serial.println(bleConfig.enabledOnBoot);
  Serial.print("  Auto Connect: ");
  Serial.println(bleConfig.autoConnect);
  Serial.print("  Last MAC: ");
  Serial.println(bleConfig.lastDeviceMAC);
  Serial.print("  Last Name: ");
  Serial.println(bleConfig.lastDeviceName);
}

void setupBLEServer() {
  Serial.println("🔵 Inicializando BLE Server...");

  BLEDevice::init(BLE_DEVICE_NAME);

  pServer = BLEDevice::createServer();
  pServer->setCallbacks(new ServerCallbacks());

  BLEService* pService = pServer->createService(BLEUUID(MIDI_SERVICE_UUID));

  pCharacteristic = pService->createCharacteristic(
    BLEUUID(MIDI_CHARACTERISTIC_UUID),
    BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_NOTIFY | BLECharacteristic::PROPERTY_WRITE_NR);

  pCharacteristic->addDescriptor(new BLE2902());

  pService->start();

  BLEAdvertising* pAdvertising = BLEDevice::getAdvertising();
  pAdvertising->addServiceUUID(MIDI_SERVICE_UUID);
  pAdvertising->setScanResponse(true);
  pAdvertising->setMinPreferred(0x06);
  pAdvertising->setMinPreferred(0x12);

  BLEDevice::startAdvertising();

  Serial.println("✅ BLE Server iniciado: " + String(BLE_DEVICE_NAME));
}

void enableBLE() {
  if (bleEnabled) {
    Serial.println("⚠️ BLE já está ativo");
    return;
  }

  setupBLEServer();
  bleEnabled = true;
  displayNeedsUpdate = true;
  Serial.println("✅ BLE ativado");
}

void disableBLE() {
  if (!bleEnabled) {
    Serial.println("⚠️ BLE já está desativado");
    return;
  }

  if (bleClientConnected && pBLEClient) {
    pBLEClient->disconnect();
  }

  if (pServer) {
    pServer->disconnect(0);
  }

  BLEDevice::deinit(false);

  bleEnabled = false;
  bleServerConnected = false;
  bleClientConnected = false;
  bleScanning = false;
  bleScanMode = false;
  bleDeviceName[0] = '\0';
  displayNeedsUpdate = true;

  Serial.println("✅ BLE desativado");
}

void scanBLEDevices() {
  if (!bleEnabled) {
    Serial.println("❌ BLE não está ativo - não é possível escanear");
    return;
  }

  Serial.println("🔍 Iniciando scan BLE (filtrando apenas dispositivos MIDI)...");
  bleDevices.clear();
  bleScanning = true;
  displayNeedsUpdate = true;

  pBLEScan = BLEDevice::getScan();
  pBLEScan->setActiveScan(true);
  pBLEScan->setInterval(100);
  pBLEScan->setWindow(99);

  BLEScanResults* foundDevices = pBLEScan->start(BLE_SCAN_TIME, false);

  Serial.print("Total de dispositivos encontrados: ");
  Serial.println(foundDevices->getCount());

  int midiDeviceCount = 0;

  for (int i = 0; i < foundDevices->getCount(); i++) {
    BLEAdvertisedDevice device = foundDevices->getDevice(i);

    // ✅ FILTRO: Apenas dispositivos com nome E serviço MIDI
    if (device.haveName() && device.haveServiceUUID()) {
      BLEUUID serviceUUID = device.getServiceUUID();

      // Verifica se anuncia o serviço MIDI
      if (device.isAdvertisingService(BLEUUID(MIDI_SERVICE_UUID))) {
        BLEDeviceInfo info;
        info.name = device.getName().c_str();
        info.address = device.getAddress().toString().c_str();
        info.rssi = device.getRSSI();

        bleDevices.push_back(info);
        midiDeviceCount++;

        Serial.print("  🎹 DISPOSITIVO MIDI: ");
        Serial.print(info.name);
        Serial.print(" (");
        Serial.print(info.address);
        Serial.print(") RSSI: ");
        Serial.println(info.rssi);
      } else {
        // Dispositivo BLE, mas não é MIDI (ignorado)
        Serial.print("  ⏩ Ignorado (não-MIDI): ");
        Serial.println(device.getName().c_str());
      }
    }
  }

  pBLEScan->clearResults();
  bleScanning = false;
  displayNeedsUpdate = true;

  Serial.print("✅ Scan concluído: ");
  Serial.print(midiDeviceCount);
  Serial.println(" dispositivos MIDI encontrados");

  if (midiDeviceCount == 0) {
    Serial.println("⚠️ Nenhum dispositivo MIDI BLE encontrado!");
    Serial.println("   Certifique-se de que o dispositivo está em modo de pareamento");
    Serial.println("   e suporta MIDI over Bluetooth LE");
  }
}

bool connectToBLEDevice(String address) {
  if (!bleEnabled) {
    Serial.println("❌ BLE não está ativo - não é possível conectar");
    return false;
  }

  Serial.print("🔗 Tentando conectar a: ");
  Serial.println(address);

  BLEAddress bleAddress(address.c_str());

  pBLEClient = BLEDevice::createClient();
  pBLEClient->setClientCallbacks(new ClientCallbacks());

  Serial.println("   Estabelecendo conexão BLE...");
  if (!pBLEClient->connect(bleAddress)) {
    Serial.println("❌ Falha ao estabelecer conexão BLE");
    return false;
  }

  Serial.println("✅ Conexão BLE estabelecida!");
  Serial.println("   Procurando serviço MIDI...");

  // ✅ VALIDAÇÃO: Verificar se dispositivo possui serviço MIDI
  BLERemoteService* pRemoteService = pBLEClient->getService(BLEUUID(MIDI_SERVICE_UUID));
  if (pRemoteService == nullptr) {
    Serial.println("❌ ERRO: Dispositivo não possui serviço MIDI BLE!");
    Serial.println("   UUID esperado: " + String(MIDI_SERVICE_UUID));
    Serial.println("   Desconectando...");
    pBLEClient->disconnect();
    return false;
  }

  Serial.println("✅ Serviço MIDI encontrado!");
  Serial.println("   Procurando característica MIDI...");

  pRemoteCharacteristic = pRemoteService->getCharacteristic(BLEUUID(MIDI_CHARACTERISTIC_UUID));
  if (pRemoteCharacteristic == nullptr) {
    Serial.println("❌ ERRO: Característica MIDI não encontrada!");
    Serial.println("   UUID esperado: " + String(MIDI_CHARACTERISTIC_UUID));
    Serial.println("   Desconectando...");
    pBLEClient->disconnect();
    return false;
  }

  Serial.println("✅ Característica MIDI encontrada!");

  // Salvar informações do dispositivo conectado
  for (const auto& dev : bleDevices) {
    if (dev.address == address) {
      strncpy(bleDeviceName, dev.name.c_str(), 31);
      bleDeviceName[31] = '\0';

      strncpy(bleConfig.lastDeviceMAC, address.c_str(), 17);
      bleConfig.lastDeviceMAC[17] = '\0';

      strncpy(bleConfig.lastDeviceName, dev.name.c_str(), 31);
      bleConfig.lastDeviceName[31] = '\0';

      saveBLEConfig();
      break;
    }
  }

  bleClientConnected = true;
  displayNeedsUpdate = true;

  Serial.println("✅ ✅ ✅ DISPOSITIVO MIDI BLE CONECTADO COM SUCESSO! ✅ ✅ ✅");
  Serial.print("   Nome: ");
  Serial.println(bleDeviceName);
  Serial.print("   MAC: ");
  Serial.println(address);

  return true;
}

void disconnectBLEDevice() {
  if (pBLEClient && bleClientConnected) {
    Serial.println("🔌 Desconectando dispositivo BLE...");
    pBLEClient->disconnect();
    bleClientConnected = false;
    bleDeviceName[0] = '\0';
    displayNeedsUpdate = true;
    Serial.println("✅ Dispositivo BLE desconectado");
  } else {
    Serial.println("⚠️ Nenhum dispositivo BLE conectado");
  }
}

void tryAutoReconnectBLE() {
  if (!bleEnabled || bleClientConnected || !bleConfig.autoConnect) {
    return;
  }

  if (strlen(bleConfig.lastDeviceMAC) == 0) {
    return;
  }

  if (millis() - lastBLEReconnectAttempt < BLE_AUTO_RECONNECT_INTERVAL) {
    return;
  }

  lastBLEReconnectAttempt = millis();

  Serial.println("🔄 Tentando reconectar ao último dispositivo BLE...");
  Serial.print("   MAC: ");
  Serial.println(bleConfig.lastDeviceMAC);

  if (connectToBLEDevice(String(bleConfig.lastDeviceMAC))) {
    Serial.println("✅ Reconexão BLE bem-sucedida!");
  } else {
    Serial.println("❌ Falha na reconexão BLE - tentarei novamente em 10s");
  }
}

void sendMIDIBLE(uint8_t* midiData, size_t length) {
  if (!bleEnabled) return;

  uint8_t blePacket[length + 2];
  blePacket[0] = 0x80;
  blePacket[1] = 0x80;

  for (size_t i = 0; i < length; i++) {
    blePacket[i + 2] = midiData[i];
  }

  if (bleServerConnected && pCharacteristic) {
    pCharacteristic->setValue(blePacket, length + 2);
    pCharacteristic->notify();
  }

  if (bleClientConnected && pRemoteCharacteristic) {
    pRemoteCharacteristic->writeValue(blePacket, length + 2, false);
  }
}

// ============================================================================
// FUNÇÕES MIDI (Serial + BLE)
// ============================================================================

void sendProgramChange(uint8_t channel, uint8_t program) {
  if (channel < 1 || channel > 16 || program > 127) {
    Serial.println("❌ ERRO: Parâmetro PC inválido");
    Serial.print("   Canal: ");
    Serial.print(channel);
    Serial.print(" (válido: 1-16) | Programa: ");
    Serial.print(program);
    Serial.println(" (válido: 0-127)");
    return;
  }

  uint8_t midiMsg[2];
  midiMsg[0] = 0xC0 | (channel - 1);
  midiMsg[1] = program;

  MIDI_SERIAL.write(midiMsg, 2);
  MIDI_SERIAL.flush();

  sendMIDIBLE(midiMsg, 2);

  Serial.print("✓ PC enviado → Canal ");
  Serial.print(channel);
  Serial.print(", Programa ");
  Serial.println(program);
}

void sendControlChange(uint8_t channel, uint8_t control, uint8_t value) {
  if (channel < 1 || channel > 16 || control > 127 || value > 127) {
    Serial.println("❌ ERRO: Parâmetro CC inválido");
    Serial.print("   Canal: ");
    Serial.print(channel);
    Serial.print(" (válido: 1-16) | CC: ");
    Serial.print(control);
    Serial.print(" (válido: 0-127) | Valor: ");
    Serial.print(value);
    Serial.println(" (válido: 0-127)");
    return;
  }

  uint8_t midiMsg[3];
  midiMsg[0] = 0xB0 | (channel - 1);
  midiMsg[1] = control;
  midiMsg[2] = value;

  MIDI_SERIAL.write(midiMsg, 3);
  MIDI_SERIAL.flush();

  sendMIDIBLE(midiMsg, 3);

  Serial.print("✓ CC enviado → Canal ");
  Serial.print(channel);
  Serial.print(", CC");
  Serial.print(control);
  Serial.print(" = ");
  Serial.println(value);
}

void sendCyclicCC(ButtonConfig& config, int ccIndex) {
  CCConfig& cc = config.ccs[ccIndex];

  if (!cc.enabled || !cc.cyclicMode) return;

  uint8_t valueToSend;
  switch (cc.currentState) {
    case 0: valueToSend = cc.value1; break;
    case 1: valueToSend = cc.value2; break;
    case 2: valueToSend = cc.value3; break;
    default: valueToSend = cc.value1; cc.currentState = 0;
  }

  if (valueToSend <= 127) {
    uint8_t channelToUse = (cc.channel >= 1 && cc.channel <= 16) ? cc.channel : 1;
    sendControlChange(channelToUse, cc.cc, valueToSend);
    Serial.print("  [CÍCLICO] Estado ");
    Serial.print(cc.currentState);
    Serial.print(" → Valor ");
    Serial.println(valueToSend);
  }

  cc.currentState = (cc.currentState + 1) % 3;
}

void sendPressureCC(ButtonConfig& config, int ccIndex, bool pressed) {
  uint8_t valueToSend = pressed ? config.ccs[ccIndex].pressureMax : config.ccs[ccIndex].pressureMin;

  if (valueToSend <= 127) {
    uint8_t channelToUse = (config.ccs[ccIndex].channel >= 1 && config.ccs[ccIndex].channel <= 16) ? config.ccs[ccIndex].channel : 1;
    sendControlChange(channelToUse, config.ccs[ccIndex].cc, valueToSend);
    Serial.print("  [PRESSÃO] CC");
    Serial.print(config.ccs[ccIndex].cc);
    Serial.print(" = ");
    Serial.print(valueToSend);
    Serial.print(" (");
    Serial.print(pressed ? "Pressionado" : "Solto");
    Serial.println(")");
  }
}

void sendNormalCC(ButtonConfig& config, int ccIndex) {
  CCConfig& cc = config.ccs[ccIndex];

  if (!cc.enabled) return;

  uint8_t valueToSend;
  if (cc.toggleMode) {
    valueToSend = cc.toggleState ? cc.value2 : cc.value1;
    cc.toggleState = !cc.toggleState;
  } else {
    valueToSend = cc.value1;
  }

  if (valueToSend <= 127) {
    uint8_t channelToUse = (cc.channel >= 1 && cc.channel <= 16) ? cc.channel : 1;
    sendControlChange(channelToUse, cc.cc, valueToSend);
    Serial.print("  CC");
    Serial.print(cc.cc);
    Serial.print(" = ");
    Serial.print(valueToSend);
    Serial.print(" (");
    Serial.print(cc.toggleMode ? "Toggle" : "Único");
    Serial.println(")");
  }
}

void sendMIDI(int buttonIndex, bool pressed) {
  if (buttonIndex < 0 || buttonIndex >= NUM_BUTTONS) return;

  ButtonConfig config = currentBank->buttons[buttonIndex];

  Serial.println("\n=== ENVIO MIDI V5.1 BLE CORRIGIDO ===");
  Serial.print("Banco ");
  Serial.print(currentBankIndex == 0 ? "A" : "B");
  Serial.print(" - Botão ");
  Serial.print(buttonIndex + 1);
  Serial.print(" (");
  Serial.print(config.name);
  Serial.print(") - ");
  Serial.println(pressed ? "PRESSIONADO" : "SOLTO");

  // CC Extra (enviado ANTES do PC)
  if (config.ccExtraEnabled && config.ccExtraNumber <= 127 && config.ccExtraValue <= 127) {
    Serial.println("  [CC EXTRA] Enviando ANTES do PC...");
    sendControlChange(config.ccExtraChannel, config.ccExtraNumber, config.ccExtraValue);
  }

  if (pressed) {
    // ✅ PC1 - PRINCIPAL (verificação corrigida)
    if (config.pc1Enabled) {
      Serial.println("  [PC1 PRINCIPAL]");

      if (config.pc1ToggleMode) {
        // Modo Toggle PC1
        if (config.pc1ToggleState && config.pc2 >= 0 && config.pc2 <= 127) {
          Serial.print("    Toggle → Enviando PC2: ");
          Serial.println(config.pc2);
          sendProgramChange(config.pc1Channel, config.pc2);
          currentBank->buttons[buttonIndex].pc1ToggleState = false;
        } else if (config.pc1 >= 0 && config.pc1 <= 127) {
          Serial.print("    Toggle → Enviando PC1: ");
          Serial.println(config.pc1);
          sendProgramChange(config.pc1Channel, config.pc1);
          if (config.pc2 >= 0) currentBank->buttons[buttonIndex].pc1ToggleState = true;
        } else {
          Serial.println("    ⚠️ Valores PC1/PC2 inválidos (devem ser 0-127)");
        }
      } else {
        // Modo Único PC1
        if (config.pc1 >= 0 && config.pc1 <= 127) {
          Serial.print("    Único → Enviando PC1: ");
          Serial.println(config.pc1);
          sendProgramChange(config.pc1Channel, config.pc1);
        } else {
          Serial.println("    ⚠️ Valor PC1 inválido (deve ser 0-127)");
        }
      }
    } else {
      Serial.println("  [PC1] Desativado (pc1Enabled = false)");
    }

    // ✅ PC2 - SECUNDÁRIO (verificação corrigida)
    if (config.pc2Enabled) {
      Serial.println("  [PC2 SECUNDÁRIO]");

      if (config.pc2ToggleMode) {
        // Modo Toggle PC2
        if (config.pc2ToggleState && config.pc4 >= 0 && config.pc4 <= 127) {
          Serial.print("    Toggle → Enviando PC4: ");
          Serial.println(config.pc4);
          sendProgramChange(config.pc2Channel, config.pc4);
          currentBank->buttons[buttonIndex].pc2ToggleState = false;
        } else if (config.pc3 >= 0 && config.pc3 <= 127) {
          Serial.print("    Toggle → Enviando PC3: ");
          Serial.println(config.pc3);
          sendProgramChange(config.pc2Channel, config.pc3);
          if (config.pc4 >= 0) currentBank->buttons[buttonIndex].pc2ToggleState = true;
        } else {
          Serial.println("    ⚠️ Valores PC3/PC4 inválidos (devem ser 0-127)");
        }
      } else {
        // Modo Único PC2
        if (config.pc3 >= 0 && config.pc3 <= 127) {
          Serial.print("    Único → Enviando PC3: ");
          Serial.println(config.pc3);
          sendProgramChange(config.pc2Channel, config.pc3);
        } else {
          Serial.println("    ⚠️ Valor PC3 inválido (deve ser 0-127)");
        }
      }
    } else {
      Serial.println("  [PC2] Desativado (pc2Enabled = false)");
    }
  }

  // Control Changes
  Serial.println("  [CONTROL CHANGES]");
  for (int i = 0; i < 4; i++) {
    CCConfig& cc = config.ccs[i];

    if (cc.enabled && cc.cc <= 127) {
      Serial.print("    CC");
      Serial.print(i + 1);
      Serial.print(": ");

      if (cc.cyclicMode) {
        if (pressed) sendCyclicCC(config, i);
      } else if (cc.pressureMode) {
        sendPressureCC(config, i, pressed);
      } else {
        if (pressed) sendNormalCC(config, i);
      }
    } else {
      if (!cc.enabled) {
        Serial.print("    CC");
        Serial.print(i + 1);
        Serial.println(": Desativado");
      }
    }
  }

  Serial.println("==================================\n");

  // ✅ SALVAR após envio (preserva toggle states)
  saveCurrentBank();
}

// ============================================================================
// FUNÇÕES DE DISPLAY
// ============================================================================

void initializeDisplay() {
  SPI_DISPLAY.begin(TFT_SCLK, -1, TFT_MOSI, TFT_CS);
  tft.setSPISpeed(24000000);
  tft.init(SCREEN_HEIGHT, SCREEN_WIDTH);
  tft.setRotation(3);
  tft.fillScreen(ST77XX_BLACK);
  tft.setTextWrap(false);
  Serial.println("✅ Display ST7789 inicializado - 320x170");
}

void drawButtonDisplay(int buttonIndex) {
  if (buttonIndex < 0 || buttonIndex >= NUM_BUTTONS) return;

  ButtonConfig config = currentBank->buttons[buttonIndex];

  tft.fillScreen(ST77XX_BLACK);
  drawBankIndicator();
  drawCentralButton(config, buttonIndex);
  drawAllPeripheralButtons(buttonIndex);
}

void drawBankIndicator() {
  tft.setTextSize(2);
  tft.setTextColor(currentBankIndex == 0 ? ST77XX_GREEN : ST77XX_RED);
  tft.setCursor(SCREEN_WIDTH - 20, 40);
  tft.print(currentBankIndex == 0 ? "A" : "B");
}

void drawCentralButton(ButtonConfig& config, int buttonIndex) {
  int centerX = SCREEN_WIDTH / 2;
  int centerY = SCREEN_HEIGHT / 2;

  uint16_t buttonColor = getColorFromHex(config.color);
  tft.fillRoundRect(centerX - 100, centerY - 25, 200, 50, 10, ST77XX_DARKGRAY);
  tft.drawRoundRect(centerX - 100, centerY - 25, 200, 50, 10, buttonColor);

  tft.setTextSize(3);
  tft.setTextColor(ST77XX_WHITE);

  int textLen = strlen(config.name);
  int textWidth = textLen * 18;
  int textX = centerX - (textWidth / 2);
  int textY = centerY - 12;

  tft.setCursor(textX, textY);
  tft.print(config.name);

  int bleIconX = SCREEN_WIDTH - 20;
  int bleIconY = 130;
  int bleIconRadius = 6;

  if (bleEnabled && (bleServerConnected || bleClientConnected)) {
    tft.fillCircle(bleIconX, bleIconY, bleIconRadius, ST77XX_CYAN);
    tft.drawCircle(bleIconX, bleIconY, bleIconRadius, ST77XX_WHITE);

    tft.setTextSize(1);
    tft.setTextColor(ST77XX_CYAN);

    String deviceText = String(bleDeviceName);
    if (deviceText.length() > 14) {
      deviceText = deviceText.substring(0, 11) + "...";
    }

    int deviceTextWidth = deviceText.length() * 6;
    int deviceTextX = SCREEN_WIDTH - 200;

    tft.setCursor(deviceTextX, 130);
    tft.print("BLE:");
    tft.print(deviceText);
  } else if (bleEnabled && bleScanning) {
    if (millis() % 1000 < 500) {
      tft.fillCircle(bleIconX, bleIconY, bleIconRadius, ST77XX_YELLOW);
      tft.drawCircle(bleIconX, bleIconY, bleIconRadius, ST77XX_WHITE);
    }

    tft.setTextSize(1);
    tft.setTextColor(ST77XX_YELLOW);
    tft.setCursor(SCREEN_WIDTH - 80, 50);
    tft.print("Buscando...");
  } else if (bleEnabled) {
    tft.fillCircle(bleIconX, bleIconY, bleIconRadius, ST77XX_DARKGRAY);
    tft.drawCircle(bleIconX, bleIconY, bleIconRadius, ST77XX_LIGHTGRAY);

    tft.setTextSize(1);
    tft.setTextColor(ST77XX_DARKGRAY);
    tft.setCursor(SCREEN_WIDTH - 80, 50);
    tft.print("Desconectado");
  }
}

void drawAllPeripheralButtons(int currentButtonIndex) {
#if NUM_BUTTONS == 4
  drawPeripheralButton(0, 5, 135, (currentButtonIndex == 0));
  drawPeripheralButton(1, 110, 135, (currentButtonIndex == 1));
  drawPeripheralButton(2, 5, 152, (currentButtonIndex == 2));
  drawPeripheralButton(3, 110, 152, (currentButtonIndex == 3));
#elif NUM_BUTTONS == 5
  drawPeripheralButton(0, 5, 10, (currentButtonIndex == 0));
  drawPeripheralButton(1, 215, 10, (currentButtonIndex == 1));
  drawPeripheralButton(2, 5, 152, (currentButtonIndex == 2));
  drawPeripheralButton(3, 110, 152, (currentButtonIndex == 3));
  drawPeripheralButton(4, 215, 152, (currentButtonIndex == 4));
#elif NUM_BUTTONS == 6
  drawPeripheralButton(0, 5, 10, (currentButtonIndex == 0));
  drawPeripheralButton(1, 110, 10, (currentButtonIndex == 1));
  drawPeripheralButton(2, 215, 10, (currentButtonIndex == 2));
  drawPeripheralButton(3, 5, 152, (currentButtonIndex == 3));
  drawPeripheralButton(4, 110, 152, (currentButtonIndex == 4));
  drawPeripheralButton(5, 215, 152, (currentButtonIndex == 5));
#else
  float angleStep = 2 * PI / NUM_BUTTONS;
  int radius = 60;
  int centerX = SCREEN_WIDTH / 2;
  int centerY = SCREEN_HEIGHT / 2;

  for (int i = 0; i < NUM_BUTTONS; i++) {
    if (i != currentButtonIndex) {
      float angle = i * angleStep - (PI / 2);
      int x = centerX + radius * cos(angle) - 50;
      int y = centerY + radius * sin(angle) - 9;
      drawPeripheralButton(i, x, y, false);
    }
  }
#endif
}

void drawPeripheralButton(int buttonIndex, int x, int y, bool isSelected) {
  if (buttonIndex < 0 || buttonIndex >= NUM_BUTTONS) return;

  ButtonConfig config = currentBank->buttons[buttonIndex];
  uint16_t buttonColor = getColorFromHex(config.color);

  int width = 100;
  int height = 18;

  if (x + width > SCREEN_WIDTH) x = SCREEN_WIDTH - width - 2;
  if (y + height > SCREEN_HEIGHT) y = SCREEN_HEIGHT - height - 2;
  if (x < 0) x = 2;
  if (y < 0) y = 2;

  if (isSelected) {
    tft.fillRoundRect(x, y, width, height, 3, buttonColor);
    tft.setTextColor(ST77XX_BLACK);
  } else {
    tft.fillRoundRect(x, y, width, height, 3, ST77XX_DARKGRAY);
    tft.drawRoundRect(x, y, width, height, 3, buttonColor);
    tft.setTextColor(ST77XX_WHITE);
  }

  tft.setTextSize(1);
  tft.setCursor(x + 3, y + 5);

  String displayText = String(buttonIndex + 1) + "-" + String(config.name);
  if (displayText.length() > 14) {
    displayText = displayText.substring(0, 14);
  }

  tft.print(displayText);
}

uint16_t getColorFromHex(uint32_t hexColor) {
  uint8_t r = (hexColor >> 16) & 0xFF;
  uint8_t g = (hexColor >> 8) & 0xFF;
  uint8_t b = hexColor & 0xFF;
  return ((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3);
}

void showSplashScreen() {
  tft.fillScreen(ST77XX_BLUE);
  tft.setTextColor(ST77XX_WHITE);
  tft.setTextSize(2);
  tft.setCursor(40, 10);
  tft.println("MIDI CONTROLLER");
  tft.setCursor(130, 35);
  tft.println("W&R");

  tft.setTextSize(1);
  tft.setCursor(10, 65);
  tft.println("Rede: W&R-MIDI-CONFIG");
  tft.setCursor(10, 85);
  tft.println("IP: 192.168.4.1");

  tft.setTextColor(ST77XX_GREEN);
  tft.setCursor(10, 105);
  tft.print("Banco: ");
  tft.println(currentBankIndex == 0 ? "A" : "B");

  tft.setTextColor(ST77XX_CYAN);
  tft.setCursor(10, 125);
  tft.print("v5.1 BLE - Dual PC");

  tft.setTextColor(ST77XX_YELLOW);
  tft.setCursor(10, 145);
  tft.print("Botoes: ");
  tft.print(NUM_BUTTONS);

  if (bleEnabled) {
    tft.print(" | BLE: ON");
  } else {
    tft.print(" | BLE: OFF");
  }

  delay(3000);
  displayNeedsUpdate = true;
}

void showBankSwitchFeedback() {
  tft.fillScreen(ST77XX_BANK_BLUE);
  tft.setTextColor(ST77XX_WHITE);
  tft.setTextSize(3);
  tft.setCursor(100, 60);
  tft.print("BANCO");
  tft.setCursor(140, 100);
  tft.print(currentBankIndex == 0 ? "A" : "B");
  delay(1000);
  displayNeedsUpdate = true;
}

void showBLEScanScreen() {
  tft.fillScreen(ST77XX_BLACK);

  tft.setTextSize(2);
  tft.setTextColor(ST77XX_CYAN);
  tft.setCursor(70, 10);
  tft.print("BUSCA BLE");

  if (bleScanning) {
    tft.setTextSize(1);
    tft.setTextColor(ST77XX_YELLOW);
    tft.setCursor(100, 40);
    tft.print("Buscando...");

    for (int i = 0; i < 3; i++) {
      int dotX = 140 + (i * 15);
      if ((millis() / 500) % 3 == i) {
        tft.fillCircle(dotX, 55, 3, ST77XX_YELLOW);
      } else {
        tft.drawCircle(dotX, 55, 3, ST77XX_DARKGRAY);
      }
    }
  } else if (bleDevices.size() == 0) {
    tft.setTextSize(1);
    tft.setTextColor(ST77XX_RED);
    tft.setCursor(40, 40);
    tft.print("Nenhum dispositivo");
    tft.setCursor(60, 55);
    tft.print("MIDI encontrado");
  } else {
    tft.setTextSize(1);
    tft.setTextColor(ST77XX_WHITE);
    tft.setCursor(10, 40);
    tft.print("MIDI encontrados: ");
    tft.print(bleDevices.size());

    int startIndex = max(0, bleScanSelectedIndex - 1);
    int endIndex = min((int)bleDevices.size(), startIndex + 3);

    for (int i = startIndex; i < endIndex; i++) {
      int yPos = 60 + ((i - startIndex) * 30);

      if (i == bleScanSelectedIndex) {
        tft.fillRoundRect(5, yPos - 2, 310, 25, 3, ST77XX_CYAN);
        tft.setTextColor(ST77XX_BLACK);
      } else {
        tft.drawRoundRect(5, yPos - 2, 310, 25, 3, ST77XX_DARKGRAY);
        tft.setTextColor(ST77XX_WHITE);
      }

      tft.setCursor(10, yPos + 2);
      String name = bleDevices[i].name;
      if (name.length() > 20) {
        name = name.substring(0, 17) + "...";
      }
      tft.print(name);

      tft.setCursor(10, yPos + 12);
      tft.print("RSSI: ");
      tft.print(bleDevices[i].rssi);
      tft.print(" dBm");
    }
  }

  tft.setTextSize(1);
  tft.setTextColor(ST77XX_LIGHTGRAY);
  tft.setCursor(10, 150);
  tft.print("B2:^ B3:v B4:Conectar B5:Sair");
}

// ============================================================================
// FUNÇÕES DE LEDs
// ============================================================================

void initializeNeopixel() {
  pixels.begin();
  pixels.show();
  pixels.setBrightness(80);
  Serial.println("✅ LEDs Neopixel inicializados");
}

void updateLEDsForCurrentBank() {
  for (int i = 0; i < NUM_BUTTONS; i++) {
    pixels.setPixelColor(i, pixels.Color(0, 0, 0));
  }

  if (currentDisplayButton >= 0 && currentDisplayButton < NUM_BUTTONS) {
    uint32_t color = currentBank->buttons[currentDisplayButton].color;
    uint8_t r = ((color >> 16) & 0xFF) / 3;
    uint8_t g = ((color >> 8) & 0xFF) / 3;
    uint8_t b = (color & 0xFF) / 3;
    pixels.setPixelColor(currentDisplayButton, pixels.Color(r, g, b));
  }

  pixels.show();
}

void updateLED(int buttonIndex, bool pressed) {
  if (buttonIndex < 0 || buttonIndex >= NUM_BUTTONS) return;

  if (pressed) {
    uint32_t color = currentBank->buttons[buttonIndex].color;
    uint8_t r = (color >> 16) & 0xFF;
    uint8_t g = (color >> 8) & 0xFF;
    uint8_t b = color & 0xFF;
    pixels.setPixelColor(buttonIndex, pixels.Color(r, g, b));
  } else {
    updateLEDsForCurrentBank();
  }
  pixels.show();
}

void updateAllLEDsWithColors() {
  for (int i = 0; i < NUM_BUTTONS; i++) {
    uint32_t color = currentBank->buttons[i].color;
    uint8_t r = (color >> 16) & 0xFF;
    uint8_t g = (color >> 8) & 0xFF;
    uint8_t b = color & 0xFF;
    pixels.setPixelColor(i, pixels.Color(r, g, b));
  }
  pixels.show();
  Serial.println("✅ Todos LEDs atualizados com cores do banco");
}

void blinkLEDBlue(int buttonIndex, int times) {
  for (int i = 0; i < times; i++) {
    pixels.setPixelColor(buttonIndex, pixels.Color(0, 0, 255));
    pixels.show();
    delay(100);
    pixels.setPixelColor(buttonIndex, pixels.Color(0, 0, 0));
    pixels.show();
    delay(100);
  }
  updateLEDsForCurrentBank();
}

// ============================================================================
// FUNÇÕES DE BOTÕES E BANCOS
// ============================================================================

void checkButtons() {
  for (int i = 0; i < NUM_BUTTONS; i++) {
    bool reading = digitalRead(buttonPins[i]) == LOW;

    if (reading != lastButtonStates[i]) {
      lastDebounceTime[i] = millis();
    }

    if ((millis() - lastDebounceTime[i]) > debounceDelay) {
      if (reading != buttonStates[i]) {
        buttonStates[i] = reading;

        if (buttonStates[i]) {
          buttonPressStartTime[i] = millis();

          if (!bleScanMode) {
            updateLED(i, true);
            sendMIDI(i, true);
            currentDisplayButton = i;
            updateLEDsForCurrentBank();
            displayNeedsUpdate = true;
          }
        } else {
          if (!bleScanMode) {
            sendMIDI(i, false);
            updateLEDsForCurrentBank();
          }
        }
      }
    }
    lastButtonStates[i] = reading;
  }
}

void checkBLEScanMode() {
  if (bleScanMode) {
    if (buttonStates[1] && (millis() - buttonPressStartTime[1]) > debounceDelay) {
      if (bleScanSelectedIndex > 0) {
        bleScanSelectedIndex--;
        displayNeedsUpdate = true;
      }
      delay(200);
    }

    if (buttonStates[2] && (millis() - buttonPressStartTime[2]) > debounceDelay) {
      if (bleScanSelectedIndex < (int)bleDevices.size() - 1) {
        bleScanSelectedIndex++;
        displayNeedsUpdate = true;
      }
      delay(200);
    }

    if (buttonStates[3] && (millis() - buttonPressStartTime[3]) > debounceDelay) {
      if (bleDevices.size() > 0 && bleScanSelectedIndex < (int)bleDevices.size()) {
        String selectedMAC = bleDevices[bleScanSelectedIndex].address;

        tft.fillScreen(ST77XX_BLACK);
        tft.setTextSize(2);
        tft.setTextColor(ST77XX_YELLOW);
        tft.setCursor(60, 70);
        tft.print("CONECTANDO...");

        if (connectToBLEDevice(selectedMAC)) {
          tft.fillScreen(ST77XX_BLACK);
          tft.setTextColor(ST77XX_GREEN);
          tft.setCursor(70, 70);
          tft.print("CONECTADO!");
          delay(1500);
        } else {
          tft.fillScreen(ST77XX_BLACK);
          tft.setTextColor(ST77XX_RED);
          tft.setCursor(90, 70);
          tft.print("FALHA!");
          delay(1500);
        }

        bleScanMode = false;
        displayNeedsUpdate = true;
      }
      delay(200);
    }

    if (buttonStates[4] && (millis() - buttonPressStartTime[4]) > debounceDelay) {
      bleScanMode = false;
      displayNeedsUpdate = true;
      delay(200);
    }

    return;
  }

  if (buttonStates[0]) {
    unsigned long holdTime = millis() - buttonPressStartTime[0];

    if (holdTime >= BUTTON1_SCAN_HOLD_TIME && !bleScanMode) {
      Serial.println("🔍 Entrando em modo de busca BLE (Botão 1 segurado por 3s)...");

      blinkLEDBlue(0, 3);

      if (!bleEnabled) {
        enableBLE();
      }

      scanBLEDevices();
      bleScanMode = true;
      bleScanSelectedIndex = 0;
      displayNeedsUpdate = true;
    }
  }
}

void checkBankSwitch() {
  static bool bankSwitchExecuted = false;
  int bankSwitchButton = BANK_SWITCH_BUTTON;

  if (buttonStates[bankSwitchButton]) {
    unsigned long holdTime = millis() - buttonPressStartTime[bankSwitchButton];

    if (holdTime >= bankSwitchHoldTime && !bankSwitchExecuted) {
      switchBank();
      bankSwitchExecuted = true;

      for (int i = 0; i < 3; i++) {
        pixels.setPixelColor(bankSwitchButton, pixels.Color(255, 255, 255));
        pixels.show();
        delay(80);
        updateLED(bankSwitchButton, false);
        delay(80);
      }

      updateLEDsForCurrentBank();
    }
  } else {
    bankSwitchExecuted = false;
  }
}

void switchBank() {
  if (currentBankIndex == 0) {
    currentBankIndex = 1;
    currentBank = &bankB;
  } else {
    currentBankIndex = 0;
    currentBank = &bankA;
  }

  displayNeedsUpdate = true;
  updateLEDsForCurrentBank();

  Serial.print("🔄 Banco alterado para: ");
  Serial.println(currentBankIndex == 0 ? "A" : "B");

  // ✅ SALVAR índice do banco atual
  preferences.putUChar("currentBank", currentBankIndex);
  Serial.println("✅ Índice do banco salvo na EEPROM");

  showBankSwitchFeedback();
}

// ============================================================================
// FUNÇÕES DE CONFIGURAÇÃO (LOAD/SAVE)
// ============================================================================

void loadBanks() {
  Serial.println("\n=== CARREGANDO CONFIGURAÇÕES V5.1 BLE CORRIGIDO ===");

  currentBankIndex = preferences.getUChar("currentBank", 0);
  Serial.print("📌 Banco ativo salvo: ");
  Serial.println(currentBankIndex == 0 ? "A" : "B");

  size_t bankASize = preferences.getBytesLength("bankA");
  Serial.print("📊 Tamanho esperado da struct: ");
  Serial.print(sizeof(BankConfig));
  Serial.println(" bytes");
  Serial.print("📊 Tamanho salvo Banco A: ");
  Serial.print(bankASize);
  Serial.println(" bytes");

  if (bankASize == sizeof(BankConfig)) {
    preferences.getBytes("bankA", &bankA, sizeof(BankConfig));
    Serial.println("✅ Banco A carregado da EEPROM");
  } else {
    Serial.println("⚠️ Banco A: Tamanho incompatível - restaurando padrão");
    setDefaultBankA();
    saveBankToPreferences(bankA, "bankA");
  }

  size_t bankBSize = preferences.getBytesLength("bankB");
  Serial.print("📊 Tamanho salvo Banco B: ");
  Serial.print(bankBSize);
  Serial.println(" bytes");

  if (bankBSize == sizeof(BankConfig)) {
    preferences.getBytes("bankB", &bankB, sizeof(BankConfig));
    Serial.println("✅ Banco B carregado da EEPROM");
  } else {
    Serial.println("⚠️ Banco B: Tamanho incompatível - restaurando padrão");
    setDefaultBankB();
    saveBankToPreferences(bankB, "bankB");
  }

  currentBank = (currentBankIndex == 0) ? &bankA : &bankB;

  Serial.println("=== CARREGAMENTO CONCLUÍDO ===\n");
}

void saveBankToPreferences(BankConfig& bank, const char* key) {
  Serial.print("💾 Salvando ");
  Serial.print(key);
  Serial.println(" na EEPROM...");

  size_t bytesWritten = preferences.putBytes(key, &bank, sizeof(BankConfig));

  Serial.print("   Bytes escritos: ");
  Serial.print(bytesWritten);
  Serial.print(" / ");
  Serial.println(sizeof(BankConfig));

  if (bytesWritten == sizeof(BankConfig)) {
    Serial.print("✅ ");
    Serial.print(key);
    Serial.println(" salvo com sucesso!");
  } else {
    Serial.print("❌ ERRO ao salvar ");
    Serial.print(key);
    Serial.println(" - bytes escritos não correspondem!");
  }
}

void saveCurrentBank() {
  Serial.println("💾 Salvando banco atual...");

  if (currentBankIndex == 0) {
    saveBankToPreferences(bankA, "bankA");
  } else {
    saveBankToPreferences(bankB, "bankB");
  }

  preferences.putUChar("currentBank", currentBankIndex);
  Serial.println("✅ Banco atual salvo na EEPROM");
}

void setDefaultBankA() {
  Serial.println("⚙️ Configurando Banco A (padrão)...");

  strncpy(bankA.bankName, "BANCO A", 19);
  bankA.bankColor = 0x0000FF;

#if NUM_BUTTONS == 4
  const char* defaultNames[NUM_BUTTONS] = { "CLEAN", "DRIVE", "LEAD", "FX" };
  const uint32_t defaultColors[NUM_BUTTONS] = { 0xFF6B6B, 0x4ECDC4, 0x45B7D1, 0x96CEB4 };
#elif NUM_BUTTONS == 5
  const char* defaultNames[NUM_BUTTONS] = { "CLEAN", "DRIVE", "LEAD", "DELAY", "REVERB" };
  const uint32_t defaultColors[NUM_BUTTONS] = { 0xFF6B6B, 0x4ECDC4, 0x45B7D1, 0x96CEB4, 0xFFEAA7 };
#elif NUM_BUTTONS == 6
  const char* defaultNames[NUM_BUTTONS] = { "CLEAN", "DRIVE", "LEAD", "DELAY", "REVERB", "CHORUS" };
  const uint32_t defaultColors[NUM_BUTTONS] = { 0xFF6B6B, 0x4ECDC4, 0x45B7D1, 0x96CEB4, 0xFFEAA7, 0xDDA0DD };
#else
  const char* defaultNames[NUM_BUTTONS] = { "CLEAN", "DRIVE", "LEAD", "DELAY", "REVERB", "CHORUS", "PHASER", "FILTER" };
  const uint32_t defaultColors[NUM_BUTTONS] = { 0xFF6B6B, 0x4ECDC4, 0x45B7D1, 0x96CEB4, 0xFFEAA7, 0xDDA0DD, 0x98D8C8, 0xF7DC6F };
#endif

  for (int i = 0; i < NUM_BUTTONS; i++) {
    strncpy(bankA.buttons[i].name, defaultNames[i], 19);
    bankA.buttons[i].color = defaultColors[i];

    // PC1 - PRINCIPAL
    bankA.buttons[i].pc1Enabled = true;
    bankA.buttons[i].pc1Channel = 1;
    bankA.buttons[i].pc1 = i;
    bankA.buttons[i].pc2 = -1;
    bankA.buttons[i].pc1ToggleState = false;
    bankA.buttons[i].pc1ToggleMode = false;

    // PC2 - SECUNDÁRIO
    bankA.buttons[i].pc2Enabled = false;
    bankA.buttons[i].pc2Channel = 2;
    bankA.buttons[i].pc3 = 10 + i;
    bankA.buttons[i].pc4 = -1;
    bankA.buttons[i].pc2ToggleState = false;
    bankA.buttons[i].pc2ToggleMode = false;

    // CC Extra
    bankA.buttons[i].ccExtraEnabled = false;
    bankA.buttons[i].ccExtraNumber = 0;
    bankA.buttons[i].ccExtraValue = 0;
    bankA.buttons[i].ccExtraChannel = 1;

    // CCs
    bankA.buttons[i].ccs[0] = { true, 1, 0, 127, 64, 0, false, 1, true, false, false, 127, 0 };
    bankA.buttons[i].ccs[1] = { false, 2, 0, 127, 64, 0, false, 2, true, false, false, 127, 0 };
    bankA.buttons[i].ccs[2] = { false, 3, 0, 127, 64, 0, false, 3, true, false, false, 127, 0 };
    bankA.buttons[i].ccs[3] = { true, 4, 0, 64, 127, 0, true, 1, false, false, false, 127, 0 };
  }

  Serial.println("✅ Banco A configurado com valores padrão");
}

void setDefaultBankB() {
  Serial.println("⚙️ Configurando Banco B (padrão)...");

  strncpy(bankB.bankName, "BANCO B", 19);
  bankB.bankColor = 0xFF0000;

#if NUM_BUTTONS == 4
  const char* defaultNames[NUM_BUTTONS] = { "RHYTHM", "BASS", "PAD", "ARP" };
  const uint32_t defaultColors[NUM_BUTTONS] = { 0xFF4444, 0x44FF44, 0x4444FF, 0xFFFF44 };
#elif NUM_BUTTONS == 5
  const char* defaultNames[NUM_BUTTONS] = { "RHYTHM", "BASS", "PAD", "ARP", "SEQ" };
  const uint32_t defaultColors[NUM_BUTTONS] = { 0xFF4444, 0x44FF44, 0x4444FF, 0xFFFF44, 0xFF44FF };
#elif NUM_BUTTONS == 6
  const char* defaultNames[NUM_BUTTONS] = { "RHYTHM", "BASS", "PAD", "ARP", "SEQ", "MASTER" };
  const uint32_t defaultColors[NUM_BUTTONS] = { 0xFF4444, 0x44FF44, 0x4444FF, 0xFFFF44, 0xFF44FF, 0x44FFFF };
#else
  const char* defaultNames[NUM_BUTTONS] = { "RHYTHM", "BASS", "PAD", "ARP", "SEQ", "MASTER", "SYNTH", "DRUM" };
  const uint32_t defaultColors[NUM_BUTTONS] = { 0xFF4444, 0x44FF44, 0x4444FF, 0xFFFF44, 0xFF44FF, 0x44FFFF, 0xAAAAAA, 0xFF8844 };
#endif

  for (int i = 0; i < NUM_BUTTONS; i++) {
    strncpy(bankB.buttons[i].name, defaultNames[i], 19);
    bankB.buttons[i].color = defaultColors[i];

    // PC1 - PRINCIPAL
    bankB.buttons[i].pc1Enabled = true;
    bankB.buttons[i].pc1Channel = 1;
    bankB.buttons[i].pc1 = 10 + i;
    bankB.buttons[i].pc2 = -1;
    bankB.buttons[i].pc1ToggleState = false;
    bankB.buttons[i].pc1ToggleMode = false;

    // PC2 - SECUNDÁRIO
    bankB.buttons[i].pc2Enabled = true;
    bankB.buttons[i].pc2Channel = 3;
    bankB.buttons[i].pc3 = 20 + i;
    bankB.buttons[i].pc4 = -1;
    bankB.buttons[i].pc2ToggleState = false;
    bankB.buttons[i].pc2ToggleMode = false;

    // CC Extra
    bankB.buttons[i].ccExtraEnabled = false;
    bankB.buttons[i].ccExtraNumber = 7;
    bankB.buttons[i].ccExtraValue = 100;
    bankB.buttons[i].ccExtraChannel = 1;

    // CCs
    bankB.buttons[i].ccs[0] = { true, 7, 0, 127, 64, 0, false, 1, true, false, false, 127, 0 };
    bankB.buttons[i].ccs[1] = { true, 10, 0, 127, 64, 0, false, 1, true, false, false, 127, 0 };
    bankB.buttons[i].ccs[2] = { false, 11, 0, 127, 64, 0, false, 1, true, false, false, 127, 0 };
    bankB.buttons[i].ccs[3] = { true, 12, 0, 64, 127, 0, true, 1, false, false, false, 127, 0 };
  }

  Serial.println("✅ Banco B configurado com valores padrão");
}

// ============================================================================
// PARSING JSON
// ============================================================================

bool parseBankJSON(String json, BankConfig& bank) {
  Serial.println("📝 Processando JSON do banco V5.1 BLE...");
  bool allSuccess = true;

  for (int i = 0; i < NUM_BUTTONS; i++) {
    String searchPattern = "\"index\":" + String(i);
    int startIndex = json.indexOf(searchPattern);

    if (startIndex == -1) {
      Serial.print("⚠️ Botão ");
      Serial.print(i);
      Serial.println(" não encontrado no JSON");
      allSuccess = false;
      continue;
    }

    // Nome
    int nameStart = json.indexOf("\"name\":\"", startIndex);
    if (nameStart != -1) {
      nameStart += 8;
      int nameEnd = json.indexOf("\"", nameStart);
      if (nameEnd != -1) {
        String name = json.substring(nameStart, nameEnd);
        if (name.length() >= 20) name = name.substring(0, 19);
        strncpy(bank.buttons[i].name, name.c_str(), 19);
        bank.buttons[i].name[19] = '\0';
      }
    }

    // Cor
    int colorStart = json.indexOf("\"color\":", startIndex);
    if (colorStart != -1) {
      colorStart += 8;
      int colorEnd = json.indexOf(",", colorStart);
      if (colorEnd != -1) {
        bank.buttons[i].color = json.substring(colorStart, colorEnd).toInt();
      }
    }

    // ✅ PC1 - PRINCIPAL
    int pc1EnabledStart = json.indexOf("\"pc1Enabled\":", startIndex);
    if (pc1EnabledStart != -1) {
      pc1EnabledStart += 13;
      int pc1EnabledEnd = json.indexOf(",", pc1EnabledStart);
      if (pc1EnabledEnd == -1) pc1EnabledEnd = json.indexOf("}", pc1EnabledStart);
      if (pc1EnabledEnd != -1) {
        String value = json.substring(pc1EnabledStart, pc1EnabledEnd);
        value.trim();
        bank.buttons[i].pc1Enabled = (value == "true");
      }
    }

    int pc1ChannelStart = json.indexOf("\"pc1Channel\":", startIndex);
    if (pc1ChannelStart != -1) {
      pc1ChannelStart += 13;
      int pc1ChannelEnd = json.indexOf(",", pc1ChannelStart);
      if (pc1ChannelEnd != -1) {
        bank.buttons[i].pc1Channel = json.substring(pc1ChannelStart, pc1ChannelEnd).toInt();
      }
    }

    int pc1Start = json.indexOf("\"pc1\":", startIndex);
    if (pc1Start != -1) {
      pc1Start += 6;
      int pc1End = json.indexOf(",", pc1Start);
      if (pc1End != -1) {
        String pc1Str = json.substring(pc1Start, pc1End);
        pc1Str.trim();
        bank.buttons[i].pc1 = (pc1Str != "null") ? pc1Str.toInt() : -1;
      }
    }

    int pc2Start = json.indexOf("\"pc2\":", startIndex);
    if (pc2Start != -1) {
      pc2Start += 6;
      int pc2End = json.indexOf(",", pc2Start);
      if (pc2End != -1) {
        String pc2Str = json.substring(pc2Start, pc2End);
        pc2Str.trim();
        bank.buttons[i].pc2 = (pc2Str != "null") ? pc2Str.toInt() : -1;
      }
    }

    int pc1ToggleModeStart = json.indexOf("\"pc1ToggleMode\":", startIndex);
    if (pc1ToggleModeStart != -1) {
      pc1ToggleModeStart += 16;
      int pc1ToggleModeEnd = json.indexOf(",", pc1ToggleModeStart);
      if (pc1ToggleModeEnd == -1) pc1ToggleModeEnd = json.indexOf("}", pc1ToggleModeStart);
      if (pc1ToggleModeEnd != -1) {
        String value = json.substring(pc1ToggleModeStart, pc1ToggleModeEnd);
        value.trim();
        bank.buttons[i].pc1ToggleMode = (value == "true");
      }
    }

    // ✅ PC2 - SECUNDÁRIO
    int pc2EnabledStart = json.indexOf("\"pc2Enabled\":", startIndex);
    if (pc2EnabledStart != -1) {
      pc2EnabledStart += 13;
      int pc2EnabledEnd = json.indexOf(",", pc2EnabledStart);
      if (pc2EnabledEnd == -1) pc2EnabledEnd = json.indexOf("}", pc2EnabledStart);
      if (pc2EnabledEnd != -1) {
        String value = json.substring(pc2EnabledStart, pc2EnabledEnd);
        value.trim();
        bank.buttons[i].pc2Enabled = (value == "true");
      }
    }

    int pc2ChannelStart = json.indexOf("\"pc2Channel\":", startIndex);
    if (pc2ChannelStart != -1) {
      pc2ChannelStart += 13;
      int pc2ChannelEnd = json.indexOf(",", pc2ChannelStart);
      if (pc2ChannelEnd != -1) {
        bank.buttons[i].pc2Channel = json.substring(pc2ChannelStart, pc2ChannelEnd).toInt();
      }
    }

    int pc3Start = json.indexOf("\"pc3\":", startIndex);
    if (pc3Start != -1) {
      pc3Start += 6;
      int pc3End = json.indexOf(",", pc3Start);
      if (pc3End != -1) {
        String pc3Str = json.substring(pc3Start, pc3End);
        pc3Str.trim();
        bank.buttons[i].pc3 = (pc3Str != "null") ? pc3Str.toInt() : -1;
      }
    }

    int pc4Start = json.indexOf("\"pc4\":", startIndex);
    if (pc4Start != -1) {
      pc4Start += 6;
      int pc4End = json.indexOf(",", pc4Start);
      if (pc4End != -1) {
        String pc4Str = json.substring(pc4Start, pc4End);
        pc4Str.trim();
        bank.buttons[i].pc4 = (pc4Str != "null") ? pc4Str.toInt() : -1;
      }
    }

    int pc2ToggleModeStart = json.indexOf("\"pc2ToggleMode\":", startIndex);
    if (pc2ToggleModeStart != -1) {
      pc2ToggleModeStart += 16;
      int pc2ToggleModeEnd = json.indexOf(",", pc2ToggleModeStart);
      if (pc2ToggleModeEnd == -1) pc2ToggleModeEnd = json.indexOf("}", pc2ToggleModeStart);
      if (pc2ToggleModeEnd != -1) {
        String value = json.substring(pc2ToggleModeStart, pc2ToggleModeEnd);
        value.trim();
        bank.buttons[i].pc2ToggleMode = (value == "true");
      }
    }

    // CC Extra
    int ccExtraEnabledStart = json.indexOf("\"ccExtraEnabled\":", startIndex);
    if (ccExtraEnabledStart != -1) {
      ccExtraEnabledStart += 17;
      int ccExtraEnabledEnd = json.indexOf(",", ccExtraEnabledStart);
      if (ccExtraEnabledEnd == -1) ccExtraEnabledEnd = json.indexOf("}", ccExtraEnabledStart);
      if (ccExtraEnabledEnd != -1) {
        String value = json.substring(ccExtraEnabledStart, ccExtraEnabledEnd);
        value.trim();
        bank.buttons[i].ccExtraEnabled = (value == "true");
      }
    }

    int ccExtraNumberStart = json.indexOf("\"ccExtraNumber\":", startIndex);
    if (ccExtraNumberStart != -1) {
      ccExtraNumberStart += 16;
      int ccExtraNumberEnd = json.indexOf(",", ccExtraNumberStart);
      if (ccExtraNumberEnd != -1) {
        bank.buttons[i].ccExtraNumber = json.substring(ccExtraNumberStart, ccExtraNumberEnd).toInt();
      }
    }

    int ccExtraValueStart = json.indexOf("\"ccExtraValue\":", startIndex);
    if (ccExtraValueStart != -1) {
      ccExtraValueStart += 15;
      int ccExtraValueEnd = json.indexOf(",", ccExtraValueStart);
      if (ccExtraValueEnd != -1) {
        bank.buttons[i].ccExtraValue = json.substring(ccExtraValueStart, ccExtraValueEnd).toInt();
      }
    }

    int ccExtraChannelStart = json.indexOf("\"ccExtraChannel\":", startIndex);
    if (ccExtraChannelStart != -1) {
      ccExtraChannelStart += 17;
      int ccExtraChannelEnd = json.indexOf(",", ccExtraChannelStart);
      if (ccExtraChannelEnd == -1) ccExtraChannelEnd = json.indexOf("}", ccExtraChannelStart);
      if (ccExtraChannelEnd != -1) {
        bank.buttons[i].ccExtraChannel = json.substring(ccExtraChannelStart, ccExtraChannelEnd).toInt();
      }
    }

    // CCs (4 controles)
    String ccsPattern = "\"ccs\":[";
    int ccsStart = json.indexOf(ccsPattern, startIndex);
    if (ccsStart != -1) {
      int ccsEnd = json.indexOf("]", ccsStart);
      String ccsArray = json.substring(ccsStart + ccsPattern.length(), ccsEnd);

      int ccIndex = 0;
      int ccObjStart = 0;

      while (ccIndex < 4 && ccObjStart < ccsArray.length()) {
        int objStart = ccsArray.indexOf("{", ccObjStart);
        if (objStart == -1) break;

        int objEnd = ccsArray.indexOf("}", objStart);
        if (objEnd == -1) break;

        String ccObj = ccsArray.substring(objStart, objEnd + 1);

        int enabledStart = ccObj.indexOf("\"enabled\":") + 10;
        int enabledEnd = ccObj.indexOf(",", enabledStart);
        if (enabledEnd == -1) enabledEnd = ccObj.indexOf("}", enabledStart);
        if (enabledStart != 9 && enabledEnd != -1) {
          String value = ccObj.substring(enabledStart, enabledEnd);
          value.trim();
          bank.buttons[i].ccs[ccIndex].enabled = (value == "true");
        }

        int ccNumStart = ccObj.indexOf("\"cc\":") + 5;
        int ccNumEnd = ccObj.indexOf(",", ccNumStart);
        if (ccNumEnd == -1) ccNumEnd = ccObj.indexOf("}", ccNumStart);
        if (ccNumStart != 4 && ccNumEnd != -1) {
          bank.buttons[i].ccs[ccIndex].cc = ccObj.substring(ccNumStart, ccNumEnd).toInt();
        }

        int channelStart = ccObj.indexOf("\"channel\":") + 10;
        int channelEnd = ccObj.indexOf(",", channelStart);
        if (channelEnd == -1) channelEnd = ccObj.indexOf("}", channelStart);
        if (channelStart != 9 && channelEnd != -1) {
          bank.buttons[i].ccs[ccIndex].channel = ccObj.substring(channelStart, channelEnd).toInt();
        }

        int val1Start = ccObj.indexOf("\"value1\":") + 9;
        int val1End = ccObj.indexOf(",", val1Start);
        if (val1End == -1) val1End = ccObj.indexOf("}", val1Start);
        if (val1Start != 8 && val1End != -1) {
          bank.buttons[i].ccs[ccIndex].value1 = ccObj.substring(val1Start, val1End).toInt();
        }

        int val2Start = ccObj.indexOf("\"value2\":") + 9;
        int val2End = ccObj.indexOf(",", val2Start);
        if (val2End == -1) val2End = ccObj.indexOf("}", val2Start);
        if (val2Start != 8 && val2End != -1) {
          bank.buttons[i].ccs[ccIndex].value2 = ccObj.substring(val2Start, val2End).toInt();
        }

        int val3Start = ccObj.indexOf("\"value3\":") + 9;
        int val3End = ccObj.indexOf(",", val3Start);
        if (val3End == -1) val3End = ccObj.indexOf("}", val3Start);
        if (val3Start != 8 && val3End != -1) {
          bank.buttons[i].ccs[ccIndex].value3 = ccObj.substring(val3Start, val3End).toInt();
        }

        int toggleModeStart = ccObj.indexOf("\"toggleMode\":") + 13;
        int toggleModeEnd = ccObj.indexOf(",", toggleModeStart);
        if (toggleModeEnd == -1) toggleModeEnd = ccObj.indexOf("}", toggleModeStart);
        if (toggleModeStart != 12 && toggleModeEnd != -1) {
          String value = ccObj.substring(toggleModeStart, toggleModeEnd);
          value.trim();
          bank.buttons[i].ccs[ccIndex].toggleMode = (value == "true");
        }

        int toggleStateStart = ccObj.indexOf("\"toggleState\":") + 14;
        int toggleStateEnd = ccObj.indexOf(",", toggleStateStart);
        if (toggleStateEnd == -1) toggleStateEnd = ccObj.indexOf("}", toggleStateStart);
        if (toggleStateStart != 13 && toggleStateEnd != -1) {
          String value = ccObj.substring(toggleStateStart, toggleStateEnd);
          value.trim();
          bank.buttons[i].ccs[ccIndex].toggleState = (value == "true");
        }

        int cyclicModeStart = ccObj.indexOf("\"cyclicMode\":") + 13;
        int cyclicModeEnd = ccObj.indexOf(",", cyclicModeStart);
        if (cyclicModeEnd == -1) cyclicModeEnd = ccObj.indexOf("}", cyclicModeStart);
        if (cyclicModeStart != 12 && cyclicModeEnd != -1) {
          String value = ccObj.substring(cyclicModeStart, cyclicModeEnd);
          value.trim();
          bank.buttons[i].ccs[ccIndex].cyclicMode = (value == "true");
        }

        int currentStateStart = ccObj.indexOf("\"currentState\":") + 15;
        int currentStateEnd = ccObj.indexOf(",", currentStateStart);
        if (currentStateEnd == -1) currentStateEnd = ccObj.indexOf("}", currentStateStart);
        if (currentStateStart != 14 && currentStateEnd != -1) {
          bank.buttons[i].ccs[ccIndex].currentState = ccObj.substring(currentStateStart, currentStateEnd).toInt();
        }

        int pressureModeStart = ccObj.indexOf("\"pressureMode\":") + 15;
        int pressureModeEnd = ccObj.indexOf(",", pressureModeStart);
        if (pressureModeEnd == -1) pressureModeEnd = ccObj.indexOf("}", pressureModeStart);
        if (pressureModeStart != 14 && pressureModeEnd != -1) {
          String value = ccObj.substring(pressureModeStart, pressureModeEnd);
          value.trim();
          bank.buttons[i].ccs[ccIndex].pressureMode = (value == "true");
        }

        int pressureMaxStart = ccObj.indexOf("\"pressureMax\":") + 14;
        int pressureMaxEnd = ccObj.indexOf(",", pressureMaxStart);
        if (pressureMaxEnd == -1) pressureMaxEnd = ccObj.indexOf("}", pressureMaxStart);
        if (pressureMaxStart != 13 && pressureMaxEnd != -1) {
          bank.buttons[i].ccs[ccIndex].pressureMax = ccObj.substring(pressureMaxStart, pressureMaxEnd).toInt();
        }

        int pressureMinStart = ccObj.indexOf("\"pressureMin\":") + 14;
        int pressureMinEnd = ccObj.indexOf(",", pressureMinStart);
        if (pressureMinEnd == -1) pressureMinEnd = ccObj.indexOf("}", pressureMinStart);
        if (pressureMinStart != 13 && pressureMinEnd != -1) {
          bank.buttons[i].ccs[ccIndex].pressureMin = ccObj.substring(pressureMinStart, pressureMinEnd).toInt();
        }

        ccIndex++;
        ccObjStart = objEnd + 1;
      }
    }
  }

  if (!allSuccess) {
    Serial.println("⚠️ AVISO: Alguns campos tinham problemas no JSON");
  } else {
    Serial.println("✅ JSON processado com sucesso!");
  }

  return allSuccess;
}

String getBankJSON(BankConfig& bank) {
  String json = "[";
  for (int i = 0; i < NUM_BUTTONS; i++) {
    if (i > 0) json += ",";
    json += "{";
    json += "\"index\":" + String(i) + ",";
    json += "\"name\":\"" + String(bank.buttons[i].name) + "\",";
    json += "\"color\":" + String(bank.buttons[i].color) + ",";

    // PC1 - PRINCIPAL
    json += "\"pc1Enabled\":" + String(bank.buttons[i].pc1Enabled ? "true" : "false") + ",";
    json += "\"pc1Channel\":" + String(bank.buttons[i].pc1Channel) + ",";
    json += "\"pc1\":" + String(bank.buttons[i].pc1) + ",";
    json += "\"pc2\":" + String(bank.buttons[i].pc2) + ",";
    json += "\"pc1ToggleMode\":" + String(bank.buttons[i].pc1ToggleMode ? "true" : "false") + ",";

    // PC2 - SECUNDÁRIO
    json += "\"pc2Enabled\":" + String(bank.buttons[i].pc2Enabled ? "true" : "false") + ",";
    json += "\"pc2Channel\":" + String(bank.buttons[i].pc2Channel) + ",";
    json += "\"pc3\":" + String(bank.buttons[i].pc3) + ",";
    json += "\"pc4\":" + String(bank.buttons[i].pc4) + ",";
    json += "\"pc2ToggleMode\":" + String(bank.buttons[i].pc2ToggleMode ? "true" : "false") + ",";

    // CC Extra
    json += "\"ccExtraEnabled\":" + String(bank.buttons[i].ccExtraEnabled ? "true" : "false") + ",";
    json += "\"ccExtraNumber\":" + String(bank.buttons[i].ccExtraNumber) + ",";
    json += "\"ccExtraValue\":" + String(bank.buttons[i].ccExtraValue) + ",";
    json += "\"ccExtraChannel\":" + String(bank.buttons[i].ccExtraChannel) + ",";

    // CCs
    json += "\"ccs\":[";
    for (int j = 0; j < 4; j++) {
      if (j > 0) json += ",";
      json += "{";
      json += "\"enabled\":" + String(bank.buttons[i].ccs[j].enabled ? "true" : "false") + ",";
      json += "\"cc\":" + String(bank.buttons[i].ccs[j].cc) + ",";
      json += "\"channel\":" + String(bank.buttons[i].ccs[j].channel) + ",";
      json += "\"value1\":" + String(bank.buttons[i].ccs[j].value1) + ",";
      json += "\"value2\":" + String(bank.buttons[i].ccs[j].value2) + ",";
      json += "\"value3\":" + String(bank.buttons[i].ccs[j].value3) + ",";
      json += "\"toggleMode\":" + String(bank.buttons[i].ccs[j].toggleMode ? "true" : "false") + ",";
      json += "\"toggleState\":" + String(bank.buttons[i].ccs[j].toggleState ? "true" : "false") + ",";
      json += "\"cyclicMode\":" + String(bank.buttons[i].ccs[j].cyclicMode ? "true" : "false") + ",";
      json += "\"currentState\":" + String(bank.buttons[i].ccs[j].currentState) + ",";
      json += "\"pressureMode\":" + String(bank.buttons[i].ccs[j].pressureMode ? "true" : "false") + ",";
      json += "\"pressureMax\":" + String(bank.buttons[i].ccs[j].pressureMax) + ",";
      json += "\"pressureMin\":" + String(bank.buttons[i].ccs[j].pressureMin);
      json += "}";
    }
    json += "]";
    json += "}";
  }
  json += "]";
  return json;
}

// ============================================================================
// FUNÇÕES HTML - AUXILIAR
// ============================================================================

int min(int a, int b) {
  return (a < b) ? a : b;
}

int max(int a, int b) {
  return (a > b) ? a : b;
}

// ============================================================================
// CONTINUA NA PARTE 2 (Páginas HTML)
// ============================================================================// ============================================================================
// PARTE 2 - PÁGINAS HTML COMPLETAS
// ============================================================================

// ============================================================================
// PÁGINA PRINCIPAL (SEM MONITOR)
// ============================================================================

String getMainHTML() {
  String html = R"rawliteral(
<!DOCTYPE html>
<html lang="pt-BR">
<head>
    <meta charset="UTF-8">
    <meta name="viewport" content="width=device-width, initial-scale=1.0">
    <title>MIDI Controller - Bancos A/B + BLE</title>
    <style>
        :root {
            --primary-color: #4a6fa5;
            --secondary-color: #166088;
            --accent-color: #4cb5ae;
            --success-color: #28a745;
            --warning-color: #ffc107;
            --danger-color: #dc3545;
            --ble-color: #00d4ff;
        }
        
        * {
            margin: 0;
            padding: 0;
            box-sizing: border-box;
            font-family: 'Segoe UI', Tahoma, Geneva, Verdana, sans-serif;
        }
        
        body {
            background-color: #f0f2f5;
            color: #333;
            line-height: 1.6;
        }
        
        .container {
            max-width: 1000px;
            margin: 0 auto;
            padding: 20px;
        }
        
        header {
            background: linear-gradient(135deg, var(--primary-color), var(--secondary-color));
            color: white;
            padding: 20px;
            border-radius: 10px;
            margin-bottom: 30px;
            text-align: center;
        }
        
        h1 {
            font-size: 2rem;
            margin-bottom: 10px;
        }
        
        .subtitle {
            opacity: 0.9;
        }
        
        .ble-section {
            background: linear-gradient(135deg, #00d4ff, #0099cc);
            color: white;
            padding: 20px;
            border-radius: 10px;
            margin-bottom: 30px;
        }
        
        .ble-header {
            display: flex;
            justify-content: space-between;
            align-items: center;
            margin-bottom: 15px;
        }
        
        .ble-status {
            display: flex;
            align-items: center;
            gap: 10px;
            font-size: 1.2rem;
        }
        
        .status-dot {
            width: 15px;
            height: 15px;
            border-radius: 50%;
            animation: pulse 2s infinite;
        }
        
        .status-dot.connected {
            background-color: #00ff00;
        }
        
        .status-dot.disconnected {
            background-color: #ff0000;
        }
        
        @keyframes pulse {
            0%, 100% { opacity: 1; }
            50% { opacity: 0.5; }
        }
        
        .ble-controls {
            display: grid;
            grid-template-columns: 1fr 1fr;
            gap: 10px;
            margin-top: 15px;
        }
        
        .ble-device-info {
            background: rgba(255, 255, 255, 0.2);
            padding: 15px;
            border-radius: 5px;
            margin-top: 10px;
        }
        
        .device-list {
            max-height: 300px;
            overflow-y: auto;
            background: white;
            color: #333;
            padding: 10px;
            border-radius: 5px;
            margin-top: 10px;
        }
        
        .device-item {
            padding: 10px;
            border: 1px solid #ddd;
            border-radius: 5px;
            margin-bottom: 10px;
            display: flex;
            justify-content: space-between;
            align-items: center;
        }
        
        .device-item:hover {
            background-color: #f0f0f0;
        }
        
        .device-info {
            flex: 1;
        }
        
        .device-name {
            font-weight: bold;
            color: var(--primary-color);
        }
        
        .device-mac {
            font-size: 0.9rem;
            color: #666;
        }
        
        .device-rssi {
            font-size: 0.8rem;
            color: #999;
        }
        
        .bank-selection {
            display: grid;
            grid-template-columns: 1fr 1fr;
            gap: 20px;
            margin: 30px 0;
        }
        
        .bank-card {
            border: 3px solid #4a6fa5;
            border-radius: 15px;
            padding: 30px;
            text-align: center;
            background: linear-gradient(135deg, #4a6fa5, #166088);
            color: white;
            cursor: pointer;
            transition: all 0.3s;
        }
        
        .bank-card:hover {
            transform: translateY(-5px);
            box-shadow: 0 10px 20px rgba(0,0,0,0.2);
        }
        
        .bank-card.bank-a {
            border-color: #00ff00;
        }
        
        .bank-card.bank-b {
            border-color: #ff4444;
        }
        
        .bank-indicator {
            font-size: 3rem;
            margin-bottom: 15px;
        }
        
        .current-bank {
            background: gold;
            color: black;
            padding: 5px 10px;
            border-radius: 20px;
            font-weight: bold;
            margin-top: 10px;
        }
        
        .btn {
            padding: 12px 25px;
            border: none;
            border-radius: 5px;
            font-size: 1rem;
            font-weight: 600;
            cursor: pointer;
            transition: all 0.3s;
            margin: 5px;
        }
        
        .btn-primary {
            background-color: var(--primary-color);
            color: white;
        }
        
        .btn-success {
            background-color: var(--success-color);
            color: white;
        }
        
        .btn-danger {
            background-color: var(--danger-color);
            color: white;
        }
        
        .btn-ble {
            background-color: var(--ble-color);
            color: white;
        }
        
        .btn:hover {
            transform: translateY(-2px);
            box-shadow: 0 4px 8px rgba(0,0,0,0.1);
        }
        
        .btn:disabled {
            opacity: 0.5;
            cursor: not-allowed;
        }
        
        .system-info {
            background-color: #e8f4fd;
            padding: 20px;
            border-radius: 10px;
            margin: 20px 0;
            border-left: 4px solid var(--primary-color);
        }
        
        .info-grid {
            display: grid;
            grid-template-columns: 1fr 1fr;
            gap: 10px;
            margin-top: 10px;
        }
        
        .info-item {
            padding: 8px;
            background-color: white;
            border-radius: 5px;
            font-size: 0.9rem;
        }
        
        .info-label {
            font-weight: bold;
            color: var(--primary-color);
        }
        
        footer {
            text-align: center;
            margin-top: 40px;
            padding-top: 20px;
            border-top: 1px solid #ddd;
            color: #666;
        }
        
        .update-link {
            text-align: center;
            margin: 20px 0;
        }
        
        .update-link a {
            display: inline-block;
            background: linear-gradient(135deg, #28a745, #20c997);
            color: white;
            padding: 10px 20px;
            border-radius: 25px;
            text-decoration: none;
            font-weight: bold;
            transition: all 0.3s;
        }
        
        .update-link a:hover {
            transform: translateY(-2px);
            box-shadow: 0 4px 8px rgba(0,0,0,0.2);
        }

        .loading {
            text-align: center;
            padding: 20px;
            color: #666;
        }

        .spinner {
            border: 3px solid #f3f3f3;
            border-top: 3px solid var(--ble-color);
            border-radius: 50%;
            width: 40px;
            height: 40px;
            animation: spin 1s linear infinite;
            margin: 0 auto 10px;
        }

        @keyframes spin {
            0% { transform: rotate(0deg); }
            100% { transform: rotate(360deg); }
        }

        .checkbox-container {
            display: flex;
            align-items: center;
            gap: 10px;
            margin: 10px 0;
        }
    </style>
</head>
<body>
    <div class="container">
        <header>
            <h1>🎛️ MIDI Controller - Sistema de Bancos A/B + BLE</h1>
            <p class="subtitle">Controle )rawliteral"
                + String(NUM_BUTTONS * 2) + R"rawliteral( configurações com )rawliteral" + String(NUM_BUTTONS) + R"rawliteral( botões físicos</p>
            <p class="subtitle">Bluetooth LE MIDI + 4 CCs por botão + DUAL PC</p>
        </header>

        <div class="ble-section">
            <div class="ble-header">
                <div class="ble-status">
                    <div class="status-dot" id="bleStatusDot"></div>
                    <h2 id="bleStatusText">BLE: Carregando...</h2>
                </div>
                <div>
                    <button id="bleToggle" class="btn btn-ble" onclick="toggleBLE()">Ativar BLE</button>
                </div>
            </div>

            <div id="bleDeviceInfo" class="ble-device-info" style="display: none;">
                <strong>Dispositivo Conectado:</strong>
                <div id="connectedDeviceName">-</div>
            </div>

            <div class="checkbox-container">
                <input type="checkbox" id="bleAutoConnect">
                <label for="bleAutoConnect">Conectar automaticamente ao iniciar</label>
            </div>

            <div class="ble-controls">
                <button class="btn btn-primary" onclick="scanBLE()" id="scanBtn">🔍 Buscar Dispositivos MIDI</button>
                <button class="btn btn-danger" onclick="disconnectBLE()" id="disconnectBtn" disabled>Desconectar</button>
            </div>

            <div id="scanStatus" class="loading" style="display: none;">
                <div class="spinner"></div>
                <p>Buscando dispositivos BLE MIDI...</p>
            </div>

            <div id="deviceList" class="device-list" style="display: none;"></div>
        </div>
        
        <div class="system-info">
            <h3>📊 Informações do Sistema</h3>
            <div id="systemInfo">Carregando...</div>
        </div>

        <div class="bank-selection">
            <div class="bank-card bank-a" onclick="location.href='/banka'">
                <div class="bank-indicator">A</div>
                <h2>Banco A</h2>
                <p id="bankAName">Principal</p>
                <div id="bankAStatus" class="current-bank" style="display: none;">ATUAL</div>
            </div>
            
            <div class="bank-card bank-b" onclick="location.href='/bankb'">
                <div class="bank-indicator">B</div>
                <h2>Banco B</h2>
                <p id="bankBName">Alternativo</p>
                <div id="bankBStatus" class="current-bank" style="display: none;">ATUAL</div>
            </div>
        </div>

        <div style="text-align: center; margin: 20px 0;">
            <button onclick="switchToBankA()" class="btn btn-success">🔄 Usar Banco A</button>
            <button onclick="switchToBankB()" class="btn btn-danger">🔄 Usar Banco B</button>
        </div>

        <div class="update-link">
            <a href="/update">🔄 Atualizar Firmware</a>
        </div>

        <footer>
            <p>MIDI W&R Controller &copy; 2024 | Firmware v5.1-BLE | Sistema de Bancos A/B | )rawliteral"
                + String(NUM_BUTTONS) + R"rawliteral( Botões | BLE MIDI | DUAL PC</p>
        </footer>
    </div>

    <script>
        let bleEnabled = false;
        let bleConnected = false;

        async function loadSystemInfo() {
            try {
                const response = await fetch('/api/firmwareinfo');
                const info = await response.json();
                
                document.getElementById('bankAName').textContent = info.bank_a_name;
                document.getElementById('bankBName').textContent = info.bank_b_name;
                
                if (info.current_bank === 'A') {
                    document.getElementById('bankAStatus').style.display = 'inline-block';
                    document.getElementById('bankBStatus').style.display = 'none';
                } else {
                    document.getElementById('bankAStatus').style.display = 'none';
                    document.getElementById('bankBStatus').style.display = 'inline-block';
                }
                
                document.getElementById('systemInfo').innerHTML = `
                    <strong>Versão:</strong> ${info.version} | 
                    <strong>Banco Ativo:</strong> ${info.current_bank} | 
                    <strong>Botões:</strong> ${info.num_buttons} | 
                    <strong>CCs por Botão:</strong> ${info.num_ccs} | 
                    <strong>Clientes WiFi:</strong> ${info.connected_clients} | 
                    <strong>IP:</strong> ${info.ip}
                `;
                
            } catch (error) {
                console.error('Erro:', error);
                document.getElementById('systemInfo').textContent = 'Erro ao carregar informações';
            }
        }

        async function loadBLEStatus() {
            try {
                const response = await fetch('/api/ble/status');
                const status = await response.json();
                
                bleEnabled = status.enabled;
                bleConnected = status.connected;
                
                const statusDot = document.getElementById('bleStatusDot');
                const statusText = document.getElementById('bleStatusText');
                const bleToggle = document.getElementById('bleToggle');
                const bleDeviceInfo = document.getElementById('bleDeviceInfo');
                const connectedDeviceName = document.getElementById('connectedDeviceName');
                const disconnectBtn = document.getElementById('disconnectBtn');
                
                if (bleEnabled && bleConnected) {
                    statusDot.className = 'status-dot connected';
                    statusText.textContent = 'BLE: Conectado';
                    bleToggle.textContent = 'Desativar BLE';
                    bleDeviceInfo.style.display = 'block';
                    connectedDeviceName.textContent = status.device_name || 'Desconhecido';
                    disconnectBtn.disabled = false;
                } else if (bleEnabled) {
                    statusDot.className = 'status-dot disconnected';
                    statusText.textContent = 'BLE: Ativo (Desconectado)';
                    bleToggle.textContent = 'Desativar BLE';
                    bleDeviceInfo.style.display = 'none';
                    disconnectBtn.disabled = true;
                } else {
                    statusDot.className = 'status-dot disconnected';
                    statusText.textContent = 'BLE: Desativado';
                    bleToggle.textContent = 'Ativar BLE';
                    bleDeviceInfo.style.display = 'none';
                    disconnectBtn.disabled = true;
                }
                
            } catch (error) {
                console.error('Erro ao carregar status BLE:', error);
            }
        }

        async function loadBLEConfig() {
            try {
                const response = await fetch('/api/ble/config');
                const config = await response.json();
                
                document.getElementById('bleAutoConnect').checked = config.auto_connect;
                
            } catch (error) {
                console.error('Erro ao carregar configuração BLE:', error);
            }
        }

        async function toggleBLE() {
            try {
                const endpoint = bleEnabled ? '/api/ble/disable' : '/api/ble/enable';
                const response = await fetch(endpoint, { method: 'POST' });
                const result = await response.json();
                
                if (result.status === 'ok') {
                    await loadBLEStatus();
                }
            } catch (error) {
                console.error('Erro ao alternar BLE:', error);
                alert('Erro ao alternar BLE');
            }
        }

        async function scanBLE() {
            if (!bleEnabled) {
                alert('Ative o BLE primeiro!');
                return;
            }

            document.getElementById('scanStatus').style.display = 'block';
            document.getElementById('deviceList').style.display = 'none';
            document.getElementById('scanBtn').disabled = true;

            try {
                const response = await fetch('/api/ble/scan', { method: 'POST' });
                await response.json();

                setTimeout(async () => {
                    await loadDevices();
                    document.getElementById('scanStatus').style.display = 'none';
                    document.getElementById('scanBtn').disabled = false;
                }, 5500);

            } catch (error) {
                console.error('Erro ao escanear:', error);
                document.getElementById('scanStatus').style.display = 'none';
                document.getElementById('scanBtn').disabled = false;
                alert('Erro ao escanear dispositivos BLE');
            }
        }

        async function loadDevices() {
            try {
                const response = await fetch('/api/ble/devices');
                const devices = await response.json();
                
                const deviceList = document.getElementById('deviceList');
                
                if (devices.length === 0) {
                    deviceList.innerHTML = '<p style="text-align: center; padding: 20px; color: #dc3545;"><strong>⚠️ Nenhum dispositivo MIDI BLE encontrado!</strong><br><br>Certifique-se de que:<br>• O dispositivo está ligado<br>• O dispositivo está em modo de pareamento<br>• O dispositivo suporta MIDI over Bluetooth LE</p>';
                } else {
                    deviceList.innerHTML = '<p style="text-align: center; padding: 10px; background: #d4edda; color: #155724; border-radius: 5px; margin-bottom: 10px;"><strong>✅ ' + devices.length + ' dispositivo(s) MIDI encontrado(s)</strong></p>' + devices.map(device => `
                        <div class="device-item">
                            <div class="device-info">
                                <div class="device-name">🎹 ${device.name}</div>
                                <div class="device-mac">${device.address}</div>
                                <div class="device-rssi">Sinal: ${device.rssi} dBm</div>
                            </div>
                            <button class="btn btn-success" onclick="connectToDevice('${device.address}')">Conectar</button>
                        </div>
                    `).join('');
                }
                
                deviceList.style.display = 'block';
                
            } catch (error) {
                console.error('Erro ao carregar dispositivos:', error);
            }
        }

        async function connectToDevice(address) {
            try {
                const response = await fetch('/api/ble/connect', {
                    method: 'POST',
                    headers: { 'Content-Type': 'application/json' },
                    body: JSON.stringify({ address: address })
                });
                
                const result = await response.json();
                
                if (result.status === 'ok') {
                    alert('✅ Conectado com sucesso ao dispositivo MIDI!');
                    await loadBLEStatus();
                    document.getElementById('deviceList').style.display = 'none';
                } else {
                    alert('❌ Falha ao conectar: ' + (result.message || 'Erro desconhecido'));
                }
                
            } catch (error) {
                console.error('Erro ao conectar:', error);
                alert('❌ Erro ao conectar ao dispositivo');
            }
        }

        async function disconnectBLE() {
            try {
                const response = await fetch('/api/ble/disconnect', { method: 'POST' });
                const result = await response.json();
                
                if (result.status === 'ok') {
                    alert('✅ Desconectado!');
                    await loadBLEStatus();
                }
            } catch (error) {
                console.error('Erro ao desconectar:', error);
                alert('❌ Erro ao desconectar');
            }
        }

        async function saveBLEConfig() {
            try {
                const config = {
                    auto_connect: document.getElementById('bleAutoConnect').checked
                };
                
                const response = await fetch('/api/ble/config', {
                    method: 'POST',
                    headers: { 'Content-Type': 'application/json' },
                    body: JSON.stringify(config)
                });
                
                await response.json();
                
            } catch (error) {
                console.error('Erro ao salvar configuração BLE:', error);
            }
        }

        document.getElementById('bleAutoConnect').addEventListener('change', saveBLEConfig);

        async function switchToBankA() {
            try {
                const response = await fetch('/api/switchbank', {
                    method: 'POST',
                    headers: {'Content-Type': 'application/json'},
                    body: JSON.stringify({bank: 0})
                });
                const result = await response.json();
                if (result.status === 'ok') {
                    location.reload();
                }
            } catch (error) {
                console.error('Erro:', error);
                alert('Erro ao alterar banco');
            }
        }

        async function switchToBankB() {
            try {
                const response = await fetch('/api/switchbank', {
                    method: 'POST',
                    headers: {'Content-Type': 'application/json'},
                    body: JSON.stringify({bank: 1})
                });
                const result = await response.json();
                if (result.status === 'ok') {
                    location.reload();
                }
            } catch (error) {
                console.error('Erro:', error);
                alert('Erro ao alterar banco');
            }
        }

        document.addEventListener('DOMContentLoaded', async function() {
            await loadSystemInfo();
            await loadBLEStatus();
            await loadBLEConfig();
            
            setInterval(loadBLEStatus, 3000);
        });
    </script>
</body>
</html>
)rawliteral";
  return html;
}

// ============================================================================
// CONTINUARÁ NA PARTE 3 COM: getBankHTML(), getUpdateHTML(), WebServer, Setup, Loop
// ============================================================================
// ============================================================================
// PARTE 3 - PÁGINAS DE CONFIGURAÇÃO BANCOS + UPDATE + WEBSERVER
// ============================================================================

// ============================================================================
// PÁGINA BANCO A
// ============================================================================

String getBankAHTML() {
  return getBankHTML("A", "/api/banka/config", "/api/banka/save");
}

// ============================================================================
// PÁGINA BANCO B
// ============================================================================

String getBankBHTML() {
  return getBankHTML("B", "/api/bankb/config", "/api/bankb/save");
}

// ============================================================================
// TEMPLATE GENÉRICO PARA BANCOS A/B
// ============================================================================

String getBankHTML(String bankLetter, String configEndpoint, String saveEndpoint) {
  String html = R"rawliteral(
<!DOCTYPE html>
<html lang="pt-BR">
<head>
    <meta charset="UTF-8">
    <meta name="viewport" content="width=device-width, initial-scale=1.0">
    <title>Configuração Banco )rawliteral" + bankLetter + R"rawliteral(</title>
    <style>
        * {
            margin: 0;
            padding: 0;
            box-sizing: border-box;
            font-family: 'Segoe UI', Tahoma, Geneva, Verdana, sans-serif;
        }
        
        body {
            background-color: #f5f5f5;
            color: #333;
            padding: 20px;
        }
        
        .container {
            max-width: 1200px;
            margin: 0 auto;
        }
        
        header {
            background: linear-gradient(135deg, #4a6fa5, #166088);
            color: white;
            padding: 20px;
            border-radius: 10px;
            margin-bottom: 30px;
            text-align: center;
        }
        
        .back-link {
            display: inline-block;
            margin-bottom: 10px;
            color: white;
            text-decoration: none;
            font-size: 0.9rem;
        }
        
        .back-link:hover {
            text-decoration: underline;
        }
        
        .button-grid {
            display: grid;
            grid-template-columns: repeat(auto-fit, minmax(300px, 1fr));
            gap: 20px;
            margin-bottom: 30px;
        }
        
        .button-card {
            background: white;
            border-radius: 10px;
            padding: 20px;
            box-shadow: 0 2px 10px rgba(0,0,0,0.1);
            transition: transform 0.3s;
        }
        
        .button-card:hover {
            transform: translateY(-5px);
            box-shadow: 0 4px 20px rgba(0,0,0,0.15);
        }
        
        .button-header {
            background: linear-gradient(135deg, #4a6fa5, #166088);
            color: white;
            padding: 15px;
            border-radius: 5px;
            margin-bottom: 15px;
            text-align: center;
        }
        
        .form-group {
            margin-bottom: 15px;
        }
        
        .form-group label {
            display: block;
            font-weight: 600;
            margin-bottom: 5px;
            color: #555;
            font-size: 0.9rem;
        }
        
        .form-group input[type="text"],
        .form-group input[type="number"],
        .form-group input[type="color"],
        .form-group select {
            width: 100%;
            padding: 10px;
            border: 2px solid #ddd;
            border-radius: 5px;
            font-size: 0.95rem;
            transition: border-color 0.3s;
        }
        
        .form-group input:focus,
        .form-group select:focus {
            outline: none;
            border-color: #4a6fa5;
        }
        
        .form-group input[type="checkbox"] {
            width: auto;
            margin-right: 8px;
            transform: scale(1.2);
        }
        
        .checkbox-label {
            display: flex;
            align-items: center;
            cursor: pointer;
        }
        
        .section-title {
            background: #e8f4fd;
            padding: 10px 15px;
            border-radius: 5px;
            margin: 15px 0 10px 0;
            font-weight: bold;
            color: #166088;
            border-left: 4px solid #4a6fa5;
        }
        
        .pc-system {
            background: #f8f9fa;
            padding: 15px;
            border-radius: 5px;
            margin: 10px 0;
            border: 1px solid #dee2e6;
        }
        
        .pc-system-header {
            font-weight: bold;
            color: #495057;
            margin-bottom: 10px;
            padding-bottom: 5px;
            border-bottom: 2px solid #dee2e6;
        }
        
        .dual-input {
            display: grid;
            grid-template-columns: 1fr 1fr;
            gap: 10px;
        }
        
        .cc-grid {
            display: grid;
            grid-template-columns: repeat(2, 1fr);
            gap: 10px;
            margin-bottom: 10px;
        }
        
        .cc-section {
            background: #f0f8ff;
            padding: 12px;
            border-radius: 5px;
            border: 1px solid #b8daff;
        }
        
        .cc-header {
            font-weight: bold;
            color: #004085;
            margin-bottom: 8px;
        }
        
        .action-buttons {
            display: flex;
            gap: 10px;
            justify-content: center;
            margin-top: 30px;
            flex-wrap: wrap;
        }
        
        .btn {
            padding: 12px 30px;
            border: none;
            border-radius: 5px;
            font-size: 1rem;
            font-weight: 600;
            cursor: pointer;
            transition: all 0.3s;
        }
        
        .btn-primary {
            background: linear-gradient(135deg, #28a745, #20c997);
            color: white;
        }
        
        .btn-secondary {
            background: linear-gradient(135deg, #6c757d, #5a6268);
            color: white;
        }
        
        .btn-test {
            background: linear-gradient(135deg, #ffc107, #ff9800);
            color: white;
        }
        
        .btn:hover {
            transform: translateY(-2px);
            box-shadow: 0 4px 12px rgba(0,0,0,0.2);
        }
        
        .btn:disabled {
            opacity: 0.5;
            cursor: not-allowed;
        }
        
        .status-message {
            padding: 15px;
            border-radius: 5px;
            margin: 20px 0;
            text-align: center;
            font-weight: 600;
        }
        
        .status-success {
            background-color: #d4edda;
            color: #155724;
            border: 1px solid #c3e6cb;
        }
        
        .status-error {
            background-color: #f8d7da;
            color: #721c24;
            border: 1px solid #f5c6cb;
        }
        
        @media (max-width: 768px) {
            .button-grid {
                grid-template-columns: 1fr;
            }
            
            .cc-grid {
                grid-template-columns: 1fr;
            }
            
            .dual-input {
                grid-template-columns: 1fr;
            }
        }
    </style>
</head>
<body>
    <div class="container">
        <header>
            <a href="/" class="back-link">← Voltar ao Menu Principal</a>
            <h1>🎛️ Configuração do Banco )rawliteral" + bankLetter + R"rawliteral(</h1>
            <p>Configure todos os )rawliteral" + String(NUM_BUTTONS) + R"rawliteral( botões | DUAL PC System | 4 CCs por botão</p>
        </header>

        <div id="statusMessage"></div>

        <form id="configForm">
            <div class="button-grid" id="buttonGrid"></div>

            <div class="action-buttons">
                <button type="button" onclick="saveConfig()" class="btn btn-primary">💾 Salvar Configuração</button>
                <button type="button" onclick="testAllButtons()" class="btn btn-test">🎵 Testar Todos</button>
                <button type="button" onclick="location.href='/'" class="btn btn-secondary">🏠 Menu Principal</button>
            </div>
        </form>
    </div>

    <script>
        let config = [];
        const numButtons = )rawliteral" + String(NUM_BUTTONS) + R"rawliteral(;

        async function loadConfig() {
            try {
                const response = await fetch(')rawliteral" + configEndpoint + R"rawliteral(');
                config = await response.json();
                renderButtons();
            } catch (error) {
                console.error('Erro ao carregar configuração:', error);
                showStatus('Erro ao carregar configuração!', 'error');
            }
        }

        function renderButtons() {
            const grid = document.getElementById('buttonGrid');
            grid.innerHTML = '';

            config.forEach((btn, index) => {
                const card = document.createElement('div');
                card.className = 'button-card';
                card.innerHTML = `
                    <div class="button-header">
                        <h3>Botão ${index + 1}</h3>
                    </div>

                    <div class="form-group">
                        <label>Nome do Botão:</label>
                        <input type="text" maxlength="19" value="${btn.name}" 
                               onchange="updateButton(${index}, 'name', this.value)">
                    </div>

                    <div class="form-group">
                        <label>Cor do LED:</label>
                        <input type="color" value="#${btn.color.toString(16).padStart(6, '0')}" 
                               onchange="updateButton(${index}, 'color', parseInt(this.value.substring(1), 16))">
                    </div>

                    <div class="section-title">🎹 SISTEMA DUAL PC</div>

                    <div class="pc-system">
                        <div class="pc-system-header">PC1 - PRINCIPAL</div>
                        <div class="form-group">
                            <label class="checkbox-label">
                                <input type="checkbox" ${btn.pc1Enabled ? 'checked' : ''} 
                                       onchange="updateButton(${index}, 'pc1Enabled', this.checked)">
                                Ativar PC1
                            </label>
                        </div>
                        <div class="dual-input">
                            <div class="form-group">
                                <label>Canal PC1:</label>
                                <input type="number" min="1" max="16" value="${btn.pc1Channel}" 
                                       onchange="updateButton(${index}, 'pc1Channel', parseInt(this.value))">
                            </div>
                            <div class="form-group">
                                <label class="checkbox-label">
                                    <input type="checkbox" ${btn.pc1ToggleMode ? 'checked' : ''} 
                                           onchange="updateButton(${index}, 'pc1ToggleMode', this.checked)">
                                    Modo Toggle
                                </label>
                            </div>
                        </div>
                        <div class="dual-input">
                            <div class="form-group">
                                <label>PC1 (Programa 1):</label>
                                <input type="number" min="-1" max="127" value="${btn.pc1}" 
                                       onchange="updateButton(${index}, 'pc1', parseInt(this.value))">
                            </div>
                            <div class="form-group">
                                <label>PC2 (Programa 2):</label>
                                <input type="number" min="-1" max="127" value="${btn.pc2}" 
                                       onchange="updateButton(${index}, 'pc2', parseInt(this.value))">
                            </div>
                        </div>
                    </div>

                    <div class="pc-system">
                        <div class="pc-system-header">PC2 - SECUNDÁRIO</div>
                        <div class="form-group">
                            <label class="checkbox-label">
                                <input type="checkbox" ${btn.pc2Enabled ? 'checked' : ''} 
                                       onchange="updateButton(${index}, 'pc2Enabled', this.checked)">
                                Ativar PC2
                            </label>
                        </div>
                        <div class="dual-input">
                            <div class="form-group">
                                <label>Canal PC2:</label>
                                <input type="number" min="1" max="16" value="${btn.pc2Channel}" 
                                       onchange="updateButton(${index}, 'pc2Channel', parseInt(this.value))">
                            </div>
                            <div class="form-group">
                                <label class="checkbox-label">
                                    <input type="checkbox" ${btn.pc2ToggleMode ? 'checked' : ''} 
                                           onchange="updateButton(${index}, 'pc2ToggleMode', this.checked)">
                                    Modo Toggle
                                </label>
                            </div>
                        </div>
                        <div class="dual-input">
                            <div class="form-group">
                                <label>PC3 (Programa 3):</label>
                                <input type="number" min="-1" max="127" value="${btn.pc3}" 
                                       onchange="updateButton(${index}, 'pc3', parseInt(this.value))">
                            </div>
                            <div class="form-group">
                                <label>PC4 (Programa 4):</label>
                                <input type="number" min="-1" max="127" value="${btn.pc4}" 
                                       onchange="updateButton(${index}, 'pc4', parseInt(this.value))">
                            </div>
                        </div>
                    </div>

                    <div class="section-title">🎛️ CC EXTRA (PRÉ-PC)</div>
                    <div class="form-group">
                        <label class="checkbox-label">
                            <input type="checkbox" ${btn.ccExtraEnabled ? 'checked' : ''} 
                                   onchange="updateButton(${index}, 'ccExtraEnabled', this.checked)">
                            Ativar CC Extra
                        </label>
                    </div>
                    <div class="dual-input">
                        <div class="form-group">
                            <label>Número CC:</label>
                            <input type="number" min="0" max="127" value="${btn.ccExtraNumber}" 
                                   onchange="updateButton(${index}, 'ccExtraNumber', parseInt(this.value))">
                        </div>
                        <div class="form-group">
                            <label>Valor:</label>
                            <input type="number" min="0" max="127" value="${btn.ccExtraValue}" 
                                   onchange="updateButton(${index}, 'ccExtraValue', parseInt(this.value))">
                        </div>
                    </div>
                    <div class="form-group">
                        <label>Canal:</label>
                        <input type="number" min="1" max="16" value="${btn.ccExtraChannel}" 
                               onchange="updateButton(${index}, 'ccExtraChannel', parseInt(this.value))">
                    </div>

                    <div class="section-title">🎚️ CONTROL CHANGES (4 CCs)</div>
                    <div class="cc-grid">
                        ${btn.ccs.map((cc, ccIndex) => `
                            <div class="cc-section">
                                <div class="cc-header">CC${ccIndex + 1}</div>
                                <div class="form-group">
                                    <label class="checkbox-label">
                                        <input type="checkbox" ${cc.enabled ? 'checked' : ''} 
                                               onchange="updateCC(${index}, ${ccIndex}, 'enabled', this.checked)">
                                        Ativo
                                    </label>
                                </div>
                                <div class="form-group">
                                    <label>Número CC:</label>
                                    <input type="number" min="0" max="127" value="${cc.cc}" 
                                           onchange="updateCC(${index}, ${ccIndex}, 'cc', parseInt(this.value))">
                                </div>
                                <div class="form-group">
                                    <label>Canal:</label>
                                    <input type="number" min="1" max="16" value="${cc.channel}" 
                                           onchange="updateCC(${index}, ${ccIndex}, 'channel', parseInt(this.value))">
                                </div>
                                <div class="form-group">
                                    <label class="checkbox-label">
                                        <input type="checkbox" ${cc.toggleMode ? 'checked' : ''} 
                                               onchange="updateCC(${index}, ${ccIndex}, 'toggleMode', this.checked)">
                                        Toggle
                                    </label>
                                </div>
                                <div class="form-group">
                                    <label class="checkbox-label">
                                        <input type="checkbox" ${cc.cyclicMode ? 'checked' : ''} 
                                               onchange="updateCC(${index}, ${ccIndex}, 'cyclicMode', this.checked)">
                                        Cíclico
                                    </label>
                                </div>
                                <div class="form-group">
                                    <label class="checkbox-label">
                                        <input type="checkbox" ${cc.pressureMode ? 'checked' : ''} 
                                               onchange="updateCC(${index}, ${ccIndex}, 'pressureMode', this.checked)">
                                        Pressão
                                    </label>
                                </div>
                                <div class="form-group">
                                    <label>Valor 1:</label>
                                    <input type="number" min="0" max="127" value="${cc.value1}" 
                                           onchange="updateCC(${index}, ${ccIndex}, 'value1', parseInt(this.value))">
                                </div>
                                <div class="form-group">
                                    <label>Valor 2:</label>
                                    <input type="number" min="0" max="127" value="${cc.value2}" 
                                           onchange="updateCC(${index}, ${ccIndex}, 'value2', parseInt(this.value))">
                                </div>
                                <div class="form-group">
                                    <label>Valor 3:</label>
                                    <input type="number" min="0" max="127" value="${cc.value3}" 
                                           onchange="updateCC(${index}, ${ccIndex}, 'value3', parseInt(this.value))">
                                </div>
                            </div>
                        `).join('')}
                    </div>

                    <div style="text-align: center; margin-top: 15px;">
                        <button type="button" onclick="testButton(${index})" class="btn btn-test" style="width: 100%;">
                            🎵 Testar Botão ${index + 1}
                        </button>
                    </div>
                `;
                grid.appendChild(card);
            });
        }

        function updateButton(index, field, value) {
            config[index][field] = value;
        }

        function updateCC(buttonIndex, ccIndex, field, value) {
            config[buttonIndex].ccs[ccIndex][field] = value;
        }

        async function saveConfig() {
            try {
                const response = await fetch(')rawliteral" + saveEndpoint + R"rawliteral(', {
                    method: 'POST',
                    headers: {'Content-Type': 'application/json'},
                    body: JSON.stringify(config)
                });
                
                const result = await response.json();
                
                if (result.status === 'ok') {
                    showStatus('✅ Configuração salva com sucesso na EEPROM!', 'success');
                } else {
                    showStatus('❌ Erro ao salvar: ' + (result.message || 'Desconhecido'), 'error');
                }
            } catch (error) {
                console.error('Erro:', error);
                showStatus('❌ Erro de comunicação ao salvar!', 'error');
            }
        }

        async function testButton(index) {
            try {
                await fetch('/api/test', {
                    method: 'POST',
                    headers: {'Content-Type': 'application/json'},
                    body: JSON.stringify({button: index})
                });
                showStatus(`🎵 Testando Botão ${index + 1}...`, 'success');
            } catch (error) {
                console.error('Erro:', error);
            }
        }

        async function testAllButtons() {
            for (let i = 0; i < numButtons; i++) {
                await testButton(i);
                await new Promise(resolve => setTimeout(resolve, 500));
            }
        }

        function showStatus(message, type) {
            const statusDiv = document.getElementById('statusMessage');
            statusDiv.className = 'status-message status-' + type;
            statusDiv.textContent = message;
            statusDiv.style.display = 'block';
            
            setTimeout(() => {
                statusDiv.style.display = 'none';
            }, 5000);
        }

        document.addEventListener('DOMContentLoaded', loadConfig);
    </script>
</body>
</html>
)rawliteral";
  return html;
}

// ============================================================================
// PÁGINA DE ATUALIZAÇÃO OTA
// ============================================================================

String getUpdateHTML() {
  String html = R"rawliteral(
<!DOCTYPE html>
<html lang="pt-BR">
<head>
    <meta charset="UTF-8">
    <meta name="viewport" content="width=device-width, initial-scale=1.0">
    <title>Atualizar Firmware</title>
    <style>
        * {
            margin: 0;
            padding: 0;
            box-sizing: border-box;
            font-family: 'Segoe UI', Tahoma, Geneva, Verdana, sans-serif;
        }
        
        body {
            background: linear-gradient(135deg, #667eea 0%, #764ba2 100%);
            min-height: 100vh;
            display: flex;
            align-items: center;
            justify-content: center;
            padding: 20px;
        }
        
        .container {
            background: white;
            border-radius: 15px;
            padding: 40px;
            max-width: 600px;
            width: 100%;
            box-shadow: 0 10px 40px rgba(0,0,0,0.3);
        }
        
        header {
            text-align: center;
            margin-bottom: 30px;
        }
        
        h1 {
            color: #333;
            margin-bottom: 10px;
        }
        
        .subtitle {
            color: #666;
            font-size: 0.9rem;
        }
        
        .upload-area {
            border: 3px dashed #667eea;
            border-radius: 10px;
            padding: 40px;
            text-align: center;
            margin: 30px 0;
            cursor: pointer;
            transition: all 0.3s;
        }
        
        .upload-area:hover {
            background-color: #f8f9ff;
            border-color: #764ba2;
        }
        
        .upload-area.dragover {
            background-color: #e8ebff;
            border-color: #667eea;
        }
        
        .upload-icon {
            font-size: 4rem;
            color: #667eea;
            margin-bottom: 15px;
        }
        
        #fileInput {
            display: none;
        }
        
        .file-info {
            margin: 20px 0;
            padding: 15px;
            background: #f8f9fa;
            border-radius: 5px;
            display: none;
        }
        
        .file-info.active {
            display: block;
        }
        
        .progress-container {
            margin: 20px 0;
            display: none;
        }
        
        .progress-container.active {
            display: block;
        }
        
        .progress-bar {
            width: 100%;
            height: 30px;
            background: #e9ecef;
            border-radius: 15px;
            overflow: hidden;
            margin-bottom: 10px;
        }
        
        .progress-fill {
            height: 100%;
            background: linear-gradient(90deg, #667eea, #764ba2);
            width: 0%;
            transition: width 0.3s;
            display: flex;
            align-items: center;
            justify-content: center;
            color: white;
            font-weight: bold;
        }
        
        .btn {
            padding: 15px 40px;
            border: none;
            border-radius: 25px;
            font-size: 1rem;
            font-weight: 600;
            cursor: pointer;
            transition: all 0.3s;
            margin: 10px;
            width: 100%;
        }
        
        .btn-primary {
            background: linear-gradient(135deg, #667eea, #764ba2);
            color: white;
        }
        
        .btn-primary:hover {
            transform: translateY(-2px);
            box-shadow: 0 5px 15px rgba(102, 126, 234, 0.4);
        }
        
        .btn-secondary {
            background: #6c757d;
            color: white;
        }
        
        .btn:disabled {
            opacity: 0.5;
            cursor: not-allowed;
        }
        
        .status-message {
            padding: 15px;
            border-radius: 10px;
            margin: 20px 0;
            text-align: center;
            font-weight: 600;
            display: none;
        }
        
        .status-message.active {
            display: block;
        }
        
        .status-success {
            background: #d4edda;
            color: #155724;
            border: 2px solid #c3e6cb;
        }
        
        .status-error {
            background: #f8d7da;
            color: #721c24;
            border: 2px solid #f5c6cb;
        }
        
        .status-warning {
            background: #fff3cd;
            color: #856404;
            border: 2px solid #ffeeba;
        }
        
        .warning-box {
            background: #fff3cd;
            border-left: 4px solid #ffc107;
            padding: 15px;
            margin: 20px 0;
            border-radius: 5px;
        }
        
        .warning-box h3 {
            color: #856404;
            margin-bottom: 10px;
        }
        
        .warning-box ul {
            margin-left: 20px;
            color: #856404;
        }
        
        .back-link {
            display: inline-block;
            margin-top: 20px;
            color: #667eea;
            text-decoration: none;
            font-weight: 600;
        }
        
        .back-link:hover {
            text-decoration: underline;
        }
    </style>
</head>
<body>
    <div class="container">
        <header>
            <h1>🔄 Atualização de Firmware</h1>
            <p class="subtitle">Envie o arquivo .bin para atualizar o ESP32</p>
        </header>

        <div class="warning-box">
            <h3>⚠️ Avisos Importantes:</h3>
            <ul>
                <li>Use apenas arquivos .bin compatíveis com ESP32-S3</li>
                <li>Tamanho permitido: 100 KB a 2 MB</li>
                <li>Não desligue o dispositivo durante a atualização</li>
                <li>A atualização leva cerca de 30 segundos</li>
                <li>O ESP32 reiniciará automaticamente após o upload</li>
            </ul>
        </div>

        <div class="upload-area" id="uploadArea">
            <div class="upload-icon">📁</div>
            <h3>Clique ou arraste o arquivo .bin aqui</h3>
            <p>Arquivo de firmware do ESP32</p>
            <input type="file" id="fileInput" accept=".bin">
        </div>

        <div class="file-info" id="fileInfo">
            <strong>Arquivo selecionado:</strong>
            <p id="fileName"></p>
            <p id="fileSize"></p>
        </div>

        <div class="progress-container" id="progressContainer">
            <div class="progress-bar">
                <div class="progress-fill" id="progressFill">0%</div>
            </div>
            <p id="progressText" style="text-align: center; color: #666;"></p>
        </div>

        <div class="status-message" id="statusMessage"></div>

        <button class="btn btn-primary" id="uploadBtn" onclick="uploadFirmware()" disabled>
            📤 Enviar Firmware
        </button>

        <button class="btn btn-secondary" onclick="location.href='/'">
            🏠 Voltar ao Menu
        </button>

        <a href="/" class="back-link">← Cancelar e voltar</a>
    </div>

    <script>
        let selectedFile = null;
        const uploadArea = document.getElementById('uploadArea');
        const fileInput = document.getElementById('fileInput');
        const fileInfo = document.getElementById('fileInfo');
        const fileName = document.getElementById('fileName');
        const fileSize = document.getElementById('fileSize');
        const uploadBtn = document.getElementById('uploadBtn');
        const progressContainer = document.getElementById('progressContainer');
        const progressFill = document.getElementById('progressFill');
        const progressText = document.getElementById('progressText');
        const statusMessage = document.getElementById('statusMessage');

        uploadArea.addEventListener('click', () => fileInput.click());

        uploadArea.addEventListener('dragover', (e) => {
            e.preventDefault();
            uploadArea.classList.add('dragover');
        });

        uploadArea.addEventListener('dragleave', () => {
            uploadArea.classList.remove('dragover');
        });

        uploadArea.addEventListener('drop', (e) => {
            e.preventDefault();
            uploadArea.classList.remove('dragover');
            handleFile(e.dataTransfer.files[0]);
        });

        fileInput.addEventListener('change', (e) => {
            handleFile(e.target.files[0]);
        });

        function handleFile(file) {
            if (!file) return;

            if (!file.name.endsWith('.bin')) {
                showStatus('❌ Apenas arquivos .bin são permitidos!', 'error');
                return;
            }

            const sizeMB = (file.size / 1024 / 1024).toFixed(2);
            
            if (file.size < 100000) {
                showStatus('❌ Arquivo muito pequeno! Mínimo: 100 KB', 'error');
                return;
            }

            if (file.size > 2097152) {
                showStatus('❌ Arquivo muito grande! Máximo: 2 MB', 'error');
                return;
            }

            selectedFile = file;
            fileName.textContent = file.name;
            fileSize.textContent = `Tamanho: ${sizeMB} MB`;
            fileInfo.classList.add('active');
            uploadBtn.disabled = false;
            
            showStatus('✅ Arquivo válido! Pronto para enviar.', 'success');
        }

        async function uploadFirmware() {
            if (!selectedFile) {
                showStatus('❌ Nenhum arquivo selecionado!', 'error');
                return;
            }

            uploadBtn.disabled = true;
            progressContainer.classList.add('active');
            
            const formData = new FormData();
            formData.append('firmware', selectedFile);

            try {
                showStatus('📤 Enviando firmware...', 'warning');
                
                const xhr = new XMLHttpRequest();
                
                xhr.upload.addEventListener('progress', (e) => {
                    if (e.lengthComputable) {
                        const percent = Math.round((e.loaded / e.total) * 100);
                        progressFill.style.width = percent + '%';
                        progressFill.textContent = percent + '%';
                        progressText.textContent = `Enviando: ${(e.loaded / 1024).toFixed(0)} KB de ${(e.total / 1024).toFixed(0)} KB`;
                    }
                });

                xhr.addEventListener('load', async function() {
                    if (xhr.status === 200) {
                        const result = JSON.parse(xhr.responseText);
                        
                        if (result.status === 'ok') {
                            showStatus('✅ Firmware enviado! ESP32 reiniciando...', 'success');
                            progressText.textContent = '✅ Upload completo! Aguardando reinicialização...';
                            
                            setTimeout(async () => {
                                showStatus('🔄 Tentando reconectar...', 'warning');
                                await waitForReconnect();
                            }, 3000);
                        } else {
                            showStatus('❌ Erro: ' + (result.message || 'Falha no upload'), 'error');
                            uploadBtn.disabled = false;
                        }
                    } else {
                        showStatus('❌ Erro HTTP: ' + xhr.status, 'error');
                        uploadBtn.disabled = false;
                    }
                });

                xhr.addEventListener('error', function() {
                    showStatus('❌ Erro de rede durante o upload!', 'error');
                    uploadBtn.disabled = false;
                });

                xhr.addEventListener('timeout', function() {
                    showStatus('❌ Timeout! Verifique a conexão.', 'error');
                    uploadBtn.disabled = false;
                });

                xhr.open('POST', '/update');
                xhr.timeout = 60000;
                xhr.send(formData);

            } catch (error) {
                console.error('Erro:', error);
                showStatus('❌ Erro: ' + error.message, 'error');
                uploadBtn.disabled = false;
            }
        }

        async function waitForReconnect() {
            const maxAttempts = 30;
            let attempt = 0;

            const checkConnection = setInterval(async () => {
                attempt++;
                progressText.textContent = `Tentativa ${attempt}/${maxAttempts} de reconexão...`;

                try {
                    const response = await fetch('/api/info', { 
                        method: 'GET',
                        cache: 'no-cache'
                    });
                    
                    if (response.ok) {
                        clearInterval(checkConnection);
                        showStatus('✅ Reconectado! Atualização concluída com sucesso!', 'success');
                        progressText.textContent = '✅ ESP32 online! Redirecionando...';
                        
                        setTimeout(() => {
                            window.location.href = '/';
                        }, 2000);
                    }
                } catch (error) {
                    if (attempt >= maxAttempts) {
                        clearInterval(checkConnection);
                        showStatus('⚠️ Não foi possível reconectar automaticamente. Recarregue a página manualmente.', 'warning');
                        progressText.textContent = 'Tente recarregar a página em alguns segundos.';
                    }
                }
            }, 1000);
        }

        function showStatus(message, type) {
            statusMessage.className = 'status-message active status-' + type;
            statusMessage.textContent = message;
        }
    </script>
</body>
</html>
)rawliteral";
  return html;
}

// ============================================================================
// CONTINUA NA PARTE 4 (WebServer Endpoints + Setup + Loop)
// ============================================================================
// ============================================================================
// PARTE 4 FINAL - WEBSERVER ENDPOINTS + SETUP + LOOP
// ============================================================================

// ============================================================================
// CONFIGURAÇÃO DOS ENDPOINTS DO WEBSERVER
// ============================================================================

void setupWebServer() {
  Serial.println("🌐 Configurando Web Server...");

  // ========== PÁGINAS PRINCIPAIS ==========
  
  server.on("/", HTTP_GET, []() {
    server.send(200, "text/html", getMainHTML());
  });

  server.on("/banka", HTTP_GET, []() {
    server.send(200, "text/html", getBankAHTML());
  });

  server.on("/bankb", HTTP_GET, []() {
    server.send(200, "text/html", getBankBHTML());
  });

  server.on("/update", HTTP_GET, []() {
    server.send(200, "text/html", getUpdateHTML());
  });

  // ========== API - CONFIGURAÇÕES DE BANCOS ==========

  server.on("/api/banka/config", HTTP_GET, []() {
    String json = getBankJSON(bankA);
    server.send(200, "application/json", json);
  });

  server.on("/api/bankb/config", HTTP_GET, []() {
    String json = getBankJSON(bankB);
    server.send(200, "application/json", json);
  });

  server.on("/api/banka/save", HTTP_POST, []() {
    if (server.hasArg("plain")) {
      String json = server.arg("plain");
      Serial.println("\n📥 Salvando Banco A via API...");
      
      if (parseBankJSON(json, bankA)) {
        saveBankToPreferences(bankA, "bankA");
        server.send(200, "application/json", "{\"status\":\"ok\",\"message\":\"Banco A salvo com sucesso!\"}");
      } else {
        server.send(400, "application/json", "{\"status\":\"error\",\"message\":\"Erro ao processar JSON\"}");
      }
    } else {
      server.send(400, "application/json", "{\"status\":\"error\",\"message\":\"Nenhum dado recebido\"}");
    }
  });

  server.on("/api/bankb/save", HTTP_POST, []() {
    if (server.hasArg("plain")) {
      String json = server.arg("plain");
      Serial.println("\n📥 Salvando Banco B via API...");
      
      if (parseBankJSON(json, bankB)) {
        saveBankToPreferences(bankB, "bankB");
        server.send(200, "application/json", "{\"status\":\"ok\",\"message\":\"Banco B salvo com sucesso!\"}");
      } else {
        server.send(400, "application/json", "{\"status\":\"error\",\"message\":\"Erro ao processar JSON\"}");
      }
    } else {
      server.send(400, "application/json", "{\"status\":\"error\",\"message\":\"Nenhum dado recebido\"}");
    }
  });

  server.on("/api/update", HTTP_POST, []() {
    if (server.hasArg("plain")) {
      String json = server.arg("plain");
      Serial.println("\n📝 Atualizando banco atual via API...");
      
      if (parseBankJSON(json, *currentBank)) {
        // ✅ CORREÇÃO: Salvar após atualizar
        saveCurrentBank();
        server.send(200, "application/json", "{\"status\":\"ok\",\"message\":\"Configuração atualizada!\"}");
      } else {
        server.send(400, "application/json", "{\"status\":\"error\",\"message\":\"Erro ao processar JSON\"}");
      }
    } else {
      server.send(400, "application/json", "{\"status\":\"error\",\"message\":\"Nenhum dado recebido\"}");
    }
  });

  server.on("/api/switchbank", HTTP_POST, []() {
    if (server.hasArg("plain")) {
      String json = server.arg("plain");
      int bankIndex = json.indexOf("\"bank\":") + 7;
      int bankValue = json.substring(bankIndex, bankIndex + 1).toInt();
      
      if (bankValue == 0) {
        currentBankIndex = 0;
        currentBank = &bankA;
      } else {
        currentBankIndex = 1;
        currentBank = &bankB;
      }
      
      preferences.putUChar("currentBank", currentBankIndex);
      displayNeedsUpdate = true;
      updateLEDsForCurrentBank();
      
      Serial.print("🔄 Banco alterado via API para: ");
      Serial.println(currentBankIndex == 0 ? "A" : "B");
      
      server.send(200, "application/json", "{\"status\":\"ok\"}");
    }
  });

  // ========== API - BLE ==========

  server.on("/api/ble/status", HTTP_GET, []() {
    String json = "{";
    json += "\"enabled\":" + String(bleEnabled ? "true" : "false") + ",";
    json += "\"connected\":" + String((bleServerConnected || bleClientConnected) ? "true" : "false") + ",";
    json += "\"device_name\":\"" + String(bleDeviceName) + "\"";
    json += "}";
    server.send(200, "application/json", json);
  });

  server.on("/api/ble/enable", HTTP_POST, []() {
    enableBLE();
    bleConfig.enabledOnBoot = true;
    saveBLEConfig();
    server.send(200, "application/json", "{\"status\":\"ok\",\"message\":\"BLE ativado\"}");
  });

  server.on("/api/ble/disable", HTTP_POST, []() {
    disableBLE();
    bleConfig.enabledOnBoot = false;
    saveBLEConfig();
    server.send(200, "application/json", "{\"status\":\"ok\",\"message\":\"BLE desativado\"}");
  });

  server.on("/api/ble/scan", HTTP_POST, []() {
    scanBLEDevices();
    server.send(200, "application/json", "{\"status\":\"ok\",\"message\":\"Scan iniciado\"}");
  });

  server.on("/api/ble/devices", HTTP_GET, []() {
    String json = "[";
    for (size_t i = 0; i < bleDevices.size(); i++) {
      if (i > 0) json += ",";
      json += "{";
      json += "\"name\":\"" + bleDevices[i].name + "\",";
      json += "\"address\":\"" + bleDevices[i].address + "\",";
      json += "\"rssi\":" + String(bleDevices[i].rssi);
      json += "}";
    }
    json += "]";
    server.send(200, "application/json", json);
  });

  server.on("/api/ble/connect", HTTP_POST, []() {
    if (server.hasArg("plain")) {
      String json = server.arg("plain");
      int addrStart = json.indexOf("\"address\":\"") + 11;
      int addrEnd = json.indexOf("\"", addrStart);
      String address = json.substring(addrStart, addrEnd);
      
      if (connectToBLEDevice(address)) {
        server.send(200, "application/json", "{\"status\":\"ok\",\"message\":\"Conectado com sucesso\"}");
      } else {
        server.send(500, "application/json", "{\"status\":\"error\",\"message\":\"Falha ao conectar\"}");
      }
    } else {
      server.send(400, "application/json", "{\"status\":\"error\",\"message\":\"Endereço não fornecido\"}");
    }
  });

  server.on("/api/ble/disconnect", HTTP_POST, []() {
    disconnectBLEDevice();
    server.send(200, "application/json", "{\"status\":\"ok\",\"message\":\"Desconectado\"}");
  });

  server.on("/api/ble/config", HTTP_GET, []() {
    String json = "{";
    json += "\"auto_connect\":" + String(bleConfig.autoConnect ? "true" : "false");
    json += "}";
    server.send(200, "application/json", json);
  });

  server.on("/api/ble/config", HTTP_POST, []() {
    if (server.hasArg("plain")) {
      String json = server.arg("plain");
      
      int autoConnectStart = json.indexOf("\"auto_connect\":") + 15;
      int autoConnectEnd = json.indexOf(",", autoConnectStart);
      if (autoConnectEnd == -1) autoConnectEnd = json.indexOf("}", autoConnectStart);
      
      String autoConnectStr = json.substring(autoConnectStart, autoConnectEnd);
      autoConnectStr.trim();
      bleConfig.autoConnect = (autoConnectStr == "true");
      
      saveBLEConfig();
      
      server.send(200, "application/json", "{\"status\":\"ok\",\"message\":\"Configuração BLE salva\"}");
    } else {
      server.send(400, "application/json", "{\"status\":\"error\",\"message\":\"Dados inválidos\"}");
    }
  });

  // ========== API - TESTES ==========

  server.on("/api/test", HTTP_POST, []() {
    if (server.hasArg("plain")) {
      String json = server.arg("plain");
      int buttonIndex = json.substring(json.indexOf("\"button\":") + 9).toInt();
      
      if (buttonIndex >= 0 && buttonIndex < NUM_BUTTONS) {
        sendMIDI(buttonIndex, true);
        updateLED(buttonIndex, true);
        server.send(200, "application/json", "{\"status\":\"ok\"}");
      } else {
        server.send(400, "application/json", "{\"status\":\"error\",\"message\":\"Índice inválido\"}");
      }
    }
  });

  server.on("/api/testrelease", HTTP_POST, []() {
    if (server.hasArg("plain")) {
      String json = server.arg("plain");
      int buttonIndex = json.substring(json.indexOf("\"button\":") + 9).toInt();
      
      if (buttonIndex >= 0 && buttonIndex < NUM_BUTTONS) {
        sendMIDI(buttonIndex, false);
        updateLEDsForCurrentBank();
        server.send(200, "application/json", "{\"status\":\"ok\"}");
      } else {
        server.send(400, "application/json", "{\"status\":\"error\",\"message\":\"Índice inválido\"}");
      }
    }
  });

  server.on("/api/select", HTTP_POST, []() {
    if (server.hasArg("plain")) {
      String json = server.arg("plain");
      int buttonIndex = json.substring(json.indexOf("\"button\":") + 9).toInt();
      
      if (buttonIndex >= 0 && buttonIndex < NUM_BUTTONS) {
        currentDisplayButton = buttonIndex;
        displayNeedsUpdate = true;
        updateLEDsForCurrentBank();
        server.send(200, "application/json", "{\"status\":\"ok\"}");
      } else {
        server.send(400, "application/json", "{\"status\":\"error\",\"message\":\"Índice inválido\"}");
      }
    }
  });

  server.on("/api/showall", HTTP_POST, []() {
    updateAllLEDsWithColors();
    server.send(200, "application/json", "{\"status\":\"ok\",\"message\":\"LEDs atualizados\"}");
  });

  server.on("/api/updateLEDs", HTTP_POST, []() {
    if (server.hasArg("plain")) {
      String json = server.arg("plain");
      int buttonIndex = json.substring(json.indexOf("\"button\":") + 9).toInt();
      
      if (buttonIndex >= 0 && buttonIndex < NUM_BUTTONS) {
        updateLEDsForCurrentBank();
        server.send(200, "application/json", "{\"status\":\"ok\"}");
      }
    }
  });

  server.on("/api/updateDisplay", HTTP_POST, []() {
    displayNeedsUpdate = true;
    server.send(200, "application/json", "{\"status\":\"ok\"}");
  });

  // ========== API - INFORMAÇÕES ==========

  server.on("/api/info", HTTP_GET, []() {
    String json = "{";
    json += "\"ip\":\"" + WiFi.softAPIP().toString() + "\",";
    json += "\"connected_clients\":" + String(WiFi.softAPgetStationNum()) + ",";
    json += "\"current_button\":" + String(currentDisplayButton) + ",";
    json += "\"current_bank\":\"" + String(currentBankIndex == 0 ? "A" : "B") + "\",";
    json += "\"num_buttons\":" + String(NUM_BUTTONS) + ",";
    json += "\"firmware\":\"v5.1-BLE\"";
    json += "}";
    server.send(200, "application/json", json);
  });

  server.on("/api/firmwareinfo", HTTP_GET, []() {
    String json = "{";
    json += "\"version\":\"v5.1-BLE\",";
    json += "\"current_bank\":\"" + String(currentBankIndex == 0 ? "A" : "B") + "\",";
    json += "\"bank_a_name\":\"" + String(bankA.bankName) + "\",";
    json += "\"bank_b_name\":\"" + String(bankB.bankName) + "\",";
    json += "\"num_buttons\":" + String(NUM_BUTTONS) + ",";
    json += "\"num_ccs\":4,";
    json += "\"connected_clients\":" + String(WiFi.softAPgetStationNum()) + ",";
    json += "\"ip\":\"" + WiFi.softAPIP().toString() + "\",";
    json += "\"free_heap\":" + String(ESP.getFreeHeap()) + ",";
    json += "\"total_heap\":" + String(ESP.getHeapSize()) + ",";
    json += "\"flash_size\":" + String(ESP.getFlashChipSize()) + ",";
    json += "\"ble_enabled\":" + String(bleEnabled ? "true" : "false") + ",";
    json += "\"ble_connected\":" + String((bleServerConnected || bleClientConnected) ? "true" : "false");
    json += "}";
    server.send(200, "application/json", json);
  });

  // ========== OTA UPDATE ==========

  server.on("/update", HTTP_POST, []() {
    // ✅ CORREÇÃO: Delay antes do restart para enviar resposta
    if (Update.hasError()) {
      server.send(500, "application/json", "{\"status\":\"error\",\"message\":\"Falha na atualização\"}");
    } else {
      server.send(200, "application/json", "{\"status\":\"ok\",\"message\":\"Atualização concluída! Reiniciando...\"}");
      delay(500); // ✅ CRÍTICO: Aguarda envio da resposta
      ESP.restart();
    }
  }, []() {
    HTTPUpload& upload = server.upload();
    
    if (upload.status == UPLOAD_FILE_START) {
      Serial.println("\n🔄 ===== INÍCIO DA ATUALIZAÇÃO OTA =====");
      Serial.print("📦 Arquivo: ");
      Serial.println(upload.filename);
      
      if (!Update.begin(UPDATE_SIZE_UNKNOWN)) {
        Update.printError(Serial);
      } else {
        Serial.println("✅ Atualização iniciada");
      }
      
    } else if (upload.status == UPLOAD_FILE_WRITE) {
      if (Update.write(upload.buf, upload.currentSize) != upload.currentSize) {
        Update.printError(Serial);
      } else {
        // Progresso a cada 10%
        static size_t lastProgress = 0;
        size_t progress = (Update.progress() * 100) / Update.size();
        if (progress >= lastProgress + 10) {
          Serial.print("📊 Progresso: ");
          Serial.print(progress);
          Serial.println("%");
          lastProgress = progress;
        }
      }
      
    } else if (upload.status == UPLOAD_FILE_END) {
      if (Update.end(true)) {
        Serial.println("\n✅ ===== ATUALIZAÇÃO CONCLUÍDA COM SUCESSO =====");
        Serial.print("📏 Tamanho total: ");
        Serial.print(upload.totalSize);
        Serial.println(" bytes");
      } else {
        Serial.println("\n❌ ===== ERRO NA ATUALIZAÇÃO =====");
        Update.printError(Serial);
      }
    }
  });

  server.begin();
  Serial.println("✅ Web Server iniciado!");
}

// ============================================================================
// SETUP
// ============================================================================

void setup() {
  Serial.begin(115200);
  delay(1000);
  
  Serial.println("\n\n");
  Serial.println("╔════════════════════════════════════════════════════════════╗");
  Serial.println("║     MIDI CONTROLLER W&R - VERSÃO 5.1 BLE CORRIGIDO        ║");
  Serial.println("║     ESP32-S3 + Display ST7789 + Neopixel + BLE MIDI       ║");
  Serial.println("║     Dual PC System + 4 CCs por botão + OTA Updates        ║");
  Serial.println("╚════════════════════════════════════════════════════════════╝");
  Serial.println();

  // Inicializar Preferences
  Serial.println("💾 Inicializando EEPROM (Preferences)...");
  preferences.begin("midi-config", false);
  Serial.println("✅ Preferences inicializado");

  // Carregar configurações
  loadBanks();
  loadBLEConfig();

  // Inicializar Display
  Serial.println("\n📺 Inicializando Display ST7789...");
  initializeDisplay();
  showSplashScreen();

  // Inicializar LEDs
  Serial.println("\n💡 Inicializando Neopixel LEDs...");
  initializeNeopixel();
  updateLEDsForCurrentBank();

  // Inicializar MIDI Serial
  Serial.println("\n🎹 Inicializando MIDI Serial...");
  MIDI_SERIAL.begin(31250, SERIAL_8N1, -1, MIDI_SERIAL_TX);
  Serial.println("✅ MIDI Serial TX inicializado (GPIO 39, 31250 baud)");

  // Configurar botões
  Serial.println("\n🔘 Configurando botões físicos...");
  for (int i = 0; i < NUM_BUTTONS; i++) {
    pinMode(buttonPins[i], INPUT_PULLUP);
    Serial.print("  Botão ");
    Serial.print(i + 1);
    Serial.print(" → GPIO ");
    Serial.println(buttonPins[i]);
  }
  Serial.println("✅ Botões configurados");

  // Inicializar BLE (se habilitado)
  if (bleConfig.enabledOnBoot) {
    Serial.println("\n🔵 BLE configurado para iniciar automaticamente...");
    enableBLE();
    
    if (bleConfig.autoConnect && strlen(bleConfig.lastDeviceMAC) > 0) {
      Serial.println("🔄 Tentando reconectar ao último dispositivo...");
      delay(2000);
      connectToBLEDevice(String(bleConfig.lastDeviceMAC));
    }
  } else {
    Serial.println("\n⚪ BLE desativado (pode ser ativado via interface web)");
  }

  // Configurar WiFi AP
  Serial.println("\n📡 Configurando WiFi Access Point...");
  WiFi.mode(WIFI_AP);
  WiFi.softAPConfig(local_IP, gateway, subnet);
  
  if (WiFi.softAP(ssid, password)) {
    Serial.println("✅ WiFi AP iniciado:");
    Serial.print("   SSID: ");
    Serial.println(ssid);
    Serial.print("   Senha: ");
    Serial.println(password);
    Serial.print("   IP: ");
    Serial.println(WiFi.softAPIP());
  } else {
    Serial.println("❌ ERRO ao iniciar WiFi AP!");
  }

  // Configurar Web Server
  Serial.println("\n🌐 Configurando Web Server...");
  setupWebServer();

  // Display inicial
  displayNeedsUpdate = true;

  Serial.println("\n╔════════════════════════════════════════════════════════════╗");
  Serial.println("║            ✅ SISTEMA INICIALIZADO COM SUCESSO             ║");
  Serial.println("╚════════════════════════════════════════════════════════════╝");
  Serial.println();
  Serial.println("📊 INFORMAÇÕES DO SISTEMA:");
  Serial.print("   Banco Ativo: ");
  Serial.println(currentBankIndex == 0 ? "A" : "B");
  Serial.print("   Número de Botões: ");
  Serial.println(NUM_BUTTONS);
  Serial.print("   CCs por Botão: 4");
  Serial.println();
  Serial.print("   WiFi SSID: ");
  Serial.println(ssid);
  Serial.print("   Acesse: http://");
  Serial.println(WiFi.softAPIP());
  Serial.println();
  Serial.print("   BLE Status: ");
  Serial.println(bleEnabled ? "ATIVO" : "DESATIVADO");
  if (bleEnabled && (bleServerConnected || bleClientConnected)) {
    Serial.print("   BLE Conectado: ");
    Serial.println(bleDeviceName);
  }
  Serial.println();
  Serial.print("   Heap Livre: ");
  Serial.print(ESP.getFreeHeap());
  Serial.println(" bytes");
  Serial.print("   Flash Total: ");
  Serial.print(ESP.getFlashChipSize());
  Serial.println(" bytes");
  Serial.println();
  Serial.println("🎛️ CONTROLES:");
  Serial.println("   • Pressione botão: Envia MIDI");
  Serial.println("   • Segure Botão 1 (3s): Modo busca BLE");
  Serial.print("   • Segure Botão ");
  Serial.print(NUM_BUTTONS);
  Serial.println(" (2s): Troca banco A↔B");
  Serial.println();
  Serial.println("═══════════════════════════════════════════════════════════════");
  Serial.println();
}

// ============================================================================
// LOOP
// ============================================================================

void loop() {
  // Web Server
  server.handleClient();

  // Verificar botões
  checkButtons();
  
  // Verificar modo de scan BLE
  checkBLEScanMode();
  
  // Verificar troca de banco (se não estiver em scan mode)
  if (!bleScanMode) {
    checkBankSwitch();
  }

  // Tentar auto-reconexão BLE
  tryAutoReconnectBLE();

  // Atualizar display se necessário
  if (displayNeedsUpdate) {
    if (bleScanMode) {
      showBLEScanScreen();
    } else {
      drawButtonDisplay(currentDisplayButton);
    }
    displayNeedsUpdate = false;
  }

  // Pequeno delay para estabilidade
  delay(10);
}

// ============================================================================
// FIM DO CÓDIGO - VERSÃO 5.1 BLE COMPLETO CORRIGIDO
// ============================================================================
