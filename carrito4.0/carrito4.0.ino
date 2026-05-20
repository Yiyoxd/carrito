#include <Wire.h> 
#include <LiquidCrystal_I2C.h>
#include <WiFi.h>

LiquidCrystal_I2C lcd(0x27, 16, 2); 

// Declaración del Servidor TCP en el puerto 8080
WiFiServer server(8080);
WiFiClient client;

// Pines Motores (Puente H)
int IN1 = 26; int IN2 = 27; int IN3 = 14; int IN4 = 12;

const int pinSensor = 18; 
volatile long contadorPulsos = 0; 
const float CM_POR_PULSO = 1.02; // Calibrar según el diámetro de tu rueda

bool enModoAuto = false;
String tramaRecibida = "";

struct Segmento {
  int distancia;
  int angulo;
};
Segmento ruta[100]; 
int totalSegmentos = 0;

void IRAM_ATTR contarPulso() {
  contadorPulsos++;
}

void setup() {
  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  
  pinMode(pinSensor, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(pinSensor), contarPulso, FALLING);

  lcd.init();
  lcd.backlight();
  lcd.setCursor(0, 0);
  lcd.print("ESP32 CAR READY");
  
  stopCar();
  
  // Levantar red Wi-Fi propia del Carrito de forma abierta para evitar problemas de compatibilidad
  // SSID: ESP32_CAR_WIFI, sin contraseña
  WiFi.softAP("ESP32_CAR_WIFI");
  server.begin();
  
  lcd.setCursor(0, 1);
  lcd.print("IP: 192.168.4.1");
}

void loop() { 
  if (!client || !client.connected()) {
    client = server.available();
  }

  if (client && client.connected()) {
    while (client.available()) {
      char c = client.read();
      
      if (c == 'S') { // Parada de emergencia inmediata
        stopCar();
        enModoAuto = false;
        tramaRecibida = "";
        lcd.clear();
        lcd.print("STOPPED");
      } else {
        tramaRecibida += c;
        if (tramaRecibida.endsWith("END")) {
          decodificarRuta(tramaRecibida);
          tramaRecibida = ""; 
          ejecutarRutaAutonoma();
        }
      }
    }
  }
}

void decodificarRuta(String trama) {
  totalSegmentos = 0;
  int inicioPunto = trama.indexOf(';');
  while (inicioPunto != -1 && totalSegmentos < 100) {
    int finPunto = trama.indexOf(';', inicioPunto + 1);
    if (finPunto == -1) break;
    String fragmento = trama.substring(inicioPunto + 1, finPunto);
    if (fragmento.startsWith("D:")) {
      int comaIndex = fragmento.indexOf(',');
      ruta[totalSegmentos].distancia = fragmento.substring(2, comaIndex).toInt();
      ruta[totalSegmentos].angulo = fragmento.substring(comaIndex + 3).toInt();
      totalSegmentos++;
    }
    inicioPunto = finPunto;
  }
}

void ejecutarRutaAutonoma() {
  enModoAuto = true;
  for (int i = 0; i < totalSegmentos; i++) {
    if (!enModoAuto) break;

    // 1. Girar
    ejecutarGiro(ruta[i].angulo);

    // 2. Avanzar
    contadorPulsos = 0; 
    float distRecorrida = 0;
    forward();

    while (distRecorrida < ruta[i].distancia) {
      if (client && client.connected() && client.available() && client.read() == 'S') {
        enModoAuto = false;
        break;
      }
      distRecorrida = contadorPulsos * CM_POR_PULSO;
      
      lcd.setCursor(0, 0);
      lcd.print("Seg: "); lcd.print(i+1);
      lcd.setCursor(0, 1);
      lcd.print("Faltan: "); lcd.print(ruta[i].distancia - distRecorrida, 1); lcd.print("cm ");
      delay(20);
    }
    stopCar();
    delay(400); // Pausa de estabilidad
  }
  lcd.clear();
  lcd.print("RUTA FINALIZADA");
}

void ejecutarGiro(int grados) {
  if (abs(grados) < 5) return; // Ignorar giros despreciables
  
  // Calibración: Ajusta este 8 según tus motores y voltaje
  int tiempoGiro = abs(grados) * 8; 
  
  if (grados > 0) right();
  else left();
  
  delay(tiempoGiro);
  stopCar();
  delay(300);
}

void forward(){ digitalWrite(IN1,1); digitalWrite(IN2,0); digitalWrite(IN3,1); digitalWrite(IN4,0); }
void back(){ digitalWrite(IN1,0); digitalWrite(IN2,1); digitalWrite(IN3,0); digitalWrite(IN4,1); }
void left(){ digitalWrite(IN1,0); digitalWrite(IN2,1); digitalWrite(IN3,1); digitalWrite(IN4,0); }
void right(){ digitalWrite(IN1,1); digitalWrite(IN2,0); digitalWrite(IN3,0); digitalWrite(IN4,1); }
void stopCar(){ digitalWrite(IN1,0); digitalWrite(IN2,0); digitalWrite(IN3,0); digitalWrite(IN4,0); }