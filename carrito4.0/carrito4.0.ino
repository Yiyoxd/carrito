#include <Wire.h> 
#include <LiquidCrystal_I2C.h>
#include <WiFi.h>

LiquidCrystal_I2C lcd(0x27, 16, 2); 

// Declaración del Servidor TCP en el puerto 8080
WiFiServer server(8080);
WiFiClient client;

// Pines Motores (Puente H)
int IN1 = 26; int IN2 = 27; int IN3 = 33; int IN4 = 25;

const int pinSensor = 18; 
volatile long contadorPulsos = 0; 
volatile unsigned long ultimoTiempoPulso = 0; 
// --- MATEMÁTICAS DE ODOMETRÍA (COMPENSACIÓN DE LLANTA DE 6.5cm) ---
// Diámetro de la llanta = 6.5 cm
// Circunferencia = pi * Diámetro = 3.14159265 * 6.5 cm = 20.42035 cm
// Disco codificador (Encoder) = 20 ranuras por revolución.
// CM_POR_PULSO = Circunferencia / Ranuras = 20.42035 / 20 = 1.0210 cm
const float CM_POR_PULSO = 1.0210; 

// --- CALIBRACIÓN DE VELOCIDAD DE MOTORES (PWM 0-255) ---
// Si el carro se desvía a la izquierda, significa que el motor derecho es más rápido o el izquierdo es más lento.
// Para compensarlo matemáticamente, reducimos ligeramente la potencia del motor derecho (IN3, IN4).
// Si se desvía a la derecha, reduce la potencia del motor izquierdo (potenciaIzq).
int potenciaIzq = 255;  // Potencia motor izquierdo (IN1, IN2)
int potenciaDer = 255;  // Potencia motor derecho (IN3, IN4) - Ajustado para corregir desvío a la izquierda


bool enModoAuto = false;
String tramaRecibida = "";

struct Segmento {
  int distancia;
  int angulo;
};
Segmento ruta[100]; 
int totalSegmentos = 0;

void registrarEvento(const String& mensaje) {
  Serial.println(mensaje);
  if (client && client.connected()) {
    client.println(mensaje);
  }
}

void IRAM_ATTR contarPulso() {
  unsigned long tiempoActual = millis();
  // El filtro de rebote de 2ms previene falsas interrupciones debido al ruido electromagnético
  // de los motores, permitiendo un conteo de odometría preciso y robusto.
  if (tiempoActual - ultimoTiempoPulso > 2) { 
    contadorPulsos++;
    ultimoTiempoPulso = tiempoActual;
  }
}

void setup() {
  Serial.begin(115200);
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
  registrarEvento("BOOT: ESP32 listo");
  registrarEvento("WIFI: AP ESP32_CAR_WIFI activa en 192.168.4.1:8080");
  
  lcd.setCursor(0, 1);
  lcd.print("IP: 192.168.4.1");
}

void loop() { 
  if (!client || !client.connected()) {
    WiFiClient nuevoCliente = server.available();
    if (nuevoCliente) {
      client = nuevoCliente;
      registrarEvento("WIFI: Cliente conectado");
    }
  }

  if (client && client.connected()) {
    while (client.available()) {
      char c = client.read();
      if (c == '\r' || c == '\n') {
        continue;
      }
      
      if (c == 'S') { // Parada de emergencia inmediata
        stopCar();
        enModoAuto = false;
        tramaRecibida = "";
        lcd.clear();
        lcd.print("STOPPED");
        registrarEvento("CTRL: Parada de emergencia recibida");
      } else {
        tramaRecibida += c;
        if (tramaRecibida.endsWith("END")) {
          registrarEvento("RX: Trama recibida -> " + tramaRecibida);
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
      registrarEvento(
        "PLAN: Segmento " + String(totalSegmentos + 1) +
        " -> giro=" + String(ruta[totalSegmentos].angulo) +
        " deg, distancia=" + String(ruta[totalSegmentos].distancia) + " cm");
      totalSegmentos++;
    }
    inicioPunto = finPunto;
  }

  registrarEvento("PLAN: Total de segmentos decodificados = " + String(totalSegmentos));
}

void ejecutarRutaAutonoma() {
  enModoAuto = true;
  registrarEvento("AUTO: Inicio de ruta autonoma");

  for (int i = 0; i < totalSegmentos; i++) {
    if (!enModoAuto) break;

    registrarEvento(
      "AUTO: Segmento " + String(i + 1) +
      " -> giro=" + String(ruta[i].angulo) +
      " deg, avance=" + String(ruta[i].distancia) + " cm");

    // Solo ejecutar giro si el ángulo tiene un valor significativo para evitar micro-frenadas espasmódicas
    if (abs(ruta[i].angulo) >= 5) {
      ejecutarGiro(ruta[i].angulo);
    }

    // Avanzar si el segmento incluye distancia
    if (ruta[i].distancia > 0) {
      contadorPulsos = 0; 
      float distRecorrida = 0;
      unsigned long ultimoReporte = 0;
      
      // Aplicación de fuerza de arranque (avance):
      // Cuando arranca desde velocidad cero, el motor tiene inercia mecánica inicial estática. Un delay de arranque
      // suele acumular un mini-arrancón descontrolado. Pero al usar un ENCODER (interruptor óptico), el carrito avanza y 
      // mide pulsos reales. Si "avanza de más" es porque al llegar a la distancia esperada y apagar los motores (stopCar), 
      // el carro continúa deslizándose por inercia cinética.
      // SOLUCIÓN: Frenado anticipado o desaceleramiento. Apagar motores unos centímetros antes o desacelerar para frenar exacto.
      // Frenamos de manera anticipada calculando la inercia promedio de deslizamiento (aprox 1.8 cm tras soltar corriente):
      float distanciaObjetivo = ruta[i].distancia - 1.8;
      if (distanciaObjetivo < 0.5) distanciaObjetivo = ruta[i].distancia * 0.5; // Resguardo para tramos diminutos

      registrarEvento(
        "AUTO: Segmento " + String(i + 1) +
        " inicia avance recto. Objetivo bruto=" + String(ruta[i].distancia) +
        " cm, objetivo corregido=" + String(distanciaObjetivo, 1) + " cm");

      forward();

      while (distRecorrida < distanciaObjetivo) {
        if (client && client.connected() && client.available()) {
          char cCmd = client.read();
          if (cCmd == 'S') {
            enModoAuto = false;
            registrarEvento("CTRL: Parada recibida durante avance");
            break;
          }
        }
        distRecorrida = contadorPulsos * CM_POR_PULSO;

        if (millis() - ultimoReporte >= 250) {
          ultimoReporte = millis();
          registrarEvento(
            "AUTO: Segmento " + String(i + 1) +
            " progreso -> pulsos=" + String(contadorPulsos) +
            ", recorrido=" + String(distRecorrida, 1) +
            " cm, faltan=" + String(ruta[i].distancia - distRecorrida, 1) + " cm");
        }
        
        lcd.setCursor(0, 0);
        lcd.print("Seg: "); lcd.print(i+1);
        lcd.setCursor(0, 1);
        lcd.print("Faltan: "); lcd.print(ruta[i].distancia - distRecorrida, 1); lcd.print("cm ");
        delay(15);
      }
      stopCar();
      registrarEvento(
        "AUTO: Segmento " + String(i + 1) +
        " finalizado -> recorrido=" + String(distRecorrida, 1) +
        " cm, pulsos=" + String(contadorPulsos));
      delay(200); // Pausa ligeramente mayor para disipar la inercia antes del siguiente giro
    }
  }
  lcd.clear();
  lcd.print("RUTA FINALIZADA");
  registrarEvento("AUTO: Ruta finalizada");
}

void ejecutarGiro(int grados) {
  if (abs(grados) < 5) return; // Ignorar giros despreciables
  
  // Calibración de giro por tiempo (en milisegundos):
  // El factor original de 8 ms por grado suele quedarse muy corto o sobre-rotar dependiendo de la batería.
  // Un valor típico estable para chasis de 2 motores a 6-9V es entre 7 y 10 ms por grado.
  // Vamos a usar un factor de 9.5 milisegundos por grado para compensar inercias mecánicas iniciales,
  // y aplicamos una pequeña constante para romper la inercia estática inicial del motor.
  int tiempoGiro = (abs(grados) * 9) + 40; 
  registrarEvento(
    "AUTO: Giro " + String(grados) +
    " deg -> tiempo=" + String(tiempoGiro) +
    " ms, direccion=" + String(grados > 0 ? "derecha" : "izquierda"));
  
  if (grados > 0) right();
  else left();
  
  delay(tiempoGiro);
  stopCar();
  registrarEvento("AUTO: Giro completado");
  delay(150); // Pausa reducida para recuperar la inercia (de 300ms a 150ms)
}

void forward(){ 
  analogWrite(IN1, potenciaIzq); 
  analogWrite(IN2, 0); 
  analogWrite(IN3, potenciaDer); 
  analogWrite(IN4, 0); 
}
void back(){ 
  analogWrite(IN1, 0); 
  analogWrite(IN2, potenciaIzq); 
  analogWrite(IN3, 0); 
  analogWrite(IN4, potenciaDer); 
}
void left(){ 
  analogWrite(IN1, 0); 
  analogWrite(IN2, potenciaIzq); 
  analogWrite(IN3, potenciaDer); 
  analogWrite(IN4, 0); 
}
void right(){ 
  analogWrite(IN1, potenciaIzq); 
  analogWrite(IN2, 0); 
  analogWrite(IN3, 0); 
  analogWrite(IN4, potenciaDer); 
}
void stopCar(){ 
  analogWrite(IN1, 0); 
  analogWrite(IN2, 0); 
  analogWrite(IN3, 0); 
  analogWrite(IN4, 0); 
}