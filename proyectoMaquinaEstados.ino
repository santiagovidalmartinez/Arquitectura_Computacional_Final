/**
 * @file proyectoMaquinaEstados.ino
 * @brief Sistema de confort térmico y control de acceso (RFID + clave) con Arduino Mega 2560.
 * @details Arquitectura Computacional - Universidad del Cauca.
 *  - Máquina de estados: StateMachineLib (Luis Llamas).
 *  - Tareas asíncronas: AsyncTaskLib (Luis Llamas).
 *  - Acceso: tarjeta RFID (MFRC522) y luego clave por teclado matricial.
 *  - Usuarios (UID, clave, perfil) almacenados en EEPROM.
 *  - Puerta: sensor de efecto Hall. Tiempo: millis() (sin RTC).
 *  - Confort: PMV calculado con el modelo de Fanger (ISO 7730) a partir de DHT11.
 * @version 2.0
 * @date 2026-11
 *
 * @mainpage Sistema de confort térmico y control de acceso
 * Estados: INIT, MONITOREO_AMBIENTAL, BLOQUEADO, ALARMA, PMV_ALTO, PMV_BAJO.
 * Ver el informe del proyecto para los diagramas de flujo y de estados.
 */

#include "StateMachineLib.h"
#include "AsyncTaskLib.h"
#include <LiquidCrystal.h>
#include <Keypad.h>
#include <EEPROM.h>
#include <SPI.h>
#include <MFRC522.h>
#include "DHT.h"
#include <math.h>
#include <string.h>

/** @defgroup pines Definición de pines
 *  @{ */
#define PIN_LED_RED     25  ///< LED rojo (RGB)
#define PIN_LED_GREEN   23  ///< LED verde (RGB)
#define PIN_LED_BLUE    24  ///< LED azul (RGB)
#define PIN_LUZ         A0  ///< Fotorresistencia (entrada analógica)
#define DHTPIN          22  ///< Sensor DHT11
#define DHTTYPE         DHT11
#define BUZZER_PIN      7   ///< Buzzer
#define PIN_VENTILADOR  8   ///< Relé que enciende el ventilador (PMV alto)
#define PIN_HALL        26  ///< Sensor de efecto Hall (LOW = imán presente = puerta cerrada)
#define RST_PIN         33  ///< Reset del MFRC522
#define SS_PIN          53  ///< Chip select del MFRC522
/** @} */

/** @defgroup cfg Parámetros del sistema
 *  @{ */
const float  TEMP_ALARMA_C       = 40.0;   ///< Temperatura de alarma (°C)
const int    LUZ_ALARMA_MIN      = 10;     ///< Luz analógica mínima antes de alarma (0-1023)
const unsigned long ALARMA_MS         = 5000;  ///< Duración de la alarma
const unsigned long VENTILADOR_MS     = 7000;  ///< Duración del ventilador (PMV alto)
const unsigned long PMV_BAJO_MS       = 4000;  ///< Duración del aviso de PMV bajo (LED azul y mensaje)
const unsigned long ESTABILIZAR_MS    = 3000;  ///< Tiempo de estabilización de sensores
const unsigned long BLOQUEO_MS        = 15000; ///< Espera temporal tras 3 intentos fallidos
const unsigned long CLAVE_TIMEOUT_MS  = 15000; ///< Tiempo máximo para escribir la clave
const unsigned long PUERTA_ABIERTA_MS = 10000; ///< Puerta abierta más de este tiempo => alarma
const unsigned long BEEP_ACCESO_MS    = 800;   ///< Duración del pitido de acceso concedido
const int    MAX_INTENTOS        = 3;      ///< Intentos fallidos permitidos
const int    MAX_ALARMAS         = 3;      ///< Alarmas seguidas antes de bloquear
/** @} */

/** @defgroup eeprom Usuarios en EEPROM
 *  @{ */
#define NUM_USERS    3      ///< Número de usuarios (3 tarjetas)
#define CLAVE_LEN    4      ///< Longitud de la clave (dígitos)
#define EEPROM_MAGIC 0xA8   ///< Marca de EEPROM inicializada (cambiarla fuerza re-grabar usuarios)
#define EEPROM_ADDR  0      ///< Dirección base

/** @brief Perfil de usuario: define la preferencia térmica (umbrales de PMV). */
enum Perfil : uint8_t { ADMINISTRADOR = 0, OPERARIO = 1, GERENTE = 2 };

/** @brief Registro de usuario almacenado en EEPROM. */
struct Usuario {
  byte   uid[4];               ///< UID de la tarjeta RFID
  char   clave[CLAVE_LEN + 1]; ///< Clave numérica individual
  uint8_t perfil;              ///< Perfil (ver ::Perfil)
};

/** @brief Valores iniciales de los 3 usuarios (se graban solo si la EEPROM no está inicializada).
 *  @note Reemplace el UID del tercer usuario por el de su tarjeta real (se ve por Serial). */
const Usuario USUARIOS_INICIALES[NUM_USERS] = {
  { {0xE6, 0xC5, 0xD4, 0x38}, "2269", ADMINISTRADOR },
  { {0x81, 0xAA, 0xE0, 0x26}, "1234", OPERARIO },
  { {0xDE, 0xAD, 0xBE, 0xEF}, "4321", GERENTE }
};

/** @brief Umbrales de PMV por perfil: ventilador si PMV > alto; aviso (LED azul) si PMV < bajo. */
struct UmbralPMV { float alto; float bajo; };
const UmbralPMV UMBRALES[3] = {
  {  1.0, -1.0 },  // ADMINISTRADOR: confort estándar
  {  0.5, -1.5 },  // OPERARIO: prefiere ambiente fresco
  {  1.5, -0.5 }   // GERENTE: prefiere ambiente cálido
};
const char* NOMBRE_PERFIL[3] = { "Admin", "Operario", "Gerente" };
/** @} */

// ---------- Periféricos ----------
MFRC522 mfrc522(SS_PIN, RST_PIN);                 ///< Lector RFID
LiquidCrystal lcd(12, 11, 5, 4, 3, 2);            ///< LCD 16x2 (RS, EN, D4-D7)
DHT dht(DHTPIN, DHTTYPE);                         ///< Sensor DHT11

const byte ROWS = 4, COLS = 4;
char keys[ROWS][COLS] = {
  {'1','2','3','A'}, {'4','5','6','B'}, {'7','8','9','C'}, {'*','0','#','D'}
};
byte rowPins[ROWS] = {28, 30, 32, 34};
byte colPins[COLS] = {36, 38, 40, 42};
Keypad keypad = Keypad(makeKeymap(keys), rowPins, colPins, ROWS, COLS); ///< Teclado 4x4

// ---------- Estados y eventos ----------
/** @brief Estados de la máquina. */
enum State { INIT = 0, MONITOREO_AMBIENTAL = 1, BLOQUEADO = 2, ALARMA = 3, PMV_ALTO = 4, PMV_BAJO = 5 };
/** @brief Subetapas de autenticación dentro de INIT. */
enum Etapa { ESPERA_TARJETA, ESPERA_CLAVE };
/** @brief Causa de la alarma. */
enum CausaAlarma { CAUSA_AMBIENTE, CAUSA_PUERTA };

StateMachine stateMachine(6, 12);

// ---------- Variables globales ----------
int   luzValue = 0;               ///< Última lectura de luz
float tempValue = NAN;            ///< Última temperatura (°C)
float humidityValue = NAN;        ///< Última humedad relativa (%)
float pmvValue = NAN;             ///< Último PMV calculado
bool  puertaAbierta = false;      ///< Estado de la puerta (sensor Hall)
unsigned long puertaAbiertaDesde = 0; ///< Instante en que se abrió la puerta
bool  sensorsStable = false;      ///< true tras ESTABILIZAR_MS en monitoreo
unsigned long monitoreoEnterTime = 0; ///< Instante de entrada a monitoreo
unsigned long alarmaStart = 0;    ///< Instante de inicio de alarma
CausaAlarma causaAlarma = CAUSA_AMBIENTE; ///< Causa de la alarma actual
int   alarmCount = 0;             ///< Alarmas consecutivas
unsigned long pmvBajoStart = 0;   ///< Inicio del estado PMV_BAJO

Usuario usuarios[NUM_USERS];      ///< Copia en RAM de los usuarios de EEPROM
int   usuarioActual = -1;         ///< Índice del usuario autenticado (-1 ninguno)
Etapa etapa = ESPERA_TARJETA;     ///< Etapa de autenticación
char  claveIngresada[CLAVE_LEN + 1] = "";
byte  claveIdx = 0;
int   intentosFallidos = 0;
unsigned long claveStart = 0;     ///< Inicio de la espera de clave
bool  bloqueoTerminado = false;   ///< Evento: terminó la espera del bloqueo
unsigned long bloqueoStart = 0;
bool  evAccesoOk = false;         ///< Evento: clave y tarjeta correctas
bool  evBloquear = false;         ///< Evento: intentos agotados
bool  ledState = false;           ///< Estado de parpadeo del LED rojo
bool  sirenaAlta = false;         ///< Alternancia de tono de sirena
bool  mostrandoMsgAcceso = false; ///< true mientras se muestra "Acceso concedido"

// ---------- Prototipos ----------
void readLuz(); void readTemp(); void readHumidity(); void readHall();
void calculatePMV(); void actualizarLCD(); void parpadearRojo(); void sirena();
void apagarVentilador(); void terminarBeep(); void terminarBloqueo(); void terminarMsgAcceso();
void onEnterInit(); void onExitInit(); void onEnterMonitoreo(); void onExitMonitoreo();
void onEnterBloqueado(); void onExitBloqueado(); void onEnterAlarma(); void onExitAlarma();
void onEnterPMVAlto(); void onExitPMVAlto(); void onEnterPMVBajo(); void onExitPMVBajo();

// ---------- Tareas asíncronas (AsyncTaskLib) ----------
AsyncTask TaskLuz(1000, true, readLuz);            ///< Lee luz cada 1 s
AsyncTask TaskTemp(2000, true, readTemp);          ///< Lee temperatura cada 2 s
AsyncTask TaskHumidity(2500, true, readHumidity);  ///< Lee humedad cada 2,5 s
AsyncTask TaskHall(200, true, readHall);           ///< Lee sensor Hall cada 200 ms
AsyncTask TaskPMV(3000, true, calculatePMV);       ///< Calcula PMV cada 3 s
AsyncTask TaskLCD(500, true, actualizarLCD);       ///< Refresca el LCD cada 500 ms
AsyncTask TaskLed(250, true, parpadearRojo);       ///< Parpadeo LED rojo (alarma/bloqueo)
AsyncTask TaskSirena(200, true, sirena);           ///< Sirena del buzzer
AsyncTask TaskVentilador(VENTILADOR_MS, false, apagarVentilador); ///< Apaga ventilador a los 7 s
AsyncTask TaskBeep(BEEP_ACCESO_MS, false, terminarBeep);          ///< Fin del pitido de acceso
AsyncTask TaskBloqueo(BLOQUEO_MS, false, terminarBloqueo);        ///< Fin de espera de bloqueo
AsyncTask TaskMsgAcceso(2000, false, terminarMsgAcceso);          ///< Deja ver "Acceso concedido" 2 s

// ======================================================================
//                     PMV (modelo de Fanger, ISO 7730)
// ======================================================================
/**
 * @brief Calcula el PMV (Predicted Mean Vote) con el modelo de Fanger.
 * @param ta  Temperatura del aire (°C); se asume temperatura radiante igual.
 * @param rh  Humedad relativa (%).
 * @param clo Aislamiento de la ropa (clo).
 * @param met Tasa metabólica (met).
 * @param vel Velocidad del aire (m/s).
 * @return PMV en la escala -3 (frío) a +3 (calor).
 */
float pmvFanger(float ta, float rh, float clo, float met, float vel) {
  float tr = ta;
  float pa = rh * 10.0 * exp(16.6536 - 4030.183 / (ta + 235.0));
  float icl = 0.155 * clo, m = met * 58.15, mw = m;
  float fcl = (icl <= 0.078) ? 1.0 + 1.29 * icl : 1.05 + 0.645 * icl;
  float hcf = 12.1 * sqrt(vel);
  float taa = ta + 273.0, tra = tr + 273.0;
  float tcla = taa + (35.5 - ta) / (3.5 * icl + 0.1);
  float p1 = icl * fcl, p2 = p1 * 3.96, p3 = p1 * 100.0, p4 = p1 * taa;
  float p5 = 308.7 - 0.028 * mw + p2 * pow(tra / 100.0, 4);
  float xn = tcla / 100.0, xf = tcla / 50.0, hc = 1.0;
  int n = 0;
  while (fabs(xn - xf) > 0.00015) {
    xf = (xf + xn) / 2.0;
    float hcn = 2.38 * pow(fabs(100.0 * xf - taa), 0.25);
    hc = (hcf > hcn) ? hcf : hcn;
    xn = (p5 + p4 * hc - p2 * pow(xf, 4)) / (100.0 + p3 * hc);
    if (++n > 150) break;
  }
  float tcl = 100.0 * xn - 273.0;
  float hl1 = 3.05e-3 * (5733.0 - 6.99 * mw - pa);
  float hl2 = (mw > 58.15) ? 0.42 * (mw - 58.15) : 0.0;
  float hl3 = 1.7e-5 * m * (5867.0 - pa);
  float hl4 = 0.0014 * m * (34.0 - ta);
  float hl5 = 3.96 * fcl * (pow(xn, 4) - pow(tra / 100.0, 4));
  float hl6 = fcl * hc * (tcl - ta);
  float ts = 0.303 * exp(-0.036 * m) + 0.028;
  return ts * (mw - hl1 - hl2 - hl3 - hl4 - hl5 - hl6);
}

// ======================================================================
//                          EEPROM de usuarios
// ======================================================================
/** @brief Carga los usuarios desde EEPROM; si no está inicializada, graba los valores iniciales. */
void cargarUsuarios() {
  if (EEPROM.read(EEPROM_ADDR) != EEPROM_MAGIC) {
    for (int i = 0; i < NUM_USERS; i++)
      EEPROM.put(EEPROM_ADDR + 1 + i * sizeof(Usuario), USUARIOS_INICIALES[i]);
    EEPROM.write(EEPROM_ADDR, EEPROM_MAGIC);
    Serial.println(F("EEPROM inicializada con usuarios por defecto"));
  }
  for (int i = 0; i < NUM_USERS; i++)
    EEPROM.get(EEPROM_ADDR + 1 + i * sizeof(Usuario), usuarios[i]);
}

/**
 * @brief Busca un UID entre los usuarios.
 * @param uid Arreglo de 4 bytes leído por el RFID.
 * @return Índice del usuario o -1 si no existe.
 */
int buscarUsuario(const byte* uid) {
  for (int i = 0; i < NUM_USERS; i++)
    if (memcmp(uid, usuarios[i].uid, 4) == 0) return i;
  return -1;
}

// ======================================================================
//                        Tareas de sensores y salidas
// ======================================================================
/** @brief Lee la fotorresistencia. */
void readLuz() { luzValue = analogRead(PIN_LUZ); }

/** @brief Lee la temperatura del DHT11 (NAN si falla). */
void readTemp() { float t = dht.readTemperature(); tempValue = isnan(t) ? NAN : t; }

/** @brief Lee la humedad del DHT11 (NAN si falla). */
void readHumidity() { float h = dht.readHumidity(); humidityValue = isnan(h) ? NAN : h; }

/** @brief Lee el sensor Hall y registra el instante de apertura de puerta. */
void readHall() {
  bool abierta = (digitalRead(PIN_HALL) == HIGH);
  if (abierta && !puertaAbierta) puertaAbiertaDesde = millis();
  puertaAbierta = abierta;
}

/** @brief Calcula el PMV con la temperatura y humedad actuales (ropa 0.5 clo, 1.2 met, 0.1 m/s). */
void calculatePMV() {
  if (isnan(tempValue) || isnan(humidityValue)) { pmvValue = NAN; return; }
  pmvValue = pmvFanger(tempValue, humidityValue, 0.5, 1.2, 0.1);
}

/** @brief Alterna el LED rojo (alarma y bloqueo). */
void parpadearRojo() { ledState = !ledState; digitalWrite(PIN_LED_RED, ledState); }

/** @brief Alterna el tono de la sirena entre 400 y 800 Hz. */
void sirena() { sirenaAlta = !sirenaAlta; tone(BUZZER_PIN, sirenaAlta ? 800 : 400); }

/** @brief Apaga el ventilador (callback de TaskVentilador). */
void apagarVentilador() { digitalWrite(PIN_VENTILADOR, LOW); }

/** @brief Termina el pitido de acceso concedido (callback de TaskBeep). */
void terminarBeep() { noTone(BUZZER_PIN); }

/** @brief Marca el fin de la espera del bloqueo temporal. */
void terminarBloqueo() { bloqueoTerminado = true; }

/**
 * @brief Escribe un texto en una fila del LCD, recortado o rellenado a 16 columnas.
 * @param fila  Fila del LCD (0 o 1).
 * @param texto Texto a mostrar.
 */
void lcdFila(uint8_t fila, const char* texto) {
  char buf[17];
  uint8_t i = 0;
  while (i < 16 && texto[i] != '\0') { buf[i] = texto[i]; i++; }
  while (i < 16) buf[i++] = ' ';
  buf[16] = '\0';
  lcd.setCursor(0, fila);
  lcd.print(buf);
}

/** @brief Fin del mensaje "Acceso concedido" (callback de TaskMsgAcceso). */
void terminarMsgAcceso() { mostrandoMsgAcceso = false; lcd.clear(); }

/** @brief Actualiza el LCD según el estado actual (sin bloquear). Cada fila cabe en 16 columnas. */
void actualizarLCD() {
  State s = (State)stateMachine.GetState();
  char l[24], a[8], b[8];
  if (s == MONITOREO_AMBIENTAL) {
    if (mostrandoMsgAcceso) return;               // se deja ver "Acceso concedido" unos segundos
    if (isnan(tempValue)) strcpy(a, "Err"); else { dtostrf(tempValue, 1, 0, a); strcat(a, "C"); }
    if (isnan(humidityValue)) strcpy(b, "Err"); else { dtostrf(humidityValue, 1, 0, b); strcat(b, "%"); }
    snprintf(l, sizeof(l), "T:%s H:%s P:%c", a, b, puertaAbierta ? 'A' : 'C');
    lcdFila(0, l);
    if (isnan(pmvValue)) strcpy(a, "N/A"); else dtostrf(pmvValue, 4, 1, a);
    snprintf(l, sizeof(l), "L:%d PMV%s", luzValue, a);
    lcdFila(1, l);
  } else if (s == PMV_ALTO) {
    if (isnan(pmvValue)) strcpy(a, "N/A"); else dtostrf(pmvValue, 4, 1, a);
    snprintf(l, sizeof(l), "PMV ALTO! %s", a); lcdFila(0, l);
    lcdFila(1, "Ventilador ON");
  } else if (s == PMV_BAJO) {
    if (isnan(pmvValue)) strcpy(a, "N/A"); else dtostrf(pmvValue, 4, 1, a);
    snprintf(l, sizeof(l), "PMV BAJO! %s", a); lcdFila(0, l);
    lcdFila(1, "Ambiente frio");
  } else if (s == BLOQUEADO) {
    long resta = (long)(BLOQUEO_MS - (millis() - bloqueoStart)) / 1000 + 1;
    if (resta < 0) resta = 0;
    lcdFila(0, "Sistema bloqueado");
    snprintf(l, sizeof(l), "Espere %ld s", resta); lcdFila(1, l);
  }
}

// ======================================================================
//                    Máquina de estados: transiciones
// ======================================================================
/** @brief Define transiciones y callbacks de entrada/salida de la FSM. */
void setupStateMachine() {
  stateMachine.AddTransition(INIT, MONITOREO_AMBIENTAL, []() { return evAccesoOk; });
  stateMachine.AddTransition(INIT, BLOQUEADO, []() { return evBloquear; });
  stateMachine.AddTransition(BLOQUEADO, INIT, []() { return bloqueoTerminado; });
  stateMachine.AddTransition(MONITOREO_AMBIENTAL, ALARMA, []() {
    if (!sensorsStable) return false;
    if (luzValue < LUZ_ALARMA_MIN || (!isnan(tempValue) && tempValue > TEMP_ALARMA_C)) { causaAlarma = CAUSA_AMBIENTE; return true; }
    if (puertaAbierta && millis() - puertaAbiertaDesde >= PUERTA_ABIERTA_MS) { causaAlarma = CAUSA_PUERTA; return true; }
    return false;
  });
  stateMachine.AddTransition(ALARMA, MONITOREO_AMBIENTAL, []() {
    return millis() - alarmaStart >= ALARMA_MS && alarmCount < MAX_ALARMAS; });
  stateMachine.AddTransition(ALARMA, BLOQUEADO, []() {
    return millis() - alarmaStart >= ALARMA_MS && alarmCount >= MAX_ALARMAS; });
  stateMachine.AddTransition(MONITOREO_AMBIENTAL, PMV_ALTO, []() {
    return sensorsStable && !isnan(pmvValue) && pmvValue > UMBRALES[usuarios[usuarioActual].perfil].alto; });
  stateMachine.AddTransition(MONITOREO_AMBIENTAL, PMV_BAJO, []() {
    return sensorsStable && !isnan(pmvValue) && pmvValue < UMBRALES[usuarios[usuarioActual].perfil].bajo; });
  stateMachine.AddTransition(PMV_ALTO, MONITOREO_AMBIENTAL, []() { return !TaskVentilador.IsActive(); });
  stateMachine.AddTransition(PMV_BAJO, MONITOREO_AMBIENTAL, []() { return millis() - pmvBajoStart >= PMV_BAJO_MS; });

  stateMachine.SetOnEntering(INIT, onEnterInit);
  stateMachine.SetOnEntering(MONITOREO_AMBIENTAL, onEnterMonitoreo);
  stateMachine.SetOnEntering(BLOQUEADO, onEnterBloqueado);
  stateMachine.SetOnEntering(ALARMA, onEnterAlarma);
  stateMachine.SetOnEntering(PMV_ALTO, onEnterPMVAlto);
  stateMachine.SetOnEntering(PMV_BAJO, onEnterPMVBajo);
  stateMachine.SetOnLeaving(INIT, onExitInit);
  stateMachine.SetOnLeaving(MONITOREO_AMBIENTAL, onExitMonitoreo);
  stateMachine.SetOnLeaving(BLOQUEADO, onExitBloqueado);
  stateMachine.SetOnLeaving(ALARMA, onExitAlarma);
  stateMachine.SetOnLeaving(PMV_ALTO, onExitPMVAlto);
  stateMachine.SetOnLeaving(PMV_BAJO, onExitPMVBajo);
}

/** @brief Pide la tarjeta RFID y reinicia la autenticación. */
void pedirTarjeta() {
  etapa = ESPERA_TARJETA; claveIdx = 0; memset(claveIngresada, 0, sizeof(claveIngresada));
  usuarioActual = -1;
  lcd.clear(); lcd.print(F("Pase su tarjeta")); lcd.setCursor(0, 1); lcd.print(F("RFID"));
}

/** @brief Entrada a INIT: sistema cerrado, LED apagado, pide tarjeta. */
void onEnterInit() {
  digitalWrite(PIN_LED_RED, LOW); digitalWrite(PIN_LED_GREEN, LOW); digitalWrite(PIN_LED_BLUE, LOW);
  noTone(BUZZER_PIN);
  evAccesoOk = false; evBloquear = false; bloqueoTerminado = false;
  intentosFallidos = 0; alarmCount = 0;
  TaskLCD.Stop();
  pedirTarjeta();
  Serial.println(F("-> INIT"));
}
/** @brief Salida de INIT. */
void onExitInit() { Serial.println(F("<- INIT")); }

/** @brief Entrada a MONITOREO: LED verde, pitido y mensaje de acceso (si viene de INIT) y tareas de sensores. */
void onEnterMonitoreo() {
  digitalWrite(PIN_LED_GREEN, HIGH);
  bool vieneDeAcceso = evAccesoOk;
  if (vieneDeAcceso) {
    tone(BUZZER_PIN, 1000); TaskBeep.Start(); evAccesoOk = false;
    mostrandoMsgAcceso = true; TaskMsgAcceso.Start();   // se conserva el mensaje "Acceso concedido"
  }
  // (sin lcd.clear(): TaskLCD reescribe las 2 filas completas y así no se ve la pantalla en blanco)
  monitoreoEnterTime = millis(); sensorsStable = false;
  TaskLCD.Start();
  Serial.println(F("-> MONITOREO"));
}
/** @brief Salida de MONITOREO. */
void onExitMonitoreo() {
  digitalWrite(PIN_LED_GREEN, LOW);
  mostrandoMsgAcceso = false; TaskMsgAcceso.Stop();
  Serial.println(F("<- MONITOREO"));
}

/** @brief Entrada a BLOQUEADO: LED rojo parpadeando, sonido y espera temporal. */
void onEnterBloqueado() {
  lcd.clear(); bloqueoStart = millis(); bloqueoTerminado = false;
  digitalWrite(PIN_LED_GREEN, LOW);
  TaskLed.Start(); TaskSirena.Start(); TaskBloqueo.Start(); TaskLCD.Start();
  Serial.println(F("-> BLOQUEADO"));
}
/** @brief Salida de BLOQUEADO: apaga LED rojo y sonido. */
void onExitBloqueado() {
  TaskLed.Stop(); TaskSirena.Stop(); TaskBloqueo.Stop(); noTone(BUZZER_PIN);
  digitalWrite(PIN_LED_RED, LOW); evBloquear = false;
  Serial.println(F("<- BLOQUEADO"));
}

/** @brief Entrada a ALARMA: mensaje, LED rojo y sirena. */
void onEnterAlarma() {
  alarmCount++; alarmaStart = millis();
  lcd.clear(); lcd.print(F("!!! ALARMA !!!"));
  lcd.setCursor(0, 1); lcd.print(causaAlarma == CAUSA_PUERTA ? F("Puerta abierta") : F("Ambiente critico"));
  TaskLCD.Stop(); TaskLed.Start(); TaskSirena.Start();
  Serial.print(F("-> ALARMA #")); Serial.println(alarmCount);
}
/** @brief Salida de ALARMA. */
void onExitAlarma() {
  TaskLed.Stop(); TaskSirena.Stop(); noTone(BUZZER_PIN); digitalWrite(PIN_LED_RED, LOW);
  Serial.println(F("<- ALARMA"));
}

/** @brief Entrada a PMV_ALTO: enciende ventilador 7 s (apagado por TaskVentilador). */
void onEnterPMVAlto() {
  digitalWrite(PIN_VENTILADOR, HIGH); digitalWrite(PIN_LED_RED, HIGH);
  TaskVentilador.Start();
  Serial.println(F("-> PMV_ALTO"));
}
/** @brief Salida de PMV_ALTO. */
void onExitPMVAlto() { digitalWrite(PIN_VENTILADOR, LOW); digitalWrite(PIN_LED_RED, LOW); TaskVentilador.Stop(); }

/** @brief Entrada a PMV_BAJO: LED azul y mensaje de ambiente frío durante 4 s (sin actuador). */
void onEnterPMVBajo() {
  digitalWrite(PIN_LED_BLUE, HIGH);
  pmvBajoStart = millis();
  Serial.println(F("-> PMV_BAJO"));
}
/** @brief Salida de PMV_BAJO. */
void onExitPMVBajo() { digitalWrite(PIN_LED_BLUE, LOW); }

// ======================================================================
//                      Autenticación (RFID + clave)
// ======================================================================
/** @brief Registra un intento fallido; al llegar a MAX_INTENTOS dispara el bloqueo. */
void registrarFallo(const __FlashStringHelper* msg) {
  intentosFallidos++;
  lcd.clear(); lcd.print(msg); lcd.setCursor(0, 1);
  lcd.print(F("Intento ")); lcd.print(intentosFallidos); lcd.print('/'); lcd.print(MAX_INTENTOS);
  digitalWrite(PIN_LED_RED, HIGH); tone(BUZZER_PIN, 300, 400);
  Serial.print(F("Fallo de acceso #")); Serial.println(intentosFallidos);
  if (intentosFallidos >= MAX_INTENTOS) evBloquear = true;
  else TaskBeep.Stop();
}

/** @brief Lee la tarjeta RFID (etapa 1 de la autenticación). Solo actúa en INIT. */
void leerRFID() {
  if (stateMachine.GetState() != INIT || etapa != ESPERA_TARJETA) return;
  if (!mfrc522.PICC_IsNewCardPresent() || !mfrc522.PICC_ReadCardSerial()) return;
  Serial.print(F("UID:"));
  for (byte i = 0; i < mfrc522.uid.size; i++) { Serial.print(mfrc522.uid.uidByte[i] < 0x10 ? " 0" : " "); Serial.print(mfrc522.uid.uidByte[i], HEX); }
  Serial.println();
  int u = buscarUsuario(mfrc522.uid.uidByte);
  mfrc522.PICC_HaltA();
  if (u < 0) { registrarFallo(F("Tarjeta invalida")); return; }
  usuarioActual = u; etapa = ESPERA_CLAVE; claveIdx = 0; claveStart = millis();
  memset(claveIngresada, 0, sizeof(claveIngresada));
  digitalWrite(PIN_LED_RED, LOW);
  lcd.clear(); lcd.print(NOMBRE_PERFIL[usuarios[u].perfil]); lcd.print(F(" - Clave:"));
  lcd.setCursor(0, 1);
}

/** @brief Procesa el teclado: clave (etapa 2) en INIT. '*' cancela y vuelve a pedir la tarjeta. */
void leerTeclado() {
  char key = keypad.getKey();
  if (!key || stateMachine.GetState() != INIT || etapa != ESPERA_CLAVE) return;
  if (key == '*') { pedirTarjeta(); return; }
  if (key < '0' || key > '9' || claveIdx >= CLAVE_LEN) return;
  claveIngresada[claveIdx++] = key; claveIngresada[claveIdx] = '\0';
  lcd.setCursor(claveIdx - 1, 1); lcd.print('*');
  if (claveIdx == CLAVE_LEN) {
    if (strcmp(claveIngresada, usuarios[usuarioActual].clave) == 0) {
      evAccesoOk = true; intentosFallidos = 0;
      lcd.clear(); lcd.print(F("Acceso concedido")); lcd.setCursor(0, 1); lcd.print(NOMBRE_PERFIL[usuarios[usuarioActual].perfil]);
      Serial.println(F("Acceso concedido"));
    } else {
      registrarFallo(F("Clave incorrecta"));
      if (!evBloquear) { etapa = ESPERA_TARJETA; usuarioActual = -1; claveIdx = 0; }
    }
  }
}

// ======================================================================
//                              setup / loop
// ======================================================================
/** @brief Inicializa periféricos, EEPROM, tareas y máquina de estados. */
void setup() {
  Serial.begin(9600);
  lcd.begin(16, 2);
  dht.begin();
  SPI.begin(); mfrc522.PCD_Init();
  pinMode(PIN_LED_RED, OUTPUT); pinMode(PIN_LED_GREEN, OUTPUT); pinMode(PIN_LED_BLUE, OUTPUT);
  pinMode(BUZZER_PIN, OUTPUT); pinMode(PIN_VENTILADOR, OUTPUT);
  pinMode(PIN_LUZ, INPUT); pinMode(PIN_HALL, INPUT_PULLUP);
  cargarUsuarios();
  TaskLuz.Start(); TaskTemp.Start(); TaskHumidity.Start(); TaskHall.Start(); TaskPMV.Start();
  setupStateMachine();
  stateMachine.SetState(INIT, false, true);
}

/** @brief Bucle principal no bloqueante: actualiza tareas, autenticación y FSM. */
void loop() {
  TaskLuz.Update(); TaskTemp.Update(); TaskHumidity.Update(); TaskHall.Update(); TaskPMV.Update();
  TaskLCD.Update(); TaskLed.Update(); TaskSirena.Update();
  TaskVentilador.Update(); TaskBeep.Update(); TaskBloqueo.Update(); TaskMsgAcceso.Update();

  leerRFID();
  leerTeclado();

  // Tiempo máximo para escribir la clave
  if (stateMachine.GetState() == INIT && etapa == ESPERA_CLAVE && millis() - claveStart > CLAVE_TIMEOUT_MS) pedirTarjeta();
  // Estabilización de sensores al entrar a monitoreo
  if (stateMachine.GetState() == MONITOREO_AMBIENTAL && !sensorsStable && millis() - monitoreoEnterTime >= ESTABILIZAR_MS) sensorsStable = true;

  stateMachine.Update();
}
