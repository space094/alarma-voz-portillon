// Alarma de voz para portillón v3.10 — Arduino Nano + DFPlayer Mini + amplificador TPA3116
// Monitor serie 115200: escribe solo cuando algo cambia. DEBUG_SERIE = false para uso sin monitor.
// Comandos (de a una tecla): 1-6 mensaje · + / - volumen (se guarda) · s relé sirena · x detener
//                           e estado · r borrar contadores · m menú de ajustes · ? ayuda
// Menú de ajustes (m): n / p siguiente / anterior · + / - cambiar valor · g guardar en EEPROM
//                      d valores de fábrica · q salir (se cierra solo tras 2 min sin teclas)
// SD: /01/001.mp3 intrusión · 002 aviso de cierre · 003 mantenimiento · 004 sistema activo
//     005 falla de señal · 006 intrusión, segundo aviso (si MAX_CICLOS > 1)
// LED D13: apagado = dormido · fijo = vigilando · rápido = alarma · lento = mantenimiento
//          doble destello cada 2 s = falla de señal (portillón o haz)
//
// CABLEADO (igual que v2.9.3)
//  D3  <- relé B TONGLING (12V/GND de la tarjeta, IN <- B, jumper LOW): NO -> D3, COM -> GND Nano
//         portillón cerrado = relé activo = D3 LOW
//  D2  <- opto PC817 canal 2: ENFORCER a 24 V, COM -> +24 V, NC -> IN2, G2 -> negativo
//         haz libre = NC cerrado = D2 LOW · haz cortado o cable cortado = D2 HIGH (falla segura)
//  D7  -> 1 kΩ -> hongo NC -> negativo (liberado = LOW, enclavado = mantenimiento)
//  D9  -> 1 kΩ -> RX DFPlayer (D8 dañado, no usar) · D6 -> IN relé sirena (jumper H, alimentado por buck 12 V)
//  A0  <- opto PC817 canal 1: señal PNP del receptor de la fotocelda de ENTRADA (12 V de la tarjeta),
//         G1 -> negativo de la tarjeta. Solo se lee en paralelo: la tarjeta sigue igual
//  A1  <- opto canal 3: señal PNP del receptor de la fotocelda del MEDIO (12 V de la tarjeta), G3 -> negativo
//  GND del Nano unido al negativo común de la fuente (obligatorio)
//
// v3.10  — rezagados: solo cuentan los que pasaron las hojas hasta 6 s antes de que el portillón terminara
//          de cerrar, y como máximo 2. Un corte del medio de alguien que se queda en las hojas (o de una mano) ya no deja
//          un rezagado colgado que perdone un cruce después del cierre.
// v3.9   — el tope de avisos de cierre ya no se reinicia si la persona detenida se mueve un instante
//          (solo con el portillón cerrado o 5 s de haz libre: otra persona); la voz del aviso a quien
//          quedó dentro se corta en cuanto su salida es aceptada.
// v3.8   — al armar, si quedan a la vez alguien "a contraflujo" y alguien "rezagado", el corte del medio
//          se reinterpreta como el de contraflujo cruzando hacia la entrada: se descuentan de a pares.
//          Las dos cuentas bajan, así que el error que queda es siempre el seguro.
// v3.7   — si la alarma termina por límite mientras la persona cruza el haz para salir, cuenta como
//          salida (no como "quedó dentro"); el medio solo cuenta con el portillón abierto y une cortes
//          más separados (T_UNION_MEDIO), porque al pasar las hojas el paso es más lento.
// v3.6   — fotocelda del MEDIO (A1, opto canal 3): el sentido sale del orden medio <-> haz, por zonas.
//          Quien entra por la salida y se queda entre las hojas y el haz recibe aviso al cerrar; el
//          rezagado que cruza el haz justo después del armado no dispara la alarma. Sin fotocelda del
//          medio (USAR_MEDIO = false), conteo de la v3.5 inclinado a "salió" ante la duda.
//          Ajuste nuevo 14: qué hacer si se corta el medio con el portillón cerrado.
// v3.5   — tras una salida aceptada se exigen 3 s de haz libre para rearmar (evita la segunda alarma por
//          el mismo cuerpo), la marca del técnico se descarta si el portillón se abre, sin voz de falla
//          en mantenimiento, y una alarma cortada por apertura con alguien dentro entra al conteo.
// v3.4   — conteo por ciclo abierto (sin ventana de tiempo), cruces a contraflujo por paridad, quien queda
//          dentro sale sin alarma hasta un plazo (también tras una alarma y al salir de mantenimiento).
// v3.3   — fotocelda de ENTRADA (A0) para saber el sentido del paso: si alguien entra por la salida
//          (corta el haz sin cortar antes la entrada) y el portillón cierra con esa persona dentro,
//          suena el aviso y se le da la gracia para salir sin alarma. Dos ajustes nuevos en el menú.
// v3.2   — menú de ajustes por monitor serie: tiempos, avisos y ciclos guardados en EEPROM,
//          con límites y valores de fábrica. DFPlayer en D9.
// v3.1   — mensaje de falla (005) activado, segundo aviso de intrusión (006) para ciclos repetidos,
//          control opcional del amplificador (D5): se enciende solo mientras habla, sin soplido en reposo.
//          Amplificador: DAC_R -> JST R, GND DFPlayer -> JST medio, VCC 12 V (buck), Rout P/N -> bocina.
// v3.0   — supervisión del haz congelada durante el mantenimiento (no da por resuelta una falla
//          que sigue), fin de la gracia informado al vencer, falla de haz a los 3 min.
// v2.9.3 — fallas de señal supervisadas (portillón abierto o haz cortado demasiado tiempo),
//          comandos de a una tecla (ignora texto pegado), causa del reinicio, volumen reafirmado
//          periódicamente al DFPlayer, watchdog configurable, polaridades del cableado v2.9.3.
// v2.9.x — tiempo de salida al cerrar, gracia tras límite de ciclos, volumen en EEPROM, BUSY opcional.
// v2.6-2.8 — lógica de un solo haz: sirena 1 s + mensaje + espera; salida = segundo cruce; límite de ciclos.
// v2.4 — antirrebote único, cola de voz, aviso de cierre corregido.
#include <avr/wdt.h>
#include <EEPROM.h>
#define SERIE_SW 1   // 1 = SoftwareSerial del núcleo (probado) · 0 = serie propio por bits
#if SERIE_SW
#include <SoftwareSerial.h>
#endif

// ---------- Pines ----------
const uint8_t PIN_FOTOCELDA = 2;   // opto canal 2: ENFORCER COM-NC (24 V)
const uint8_t PIN_PORTILLON = 3;   // contacto NO del relé B (señal B de la tarjeta)
const uint8_t PIN_HONGO     = 7;   // hongo NC directo (1 kΩ), INPUT_PULLUP
const uint8_t PIN_SIRENA    = 6;   // puerto sirena, P3 -> relé del módulo
const uint8_t PIN_DF_TX     = 9;   // -> 1 kΩ -> RX del DFPlayer (solo transmite) · D8 dañado
const uint8_t PIN_DF_BUSY   = 4;    // BUSY del DFPlayer (LOW = reproduciendo), solo si USAR_BUSY
const uint8_t PIN_AMP       = 5;    // relé que alimenta el amplificador, solo si USAR_AMP
const uint8_t PIN_ENTRADA   = A0;   // opto canal 1: fotocelda PNP de entrada (solo lectura)
const uint8_t PIN_MEDIO     = A1;   // opto canal 3: fotocelda PNP del medio, en las hojas (solo lectura)
const uint8_t PIN_LED       = 13;

// ---------- Configuración ----------
uint8_t volumen                  = 25;     // 0 a 30
const bool DEBUG_SERIE           = true;   // false para el uso definitivo
const uint8_t CARPETA            = 1;      // /01/
const uint8_t MSG_INTRUSION      = 1;
const uint8_t MSG_AVISO_CIERRE   = 2;
const uint8_t MSG_MANTENIMIENTO  = 3;
const uint8_t MSG_ACTIVO         = 4;
const bool USAR_SIRENA           = true;
const bool SIRENA_SONORA         = true;   // false = baliza fija · true = alterna con la voz
const bool SIRENA_ACTIVA_BAJA    = false;  // relé con jumper en H = activo en alto
const bool USAR_AVISO_CIERRE     = true;
const bool PORTILLON_CERRADO_EN_BAJO = true;   // relé B: cerrado = contacto NO cerrado = D3 LOW
const bool HAZ_CORTADO_EN_ALTO   = true;   // ENFORCER en COM-NC: cortado (o cable cortado) = D2 HIGH
const bool USAR_MEDIO            = true;   // false si no está conectada la fotocelda del medio
const bool MEDIO_CORTADO_EN_BAJO = true;   // igual que la entrada: 12 V con el haz cortado -> A1 LOW
const bool ENTRADA_CORTADA_EN_BAJO = true; // PNP da 12 V con el haz cortado -> opto conduce -> A0 LOW
                                           // si el log muestra al revés, cambiar a false
const bool USAR_WATCHDOG         = true;   // reinicio automático si el programa se cuelga
const uint8_t MSG_FALLA          = 5;      // 0 = falla solo en log y LED · 5 = reproducir /01/005.mp3
const uint8_t MSG_INTRUSION_2    = 6;      // ciclo 2 en adelante · 0 = repetir el 001
const bool USAR_AMP              = false;  // true si un relé en D5 corta los 12 V del amplificador
const bool AMP_ACTIVO_ALTO       = true;   // relé con jumper en H
const unsigned long T_AMP_ARRANQUE = 400;  // espera entre encender el amplificador y hablar
const unsigned long T_AMP_COLA     = 1500; // amplificador encendido tras terminar el mensaje

// ---------- Ajustes en EEPROM (menú m) ----------
// Valor guardado en 1 byte · unidad: U_NUM número, U_S segundos, U_DS décimas de segundo, U_MIN minutos
enum { U_NUM, U_S, U_DS, U_MIN };
struct Param { const char* nombre; uint8_t fabrica, minimo, maximo, paso, unidad; };
const char N0[]  PROGMEM = "Aviso de cierre: persona detenida";
const char N1[]  PROGMEM = "Aviso de cierre: repeticion";
const char N2[]  PROGMEM = "Aviso de cierre: cantidad (0 = sin aviso)";
const char N3[]  PROGMEM = "Sirena al inicio del ciclo";
const char N4[]  PROGMEM = "Duracion del mensaje 001";
const char N5[]  PROGMEM = "Espera para que salga";
const char N6[]  PROGMEM = "Ciclos de alarma (0 = sin limite)";
const char N7[]  PROGMEM = "Gracia tras la alarma (0 = sin gracia)";
const char N8[]  PROGMEM = "Espera tras cerrar antes de armar";
const char N9[]  PROGMEM = "Falla: haz cortado seguido";
const char N10[] PROGMEM = "Falla: portillon abierto seguido";
const char N11[] PROGMEM = "Plazo para salir si quedo alguien dentro";
const char N12[] PROGMEM = "Mensaje si quedo alguien dentro (0 = nada)";
const char N13[] PROGMEM = "Medio cortado con portillon cerrado (0 = solo log)";
enum { P_DETENIDA, P_AVISO_REP, P_AVISOS, P_SIRENA, P_MENSAJE, P_ESPERA, P_CICLOS, P_GRACIA,
       P_CIERRE, P_FALLA_HAZ, P_FALLA_PORT, P_PLAZO, P_MSG_DENTRO, P_MSG_MEDIO, N_PARAM };
const Param PARAM[N_PARAM] PROGMEM = {
  //  nombre  fábrica  mín  máx  paso  unidad
  {N0,    4,   1,  60, 1, U_S},
  {N1,    8,   3,  60, 1, U_S},
  {N2,    3,   0,  10, 1, U_NUM},
  {N3,   10,   1,  50, 1, U_DS},
  {N4,   60,  20, 200, 5, U_DS},
  {N5,    5,   1,  30, 1, U_S},
  {N6,    1,   0,   5, 1, U_NUM},
  {N7,   17,   0,  60, 1, U_S},
  {N8,   30,   0, 100, 5, U_DS},
  {N9,    3,   1,  30, 1, U_MIN},
  {N10,   5,   1,  60, 1, U_MIN},
  {N11,   5,   1,  30, 1, U_MIN},
  {N12,   2,   0,   6, 1, U_NUM},
  {N13,   0,   0,   6, 1, U_NUM},
};
uint8_t pval[N_PARAM];
unsigned long pms(uint8_t i) {
  uint8_t u = pgm_read_byte(&PARAM[i].unidad);
  if (u == U_S)   return pval[i] * 1000UL;
  if (u == U_DS)  return pval[i] * 100UL;
  if (u == U_MIN) return pval[i] * 60000UL;
  return pval[i];
}

// ---------- Tiempos (ms) ----------
#define T_CIERRE_SALIDA   pms(P_CIERRE)      // desde que la tarjeta marca cerrado hasta poder armar
const unsigned long T_ARMADO        = 1000;   // además, haz libre continuo antes de armar
const unsigned long T_REARME_SALIDA = 3000;   // haz libre tras una salida aceptada antes de rearmar
const unsigned long T_FILTRO        = 100;    // haz cortado para contar como cruce
#define T_SIRENA          pms(P_SIRENA)      // sirena al inicio de cada ciclo
const unsigned long T_PAUSA         = 300;    // silencio entre sirena y mensaje
#define T_MENSAJE         pms(P_MENSAJE)     // duración del archivo 001.mp3
#define T_ESPERA          pms(P_ESPERA)      // tiempo para que la persona salga
#define MAX_CICLOS        pval[P_CICLOS]     // ciclos antes de rearmarse sola (0 = sin límite)
#define T_GRACIA          pms(P_GRACIA)      // tras fin por límite: primer cruce = salida (0 = no)
const bool          USAR_BUSY       = false;  // true si BUSY del DFPlayer va a D4
const unsigned long T_BUSY_ARRANQUE = 600;    // margen para que BUSY baje al empezar el audio
const unsigned long T_MENSAJE_MAX   = 15000;  // tope de seguridad con BUSY
const unsigned long T_DENTRO        = 1000;   // haz libre tras el cruce de entrada = persona ya dentro
const unsigned long T_SALIO         = 500;    // haz libre tras el cruce de salida = persona ya fuera
#define T_DETENIDA        pms(P_DETENIDA)    // persona detenida antes del aviso de cierre
#define T_AVISO_REP       pms(P_AVISO_REP)
const unsigned long T_NUEVA_DETENIDA = 5000; // haz libre esto = la próxima detención es otra persona
#define MAX_AVISOS        pval[P_AVISOS]
const unsigned long T_REB_PORTILLON = 150;    // antirrebote D3
const unsigned long T_REB_HAZ       = 30;     // antirrebote D2 (T_FILTRO hace el resto)
const unsigned long T_REB_HONGO     = 200;    // antirrebote D7
const unsigned long T_REB_ENTRADA   = 30;     // antirrebote A0
const unsigned long T_UNION_MEDIO   = 1500;   // en las hojas el paso es más lento
const unsigned long T_UNION         = 800;    // cortes más juntos que esto = la misma persona (piernas)
const unsigned long T_DF_MIN        = 150;    // separación mínima entre comandos al DFPlayer
const unsigned long T_VOZ_LIBRE     = 3000;   // el aviso de cierre no pisa un mensaje más nuevo que esto
#define T_FALLA_PORTILLON pms(P_FALLA_PORT)  // portillón "abierto" seguido = falla de señal B
#define T_FALLA_HAZ       pms(P_FALLA_HAZ)   // haz "cortado" seguido = falla de fotocelda o cable
const unsigned long T_REAFIRMAR_DF    = 600000UL; // reenvía el volumen al DFPlayer cada 10 min en reposo

// ---------- Estado ----------
enum Estado { DORMIDO, VIGILANDO, ALARMA, MANTENIMIENTO };
enum Fase   { F_SIRENA, F_PAUSA, F_MENSAJE, F_ESPERA };
Estado estado = DORMIDO;
Fase fase = F_ESPERA;

unsigned long tAbierto = 0;          // última vez que el portillón estaba abierto
unsigned long tCerrado = 0;          // última vez que el portillón estaba cerrado
bool fallaPortillon = false, fallaHaz = false;
uint16_t cntFallas = 0;
uint8_t causaReinicio = 0;
unsigned long tReafirmar = 0;

// ---------- Causa del reinicio ----------
const __FlashStringHelper* textoReinicio() {
  if (causaReinicio & (1 << WDRF))  return F("watchdog");
  if (causaReinicio & (1 << BORF))  return F("brown-out");
  if (causaReinicio & (1 << EXTRF)) return F("reset");
  if (causaReinicio & (1 << PORF))  return F("encendido");
  return F("?");
}

unsigned long tCondicion = 0;        // última vez que NO se cumplía "cerrado y haz libre"
unsigned long tHazLibre = 0;
unsigned long tHazCortado = 0;       // última vez que el haz estaba cortado
enum Paso { P_ENTRANDO, P_DENTRO, P_SALIENDO };
Paso paso = P_ENTRANDO;
uint16_t nCiclo = 0;
bool graciaActiva = false;
bool avisoDentro = false;         // aviso a quien quedó dentro (v3.3)
bool dentroCiclo = false;         // paridad de cruces a contraflujo en el ciclo abierto
bool dentroTecnico = false;       // la marca "quedó dentro" viene del fin de mantenimiento
bool rearmeLargo = false;         // tras una salida aceptada: rearmar con T_REARME_SALIDA
bool cicloAbierto = false;        // desde que el portillón abre hasta que se arma: se cuentan pasos
unsigned long tGracia = 0;
uint16_t cntAlarmas = 0, cntSalio = 0, cntTiempo = 0, cntPortillon = 0, cntGracia = 0;
enum { FIN_SALIO, FIN_TIEMPO, FIN_PORTILLON };
unsigned long tFase = 0;
unsigned long tDetenida = 0;         // última vez que NO había "abierto y haz cortado"
unsigned long tUltimoAviso = 0;
uint8_t nAvisos = 0;

const char* NOMBRE_ESTADO[] = {"DORMIDO", "VIGILANDO", "ALARMA", "MANTENIMIENTO"};
const char* NOMBRE_FASE[]   = {"sirena", "pausa", "mensaje de voz", "espera salida"};

// ---------- Entradas con antirrebote ----------
enum { E_PORTILLON, E_HAZ, E_HONGO, E_ENTRADA, E_MEDIO, N_ENTRADAS };
struct Entrada {
  uint8_t pin;
  unsigned long tRebote;
  bool crudo;
  bool estable;
  unsigned long tCambio;
  uint16_t flancos;
  bool cambio;           // cambió el estado estable en esta vuelta
};
Entrada ent[N_ENTRADAS] = {
  {PIN_PORTILLON, T_REB_PORTILLON},
  {PIN_FOTOCELDA, T_REB_HAZ},
  {PIN_HONGO,     T_REB_HONGO},
  {PIN_ENTRADA,   T_REB_ENTRADA},
  {PIN_MEDIO,     T_REB_ENTRADA},
};
const char* TXT_LOW[N_ENTRADAS]  = {PORTILLON_CERRADO_EN_BAJO ? "D3 rele B: LOW  -> portillon CERRADO" : "D3 rele B: LOW  -> portillon ABIERTO",
                                    HAZ_CORTADO_EN_ALTO ? "D2 haz: LOW  -> LIBRE" : "D2 haz: LOW  -> CORTADO",
                                    "D7 hongo: LOW  -> LIBERADO",
                                    ENTRADA_CORTADA_EN_BAJO ? "A0 entrada: LOW  -> CORTADA" : "A0 entrada: LOW  -> LIBRE",
                                    MEDIO_CORTADO_EN_BAJO ? "A1 medio: LOW  -> CORTADO" : "A1 medio: LOW  -> LIBRE"};
const char* TXT_HIGH[N_ENTRADAS] = {PORTILLON_CERRADO_EN_BAJO ? "D3 rele B: HIGH -> portillon ABIERTO" : "D3 rele B: HIGH -> portillon CERRADO",
                                    HAZ_CORTADO_EN_ALTO ? "D2 haz: HIGH -> CORTADO" : "D2 haz: HIGH -> LIBRE",
                                    "D7 hongo: HIGH -> ENCLAVADO",
                                    ENTRADA_CORTADA_EN_BAJO ? "A0 entrada: HIGH -> LIBRE" : "A0 entrada: HIGH -> CORTADA",
                                    MEDIO_CORTADO_EN_BAJO ? "A1 medio: HIGH -> LIBRE" : "A1 medio: HIGH -> CORTADO"};

void entradasIniciar() {
  for (uint8_t i = 0; i < N_ENTRADAS; i++) pinMode(ent[i].pin, INPUT_PULLUP);
  delay(5);
  unsigned long ahora = millis();
  for (uint8_t i = 0; i < N_ENTRADAS; i++) {
    ent[i].crudo = ent[i].estable = digitalRead(ent[i].pin);
    ent[i].tCambio = ahora;
    ent[i].flancos = 0;
  }
}

void entradasLeer(unsigned long ahora) {
  for (uint8_t i = 0; i < N_ENTRADAS; i++) {
    Entrada &e = ent[i];
    e.cambio = false;
    bool lectura = digitalRead(e.pin);
    if (lectura != e.crudo) {
      e.crudo = lectura;
      e.tCambio = ahora;
      if (e.flancos < 65535) e.flancos++;
    }
    if (e.crudo != e.estable && ahora - e.tCambio >= e.tRebote) {
      e.estable = e.crudo;
      e.cambio = true;
      if (DEBUG_SERIE) {
        Serial.print(ahora); Serial.print(F(" ms  "));
        Serial.println(e.estable ? TXT_HIGH[i] : TXT_LOW[i]);
      }
    }
  }
}

bool portillonCerrado() { return ent[E_PORTILLON].estable == (PORTILLON_CERRADO_EN_BAJO ? LOW : HIGH); }
bool hazCortado()       { return ent[E_HAZ].estable == (HAZ_CORTADO_EN_ALTO ? HIGH : LOW); }
bool hongoEnclavado()   { return ent[E_HONGO].estable == HIGH; }      // NC abierto = enclavado
bool medioCortado()     { return ent[E_MEDIO].estable == (MEDIO_CORTADO_EN_BAJO ? LOW : HIGH); }
bool entradaCortada()   { return ent[E_ENTRADA].estable == (ENTRADA_CORTADA_EN_BAJO ? LOW : HIGH); }

// ---------- Serie por software, solo TX, 9600 baudios 8N1 ----------
#if SERIE_SW
SoftwareSerial dfSerie(10, PIN_DF_TX);   // RX (10) sin conectar · TX = D9
void dfEnviarByte(uint8_t b) { dfSerie.write(b); }
#else
const uint16_t T_BIT_US = 103;
volatile uint8_t* dfPuerto;
uint8_t dfMascara;
void dfEnviarByte(uint8_t b) {
  uint8_t sreg = SREG;
  cli();
  *dfPuerto &= ~dfMascara;                 // bit de inicio
  delayMicroseconds(T_BIT_US);
  for (uint8_t i = 0; i < 8; i++) {
    if (b & 1) *dfPuerto |= dfMascara; else *dfPuerto &= ~dfMascara;
    delayMicroseconds(T_BIT_US);
    b >>= 1;
  }
  *dfPuerto |= dfMascara;                  // bit de parada
  delayMicroseconds(T_BIT_US);
  SREG = sreg;
}
#endif

// ---------- DFPlayer (tramas directas, compatibles con clones) ----------
unsigned long tUltimoDF = 0;
unsigned long tUltimaVoz = 0;
bool dfPendiente = false;
uint8_t pendCmd, pendP1, pendP2;
unsigned long tVozEnviada = 0;
bool vozSonando = false;
bool ampEncendido = false;
unsigned long tAmp = 0;

void ampSet(bool on) {
  if (!USAR_AMP) return;
  digitalWrite(PIN_AMP, (on == AMP_ACTIVO_ALTO) ? HIGH : LOW);
  if (DEBUG_SERIE && on != ampEncendido) Serial.println(on ? F("[AMP] ON") : F("[AMP] OFF"));
  ampEncendido = on;
  tAmp = millis();
}

void dfComando(uint8_t cmd, uint8_t p1, uint8_t p2) {
  uint8_t trama[10] = {0x7E, 0xFF, 0x06, cmd, 0x00, p1, p2, 0, 0, 0xEF};
  int16_t suma = 0;
  for (uint8_t i = 1; i < 7; i++) suma += trama[i];
  suma = -suma;
  trama[7] = (uint8_t)(suma >> 8);
  trama[8] = (uint8_t)(suma & 0xFF);
  for (uint8_t i = 0; i < 10; i++) dfEnviarByte(trama[i]);
  tUltimoDF = millis();
}

void dfServicio(unsigned long ahora) {
  if (!dfPendiente || ahora - tUltimoDF < T_DF_MIN) return;
  if (USAR_AMP && pendCmd == 0x0F) {            // primero el amplificador, después la voz
    if (!ampEncendido) { ampSet(true); return; }
    if (ahora - tAmp < T_AMP_ARRANQUE) return;
  }
  dfPendiente = false;
  dfComando(pendCmd, pendP1, pendP2);
  vozSonando = (pendCmd == 0x0F);
  tVozEnviada = ahora;
  if (DEBUG_SERIE) {
    if (pendCmd == 0x0F) { Serial.print(F("[VOZ] mensaje ")); Serial.println(pendP2); }
    else Serial.println(F("[VOZ] detener"));
  }
}

void dfEncolar(uint8_t cmd, uint8_t p1, uint8_t p2) {
  pendCmd = cmd; pendP1 = p1; pendP2 = p2;
  dfPendiente = true;
  dfServicio(millis());
}

// Apaga el amplificador cuando el mensaje terminó (por BUSY o por tiempo) más una cola
void ampServicio(unsigned long ahora) {
  if (!USAR_AMP || !ampEncendido || dfPendiente) return;
  if (vozSonando) {
    bool fin = USAR_BUSY ? (ahora - tVozEnviada >= T_BUSY_ARRANQUE && digitalRead(PIN_DF_BUSY) == HIGH)
                           || ahora - tVozEnviada >= T_MENSAJE_MAX
                         : ahora - tVozEnviada >= T_MENSAJE;
    if (!fin) return;
    vozSonando = false;
    tVozEnviada = ahora;                          // desde aquí cuenta la cola
  }
  if (ahora - tVozEnviada >= T_AMP_COLA) ampSet(false);
}

void dfSeleccionarSD()          { dfComando(0x09, 0x00, 0x02); }
void dfVolumen(uint8_t v)       { dfComando(0x06, 0x00, v); if (DEBUG_SERIE) { Serial.print(F("[VOZ] volumen ")); Serial.println(v); } }
void dfReproducir(uint8_t arch) { tUltimaVoz = millis(); dfEncolar(0x0F, CARPETA, arch); }
void dfDetener()                { dfEncolar(0x16, 0x00, 0x00); }

// ---------- Salidas ----------
bool sirenaEstado = false;
bool sirenaAvisoIgnorada = false;
bool sirenaPrueba = false;

void sirena(bool encendida) {
  if (encendida && !USAR_SIRENA) {
    if (DEBUG_SERIE && !sirenaAvisoIgnorada) {
      Serial.println(F("[SIRENA] ignorada (USAR_SIRENA = false)"));
      sirenaAvisoIgnorada = true;
    }
    return;
  }
  digitalWrite(PIN_SIRENA, (encendida != SIRENA_ACTIVA_BAJA) ? HIGH : LOW);
  if (DEBUG_SERIE && encendida != sirenaEstado) {
    Serial.println(encendida ? F("[SIRENA] ON") : F("[SIRENA] OFF"));
  }
  sirenaEstado = encendida;
}

// ---------- Ciclo de alarma ----------
uint8_t msgIntrusion() { return (nCiclo >= 2 && MSG_INTRUSION_2) ? MSG_INTRUSION_2 : MSG_INTRUSION; }
void iniciarCiclo(unsigned long ahora) {
  nCiclo++;
  if (DEBUG_SERIE) { Serial.print(F("[ALARMA] ciclo ")); Serial.println(nCiclo); }
  if (USAR_SIRENA && SIRENA_SONORA) {
    sirena(true);
    fase = F_SIRENA;
  } else {
    dfReproducir(msgIntrusion());
    fase = F_MENSAJE;
  }
  tFase = ahora;
}

void salirAlarma(uint8_t motivo);
void marcarDentro(unsigned long ahora, bool conAviso, const __FlashStringHelper* motivo, bool tecnico = false);

void avanzarCiclo(unsigned long ahora) {
  switch (fase) {
    case F_SIRENA:
      if (ahora - tFase >= T_SIRENA) { sirena(false); fase = F_PAUSA; tFase = ahora; }
      break;
    case F_PAUSA:
      if (ahora - tFase >= T_PAUSA) { dfReproducir(msgIntrusion()); fase = F_MENSAJE; tFase = ahora; }
      break;
    case F_MENSAJE: {
      bool fin;
      if (USAR_BUSY) fin = (ahora - tFase >= T_BUSY_ARRANQUE && digitalRead(PIN_DF_BUSY) == HIGH)
                           || ahora - tFase >= T_MENSAJE_MAX;
      else           fin = ahora - tFase >= T_MENSAJE;
      if (fin) { fase = F_ESPERA; tFase = ahora; }
      break;
    }
    case F_ESPERA:
      if (ahora - tFase >= T_ESPERA) {
        if (MAX_CICLOS && nCiclo >= MAX_CICLOS) salirAlarma(FIN_TIEMPO);
        else iniciarCiclo(ahora);
      }
      break;
  }
}

void iniciarAlarma(unsigned long ahora) {
  if (DEBUG_SERIE) Serial.println(F("[ALARMA] intrusion detectada (haz cortado)"));
  cntAlarmas++;
  graciaActiva = false;
  avisoDentro = false;
  sirenaPrueba = false;
  estado = ALARMA;
  paso = P_ENTRANDO;
  nCiclo = 0;
  if (USAR_SIRENA && !SIRENA_SONORA) sirena(true);   // baliza fija durante toda la alarma
  iniciarCiclo(ahora);
}

void salirAlarma(uint8_t motivo) {
  if (DEBUG_SERIE) {
    if (motivo == FIN_SALIO)       Serial.println(F("[ALARMA] fin: la persona salio, rearmando"));
    else if (motivo == FIN_TIEMPO) Serial.println(F("[ALARMA] fin: limite de ciclos, rearmando"));
    else                           Serial.println(F("[ALARMA] fin: portillon abierto"));
  }
  if (motivo == FIN_SALIO) cntSalio++;
  else if (motivo == FIN_TIEMPO) cntTiempo++;
  else cntPortillon++;
  bool personaDentro = (motivo == FIN_TIEMPO && paso == P_DENTRO);     // quedó en el área: salida sin plazo corto
  if (motivo == FIN_TIEMPO && paso == P_SALIENDO) rearmeLargo = true;   // iba cruzando para salir
  if (motivo == FIN_SALIO) rearmeLargo = true;
  if (motivo == FIN_PORTILLON && paso == P_DENTRO) {
    dentroCiclo = true;
    if (DEBUG_SERIE) Serial.println(F("[SENTIDO] alarma cortada con la persona dentro: entra al conteo"));
  }
  graciaActiva = (motivo == FIN_TIEMPO && T_GRACIA > 0 && !personaDentro && paso != P_SALIENDO);
  tGracia = millis();
  if (DEBUG_SERIE && graciaActiva) { Serial.print(F("[GRACIA] ")); Serial.print(T_GRACIA / 1000); Serial.println(F(" s para salir sin alarma")); }
  sirena(false);
  dfDetener();
  if (personaDentro) marcarDentro(millis(), false, F("la alarma termino con la persona dentro"));
  estado = DORMIDO;   // con el portillón cerrado y el haz libre se rearma solo tras T_ARMADO
}

// Durante la gracia, el primer cruce se acepta como salida: no hay alarma y se rearma al quedar libre
void vencerGracia(unsigned long ahora) {
  if (graciaActiva && ahora - tGracia >= T_GRACIA) {
    graciaActiva = false;
    if (DEBUG_SERIE) Serial.println(F("[GRACIA] terminada"));
  }
}

bool cruceDeGracia(unsigned long ahora) {
  vencerGracia(ahora);
  if (!graciaActiva) return false;
  graciaActiva = false;
  rearmeLargo = true;
  cntGracia++;
  if (DEBUG_SERIE) Serial.println(F("[GRACIA] cruce aceptado como salida, sin alarma"));
  return true;
}

// Seguimiento del cruce con un solo haz: entrar (cortar y liberar) -> dentro -> salir (cortar y liberar)
void seguirPersona(unsigned long ahora, bool corte, bool intrusion) {
  switch (paso) {
    case P_ENTRANDO:
      if (!corte && ahora - tHazCortado >= T_DENTRO) {
        paso = P_DENTRO;
        if (DEBUG_SERIE) Serial.println(F("[PASO] persona dentro del area"));
      }
      break;
    case P_DENTRO:
      if (intrusion) {
        paso = P_SALIENDO;
        if (DEBUG_SERIE) Serial.println(F("[PASO] cruzando el haz para salir"));
      }
      break;
    case P_SALIENDO:
      if (!corte && ahora - tHazCortado >= T_SALIO) salirAlarma(FIN_SALIO);
      break;
  }
}

// ---------- Sentido del paso ----------
// CON fotocelda del medio (USAR_MEDIO): la zona vigilada es la que queda entre las hojas (M) y el haz (H).
//   zN = personas en la zona que entraron por las hojas (flujo normal, saldrán por el haz)
//   zC = personas en la zona que entraron por el haz (contraflujo)
//   Corte de M: si hay alguien a contraflujo y no hubo entrada reciente, ese avanza hacia la entrada (zC-1);
//               si no, alguien entra a la zona por las hojas (zN+1).
//   Corte de H: si hay alguien del flujo normal, sale (zN-1); si no, alterna contraflujo (entra / vuelve a salir).
//   Al armarse: zC > 0 = alguien quedó dentro (aviso + salida sin alarma); zN > 0 = rezagados que aún
//   deben cruzar el haz: sus cruces en los próximos T_REZAGO no disparan la alarma.
// SIN fotocelda del medio: conteo de la v3.5 (entrada vs haz) inclinado a "salió" ante la duda.
const unsigned long T_PAR     = 5000;   // entrada -> medio dentro de esto = paso normal
const unsigned long T_REZAGO  = 10000;  // tras armar, cruces del haz aceptados a rezagados
uint8_t credE = 0, zN = 0, zC = 0, rezagados = 0;
const uint8_t MAX_REZAGADOS = 2;          // más de 2 personas entre las hojas y el haz al cerrar no es creíble
const unsigned long T_EDAD_REZAGO = 6000;  // pasó las hojas más de esto antes del cierre: ya no es rezagado
unsigned long tZN[9];                      // momento en que entró cada persona de zN (orden de llegada)
void znAgregar(unsigned long t) { if (zN < 9) tZN[zN++] = t; }
void znQuitarAntiguo() { if (!zN) return; for (uint8_t i = 1; i < zN; i++) tZN[i - 1] = tZN[i]; zN--; }
void znQuitarReciente() { if (zN) zN--; }
bool eTrasDentro = false;               // sin medio: hubo paso por la entrada después del contraflujo
bool quedoDentro = false;               // alguien quedó dentro con el portillón armado
unsigned long tQuedo = 0, tLibreE = 0, tLibreH = 0, tLibreM = 0, tAvDentro = 0, tUltE = 0, tArmado = 0;
unsigned long tAvMedio = 0;
uint8_t nAvDentro = 0;

void sentidoBorrar() { cicloAbierto = false; credE = 0; zN = zC = rezagados = 0; dentroCiclo = false;
                       eTrasDentro = false; quedoDentro = false; avisoDentro = false; }

void marcarDentro(unsigned long ahora, bool conAviso, const __FlashStringHelper* motivo, bool tecnico) {
  quedoDentro = true;
  dentroTecnico = tecnico;
  tQuedo = ahora;
  graciaActiva = false;               // reemplaza a la gracia corta
  if (DEBUG_SERIE) { Serial.print(F("[SENTIDO] ")); Serial.print(motivo);
                     Serial.print(F(": su primer cruce sera salida (plazo ")); Serial.print(pval[P_PLAZO]); Serial.println(F(" min)")); }
  avisoDentro = conAviso && pval[P_MSG_DENTRO] && MAX_AVISOS;
  nAvDentro = 0;
  tAvDentro = ahora - T_AVISO_REP;    // el primer aviso sale de inmediato
}

// Devuelve true si el sensor empezó un paso nuevo (cortes unidos por T_UNION)
bool pasoNuevo(uint8_t e, bool cortado, unsigned long &tLibre, unsigned long ahora) {
  if (!ent[e].cambio) return false;
  if (!cortado) { tLibre = ahora; return false; }
  return ahora - tLibre >= (e == E_MEDIO ? T_UNION_MEDIO : T_UNION);
}

void sentidoServicio(unsigned long ahora, bool cerrado) {
  if (!cerrado) cicloAbierto = true;
  bool contar = (estado == DORMIDO && cicloAbierto);
  bool pE = pasoNuevo(E_ENTRADA, entradaCortada(), tLibreE, ahora);
  bool pH = pasoNuevo(E_HAZ, hazCortado(), tLibreH, ahora);
  bool pM = USAR_MEDIO && pasoNuevo(E_MEDIO, medioCortado(), tLibreM, ahora);

  // Quien venía "dentro" de antes (alarma cortada, reapertura) pasa al conteo del ciclo abierto
  if (USAR_MEDIO && dentroCiclo) { dentroCiclo = false; if (zC < 9) zC++; }

  if (pE) {
    tUltE = ahora;
    if (contar) { if (credE < 9) credE++; if (dentroCiclo) eTrasDentro = true; }
  }

  if (USAR_MEDIO) {
    if (pM) {
      if (contar && !cerrado) {
        if (zC && ahora - tUltE > T_PAR) {
          zC--;
          if (DEBUG_SERIE) Serial.println(F("[SENTIDO] contraflujo: cruzo las hojas hacia la entrada"));
        } else znAgregar(ahora);
      } else if (cerrado && estado != MANTENIMIENTO) {
        if (DEBUG_SERIE) Serial.println(F("[SENTIDO] corte en el medio con el portillon cerrado"));
        if (pval[P_MSG_MEDIO] && ahora - tAvMedio >= T_AVISO_REP && estado != ALARMA) {
          dfReproducir(pval[P_MSG_MEDIO]);
          tAvMedio = ahora;
        }
      }
    }
    if (pH && contar) {
      if (zN) {
        znQuitarAntiguo();
        if (DEBUG_SERIE) Serial.println(F("[SENTIDO] paso normal (medio -> salida)"));
      } else if (zC) {                                     // ante la duda, se asume que volvió a salir
        zC--;
        if (DEBUG_SERIE) Serial.println(F("[SENTIDO] contraflujo: volvio a salir por la salida"));
      } else {
        zC++;
        if (DEBUG_SERIE) Serial.println(F("[SENTIDO] contraflujo: alguien entro por la salida"));
      }
    }
  } else if (pH && contar) {                               // sin medio: entrada vs haz
    if (credE) {
      credE--;
      if (DEBUG_SERIE) Serial.println(F("[SENTIDO] paso normal (entrada -> salida)"));
    } else {
      dentroCiclo = !dentroCiclo;
      eTrasDentro = false;
      if (DEBUG_SERIE) Serial.println(dentroCiclo ? F("[SENTIDO] contraflujo: alguien entro por la salida")
                                                  : F("[SENTIDO] contraflujo: volvio a salir por la salida"));
    }
  }

  // Si el portillón se abre con alguien dentro, esa persona pasa a contarse en el ciclo abierto
  if (quedoDentro && !cerrado) {
    quedoDentro = false;
    avisoDentro = false;
    if (dentroTecnico) {                                  // el técnico sale con el flujo normal
      if (DEBUG_SERIE) Serial.println(F("[SENTIDO] portillon abierto: se descarta la marca del tecnico"));
    } else {
      dentroCiclo = true;
      if (DEBUG_SERIE) Serial.println(F("[SENTIDO] portillon abierto con alguien dentro: se vuelve a contar"));
    }
  }
  if (quedoDentro && ahora - tQuedo >= pms(P_PLAZO)) {
    quedoDentro = false;
    avisoDentro = false;
    if (DEBUG_SERIE) Serial.println(F("[SENTIDO] plazo vencido: el proximo cruce vuelve a ser alarma"));
  }
  if (rezagados && ahora - tArmado > T_REZAGO) rezagados = 0;
}

// Al armarse: cierra el ciclo abierto y decide si alguien quedó dentro
void revisarDentro(unsigned long ahora) {
  bool dentro;
  tArmado = ahora;
  if (USAR_MEDIO) {
    uint8_t k = (zC < zN) ? zC : zN;                      // medio ambiguo: contraflujo que cruzó hacia la entrada
    if (k) {
      zC -= k;
      for (uint8_t i = 0; i < k; i++) znQuitarReciente();
      if (DEBUG_SERIE) Serial.println(F("[SENTIDO] conteo ambiguo: se asume que el de contraflujo cruzo las hojas hacia la entrada"));
    }
    dentro = (zC > 0);
    rezagados = 0;
    for (uint8_t i = 0; i < zN; i++) if (tZN[i] + T_EDAD_REZAGO >= tAbierto) rezagados++;   // tAbierto = cierre
    if (rezagados > MAX_REZAGADOS) rezagados = MAX_REZAGADOS;
    if (DEBUG_SERIE && zN) {
      Serial.print(F("[SENTIDO] rezagados por cruzar el haz: ")); Serial.print(rezagados);
      if (zN > rezagados) { Serial.print(F(" (descartados: ")); Serial.print(zN - rezagados); Serial.print(')'); }
      Serial.println();
    }
  } else {
    dentro = dentroCiclo;
    if (dentro && (credE || eTrasDentro)) {               // ante la duda, se asume que salió
      dentro = false;
      if (DEBUG_SERIE) Serial.println(F("[SENTIDO] salio por la entrada"));
    }
  }
  credE = 0; zN = zC = 0;
  dentroCiclo = false; eTrasDentro = false;
  if (dentro) marcarDentro(ahora, true, F("quedo alguien dentro al cerrar"));
}

// Cruce con el sistema armado: ¿es un rezagado del flujo normal?
bool cruceDeRezagado(unsigned long ahora) {
  if (!rezagados || ahora - tArmado > T_REZAGO) return false;
  rezagados--;
  rearmeLargo = true;
  if (DEBUG_SERIE) Serial.println(F("[SENTIDO] rezagado: paso normal tardio, sin alarma"));
  return true;
}

// Cruce con el sistema armado: ¿es la salida de quien quedó dentro?
bool cruceDeDentro() {
  if (!quedoDentro) return false;
  quedoDentro = false;
  avisoDentro = false;
  rearmeLargo = true;
  if (DEBUG_SERIE) Serial.println(F("[SENTIDO] salio quien quedo dentro, sin alarma"));
  if (millis() - tAvDentro < T_AVISO_REP) dfDetener();     // su aviso puede seguir sonando: se corta
  return true;
}

void avisoDentroServicio(unsigned long ahora) {
  if (!avisoDentro) return;
  if (!quedoDentro || estado != VIGILANDO || nAvDentro >= MAX_AVISOS) { avisoDentro = false; return; }
  if (ahora - tAvDentro >= T_AVISO_REP && ahora - tUltimaVoz >= T_VOZ_LIBRE) {
    nAvDentro++;
    if (DEBUG_SERIE) { Serial.print(F("[SENTIDO] aviso a quien quedo dentro ")); Serial.print(nAvDentro);
                       Serial.print('/'); Serial.println(MAX_AVISOS); }
    dfReproducir(pval[P_MSG_DENTRO]);
    tAvDentro = ahora;
  }
}

void entrarMantenimiento() {
  sentidoBorrar();
  rearmeLargo = false;
  sirena(false);
  dfReproducir(MSG_MANTENIMIENTO);
  estado = MANTENIMIENTO;
}

void salirMantenimiento(unsigned long ahora) {
  dfReproducir(MSG_ACTIVO);
  marcarDentro(ahora, false, F("fin de mantenimiento, el tecnico puede seguir dentro"), true);
  tCondicion = ahora;
  tDetenida = ahora;
  nAvisos = 0;
  estado = DORMIDO;
}

void avisoCierre(unsigned long ahora) {
  if (!USAR_AVISO_CIERRE) return;
  if (ahora - tDetenida < T_DETENIDA || nAvisos >= MAX_AVISOS) return;
  if (ahora - tUltimaVoz < T_VOZ_LIBRE) return;
  if (nAvisos == 0 || ahora - tUltimoAviso >= T_AVISO_REP) {
    nAvisos++;
    if (DEBUG_SERIE) { Serial.print(F("[AVISO] cierre ")); Serial.print(nAvisos); Serial.print('/'); Serial.println(MAX_AVISOS); }
    dfReproducir(MSG_AVISO_CIERRE);
    tUltimoAviso = ahora;
  }
}

// ---------- Ajustes: EEPROM y menú ----------
// EEPROM: 2 = marca · 3..(3+N_PARAM-1) = valores · siguiente = suma de control
const uint8_t EE_P_MARCA = 0x3D;   // cambia si cambia la lista de ajustes
const uint8_t EE_P_MARCA_ANT = 0x3C; // v3.4-v3.5: 13 ajustes, se migran
const uint8_t N_PARAM_ANT = 13;
const uint8_t EE_P_BASE  = 3;
bool menuActivo = false, menuSucio = false;
uint8_t menuSel = 0;
unsigned long tMenu = 0;

uint8_t pMin(uint8_t i)  { return pgm_read_byte(&PARAM[i].minimo); }
uint8_t pMax(uint8_t i)  { return pgm_read_byte(&PARAM[i].maximo); }
uint8_t pFab(uint8_t i)  { return pgm_read_byte(&PARAM[i].fabrica); }
uint8_t pPaso(uint8_t i) { return pgm_read_byte(&PARAM[i].paso); }

void paramFabrica() { for (uint8_t i = 0; i < N_PARAM; i++) pval[i] = pFab(i); }

bool paramMigrado = false;
bool paramCargar() {
  paramFabrica();
  uint8_t marca = EEPROM.read(2);
  uint8_t n = (marca == EE_P_MARCA) ? N_PARAM : (marca == EE_P_MARCA_ANT) ? N_PARAM_ANT : 0;
  if (!n) return false;
  uint8_t suma = 0, v[N_PARAM];
  for (uint8_t i = 0; i < n; i++) {
    v[i] = EEPROM.read(EE_P_BASE + i);
    suma += v[i];
    if (v[i] < pMin(i) || v[i] > pMax(i)) return false;
  }
  if (EEPROM.read(EE_P_BASE + n) != suma) return false;
  for (uint8_t i = 0; i < n; i++) pval[i] = v[i];          // los ajustes nuevos quedan de fábrica
  paramMigrado = (n != N_PARAM);
  return true;
}

void paramGuardar() {
  uint8_t suma = 0;
  for (uint8_t i = 0; i < N_PARAM; i++) { EEPROM.update(EE_P_BASE + i, pval[i]); suma += pval[i]; }
  EEPROM.update(EE_P_BASE + N_PARAM, suma);
  EEPROM.update(2, EE_P_MARCA);
  menuSucio = false;
  Serial.println(F("[AJUSTES] guardados en EEPROM"));
}

void paramValor(uint8_t v, uint8_t u) {
  if (u == U_DS) { Serial.print(v / 10); Serial.print('.'); Serial.print(v % 10); Serial.print(F(" s")); }
  else { Serial.print(v); if (u == U_S) Serial.print(F(" s")); else if (u == U_MIN) Serial.print(F(" min")); }
}

void paramLinea(uint8_t i, bool marca) {
  uint8_t u = pgm_read_byte(&PARAM[i].unidad);
  Serial.print(marca ? F(" > ") : F("   "));
  if (i < 9) Serial.print(' ');
  Serial.print(i + 1); Serial.print(F(") "));
  Serial.print((const __FlashStringHelper*)pgm_read_ptr(&PARAM[i].nombre));
  Serial.print(F(": ")); paramValor(pval[i], u);
  if (pval[i] != pFab(i)) { Serial.print(F("   [fabrica ")); paramValor(pFab(i), u); Serial.print(']'); }
  Serial.println();
}

void menuMostrar() {
  Serial.println(F("=== AJUSTES ===  n/p mover · +/- cambiar · g guardar · d fabrica · q salir"));
  for (uint8_t i = 0; i < N_PARAM; i++) paramLinea(i, i == menuSel);
}

void menuCerrar(bool porTiempo) {
  menuActivo = false;
  Serial.print(porTiempo ? F("[AJUSTES] menu cerrado por inactividad") : F("[AJUSTES] menu cerrado"));
  Serial.println(menuSucio ? F(" · cambios SIN guardar: se pierden al reiniciar (m y g para guardar)") : F(""));
}

// Devuelve true si la tecla era del menú
bool menuTecla(char c) {
  tMenu = millis();
  if (c == 'n') { menuSel = (menuSel + 1) % N_PARAM; paramLinea(menuSel, true); }
  else if (c == 'p') { menuSel = (menuSel + N_PARAM - 1) % N_PARAM; paramLinea(menuSel, true); }
  else if (c == '+' || c == '-') {
    int v = pval[menuSel] + (c == '+' ? pPaso(menuSel) : -pPaso(menuSel));
    if (v < pMin(menuSel)) v = pMin(menuSel);
    if (v > pMax(menuSel)) v = pMax(menuSel);
    if (v != pval[menuSel]) { pval[menuSel] = v; menuSucio = true; }
    paramLinea(menuSel, true);
  }
  else if (c == 'g') paramGuardar();
  else if (c == 'd') { paramFabrica(); menuSucio = true; Serial.println(F("[AJUSTES] valores de fabrica cargados (g para guardar)")); menuMostrar(); }
  else if (c == 'q') menuCerrar(false);
  else if (c == 'm') menuMostrar();
  else return false;
  return true;
}

// ---------- Diagnóstico por monitor serie ----------
Estado dbgEstado = (Estado)255;
Fase dbgFase = (Fase)255;

void dbgEstadoActual() {
  Serial.print(F("estado=")); Serial.print(NOMBRE_ESTADO[estado]);
  Serial.print(F("  D3=")); Serial.print(ent[E_PORTILLON].estable);
  Serial.print(F(" D2=")); Serial.print(ent[E_HAZ].estable);
  Serial.print(F(" D7=")); Serial.print(ent[E_HONGO].estable);
  Serial.print(F(" A0=")); Serial.print(ent[E_ENTRADA].estable);
  Serial.print(F(" A1=")); Serial.print(ent[E_MEDIO].estable);
  Serial.print(F("  quedo dentro=")); Serial.print(quedoDentro ? F("si") : F("no"));
  Serial.print(F(" entradas=")); Serial.print(credE);
  Serial.print(F(" zona normal=")); Serial.print(zN); Serial.print(F(" contraflujo=")); Serial.print(zC);
  Serial.print(F("  volumen=")); Serial.print(volumen);
  Serial.print(F("  avisos=")); Serial.print(nAvisos);
  if (estado == ALARMA) {
    static const char* const NOMBRE_PASO[] = {"entrando", "dentro", "saliendo"};
    Serial.print(F("  ciclo=")); Serial.print(nCiclo);
    Serial.print(F("  persona=")); Serial.print(NOMBRE_PASO[paso]);
  }
  Serial.println();
  Serial.print(F("flancos crudos  D3=")); Serial.print(ent[E_PORTILLON].flancos);
  Serial.print(F(" D2=")); Serial.print(ent[E_HAZ].flancos);
  Serial.print(F(" D7=")); Serial.print(ent[E_HONGO].flancos);
  Serial.print(F(" A0=")); Serial.print(ent[E_ENTRADA].flancos);
  Serial.print(F(" A1=")); Serial.println(ent[E_MEDIO].flancos);
  Serial.print(F("eventos  alarmas=")); Serial.print(cntAlarmas);
  Serial.print(F(" salio=")); Serial.print(cntSalio);
  Serial.print(F(" limite=")); Serial.print(cntTiempo);
  Serial.print(F(" portillon=")); Serial.print(cntPortillon);
  Serial.print(F(" gracia=")); Serial.print(cntGracia);
  Serial.print(F("  encendido ")); Serial.print(millis() / 60000); Serial.println(F(" min"));
  Serial.print(F("fallas  portillon=")); Serial.print(fallaPortillon ? F("SI") : F("no"));
  Serial.print(F(" haz=")); Serial.print(fallaHaz ? F("SI") : F("no"));
  Serial.print(F(" total=")); Serial.print(cntFallas);
  Serial.print(F("  reinicio=")); Serial.println(textoReinicio());
}

void dbgComandos() {
  if (!Serial.available()) return;
  delay(5);                                   // deja llegar el resto si es texto pegado
  char c = 0;
  uint8_t n = 0;
  while (Serial.available()) {
    char x = Serial.read();
    if (x == '\r' || x == '\n' || x == ' ') continue;
    c = x;
    if (n < 255) n++;
  }
  if (n != 1) {
    if (n > 1) { Serial.print(F("[CMD] ignorado: ")); Serial.print(n); Serial.println(F(" caracteres juntos, usa una tecla a la vez")); }
    return;
  }
  {
    if (c >= 'A' && c <= 'Z') c += 32;
    if (menuActivo && menuTecla(c)) return;
    if (c == 'm') { menuActivo = true; tMenu = millis(); menuMostrar(); }
    else if (c >= '1' && c <= '6') dfReproducir(c - '0');
    else if (c == '+' && volumen < 30) { volumen++; dfVolumen(volumen); }
    else if (c == '-' && volumen > 0)  { volumen--; dfVolumen(volumen); }
    else if (c == 'x') dfDetener();
    else if (c == 's') {
      if (estado == ALARMA) {
        Serial.println(F("[SIRENA] prueba bloqueada durante la alarma"));
      } else {
        sirenaPrueba = !sirenaPrueba;
        digitalWrite(PIN_SIRENA, (sirenaPrueba != SIRENA_ACTIVA_BAJA) ? HIGH : LOW);
        sirenaEstado = sirenaPrueba;
        Serial.println(sirenaPrueba ? F("[SIRENA] rele ON (prueba)") : F("[SIRENA] rele OFF (prueba)"));
      }
    }
    else if (c == 'e') dbgEstadoActual();
    else if (c == 'r') {
      for (uint8_t i = 0; i < N_ENTRADAS; i++) ent[i].flancos = 0;
      cntAlarmas = cntSalio = cntTiempo = cntPortillon = cntGracia = cntFallas = 0;
      Serial.println(F("flancos y eventos en cero"));
    }
    else if (c == '?') Serial.println(F("1-6 mensaje, + - volumen, s rele sirena, x detener, e estado, r borrar flancos, m ajustes"));
  }
}

void dbgActualizar(unsigned long ahora) {
  if (!DEBUG_SERIE) return;
  if (estado != dbgEstado) {
    dbgEstado = estado;
    Serial.print(ahora); Serial.print(F(" ms  ESTADO -> "));
    Serial.println(NOMBRE_ESTADO[estado]);
  }
  if (estado == ALARMA && fase != dbgFase) {
    dbgFase = fase;
    Serial.print(ahora); Serial.print(F(" ms  CICLO -> "));
    Serial.println(NOMBRE_FASE[fase]);
  }
  if (estado != ALARMA) dbgFase = (Fase)255;
  if (menuActivo && ahora - tMenu >= 120000UL) menuCerrar(true);
  dbgComandos();
}

// ---------- Volumen en EEPROM ----------
const uint8_t EE_MARCA = 0xA5;     // dirección 0: marca · dirección 1: volumen
uint8_t volGuardado = 255;
unsigned long tCambioVol = 0;

void volumenCargar() {
  if (EEPROM.read(0) == EE_MARCA && EEPROM.read(1) <= 30) volumen = EEPROM.read(1);
  volGuardado = volumen;
}

void volumenGuardar(unsigned long ahora) {   // espera 3 s sin cambios para no gastar la EEPROM
  static uint8_t ultimo = 255;
  if (volumen != ultimo) { ultimo = volumen; tCambioVol = ahora; }
  if (volumen != volGuardado && ahora - tCambioVol >= 3000) {
    EEPROM.update(0, EE_MARCA);
    EEPROM.update(1, volumen);
    volGuardado = volumen;
    if (DEBUG_SERIE) { Serial.print(F("[VOZ] volumen guardado ")); Serial.println(volumen); }
  }
}

// ---------- Supervisión de señales ----------
// Un portillón real abre y cierra seguido; un haz real no queda cortado minutos.
// Si pasa, lo más probable es un cable cortado, un relé sin alimentación o la fotocelda desalineada.
void supervisar(unsigned long ahora, bool cerrado, bool corte) {
  bool fp = !cerrado && (ahora - tCerrado >= T_FALLA_PORTILLON);
  // En mantenimiento el haz no se evalúa: la falla queda como estaba (un técnico puede taparlo)
  bool fh = (estado == MANTENIMIENTO) ? fallaHaz : (corte && (ahora - tHazLibre >= T_FALLA_HAZ));
  if (fp != fallaPortillon) {
    fallaPortillon = fp;
    if (fp) cntFallas++;
    if (DEBUG_SERIE) Serial.println(fp ? F("[FALLA] portillon abierto demasiado tiempo: revisar rele B, su 12V/GND y el cable B")
                                       : F("[FALLA] resuelta: portillon volvio a cerrar"));
    if (fp && MSG_FALLA && estado != MANTENIMIENTO) dfReproducir(MSG_FALLA);   // en mantenimiento, solo log
  }
  if (fh != fallaHaz) {
    fallaHaz = fh;
    if (fh) cntFallas++;
    if (DEBUG_SERIE) Serial.println(fh ? F("[FALLA] haz cortado demasiado tiempo: revisar alineacion, ENFORCER y su cable")
                                       : F("[FALLA] resuelta: haz libre"));
    if (fh && MSG_FALLA && estado != ALARMA && estado != MANTENIMIENTO) dfReproducir(MSG_FALLA);
  }
}

// ---------- Programa ----------
void setup() {
  causaReinicio = MCUSR;
  MCUSR = 0;
  wdt_disable();
  bool ajustesEE = paramCargar();
  if (DEBUG_SERIE) {
    Serial.begin(115200);
    Serial.println(F("\n=== Alarma de voz v3.10 ==="));
    Serial.println(F("Pines: portillon D3 (rele B), haz D2 (opto NC), entrada A0 (opto 1), medio A1 (opto 3), hongo D7, DFPlayer TX D9, sirena D6"));
    Serial.println(ajustesEE ? F("Ajustes: guardados en EEPROM (m para ver)") : F("Ajustes: de fabrica (m para ver)"));
    if (paramMigrado) Serial.println(F("Ajustes: se conservaron los de la version anterior; el ajuste 14 queda de fabrica"));
    Serial.print(F("Polaridad: D3 ")); Serial.print(PORTILLON_CERRADO_EN_BAJO ? F("LOW") : F("HIGH"));
    Serial.print(F("=cerrado · D2 ")); Serial.print(HAZ_CORTADO_EN_ALTO ? F("HIGH") : F("LOW"));
    Serial.println(F("=haz cortado"));
    Serial.print(F("Reinicio por: ")); Serial.println(textoReinicio());
    Serial.println(F("Comandos: 1-6 mensaje, + - volumen, s rele sirena, x detener, e estado, r borrar, m ajustes, ? ayuda"));
  }
  if (paramMigrado) paramGuardar();                     // queda en el formato nuevo

  pinMode(PIN_LED, OUTPUT);
  pinMode(PIN_SIRENA, OUTPUT);
  if (USAR_AMP) { pinMode(PIN_AMP, OUTPUT); ampSet(false); }
  if (USAR_BUSY) pinMode(PIN_DF_BUSY, INPUT_PULLUP);
  volumenCargar();
  sirena(false);
  entradasIniciar();

  if (DEBUG_SERIE) {
    Serial.print(F("Arranque: hongo "));
    Serial.println(hongoEnclavado() ? F("ENCLAVADO (mantenimiento)") : F("LIBERADO"));
  }

#if SERIE_SW
  dfSerie.begin(9600);
#else
  pinMode(PIN_DF_TX, OUTPUT);
  dfPuerto = portOutputRegister(digitalPinToPort(PIN_DF_TX));
  dfMascara = digitalPinToBitMask(PIN_DF_TX);
  digitalWrite(PIN_DF_TX, HIGH);           // línea serie en reposo = alto
#endif
  delay(1500);
  dfSeleccionarSD();
  delay(200);
  dfVolumen(volumen);
  delay(200);

  if (hongoEnclavado()) {
    dfReproducir(MSG_MANTENIMIENTO);
    estado = MANTENIMIENTO;
  } else {
    dfReproducir(MSG_ACTIVO);
    estado = DORMIDO;
  }

  tAbierto = tCerrado = tCondicion = tHazLibre = tDetenida = tHazCortado = tReafirmar = millis();
  if (USAR_WATCHDOG) wdt_enable(WDTO_2S);
}

void loop() {
  wdt_reset();
  unsigned long ahora = millis();

  entradasLeer(ahora);
  bool cerrado = portillonCerrado();
  bool corte   = hazCortado();
  bool hongo   = hongoEnclavado();

  if (!cerrado) tAbierto = ahora;
  else tCerrado = ahora;
  if (!(cerrado && !corte)) tCondicion = ahora;              // armado: cerrado y haz libre
  if (!corte) tHazLibre = ahora;
  else tHazCortado = ahora;
  if (cerrado || !corte) tDetenida = ahora;                    // persona detenida: abierto y haz cortado
  if (cerrado || (!corte && ahora - tHazCortado >= T_NUEVA_DETENIDA)) nAvisos = 0;   // otra persona
  bool intrusion = (ahora - tHazLibre >= T_FILTRO);
  sentidoServicio(ahora, cerrado);

  if (hongo && estado != MANTENIMIENTO) entrarMantenimiento();
  else if (!hongo && estado == MANTENIMIENTO) salirMantenimiento(ahora);

  switch (estado) {
    case DORMIDO:
      if (cerrado && ahora - tAbierto >= T_CIERRE_SALIDA && ahora - tCondicion >= (rearmeLargo ? T_REARME_SALIDA : T_ARMADO)) {
        bool huboCiclo = cicloAbierto;                    // rearme sin apertura (tras una salida aceptada):
        estado = VIGILANDO; rearmeLargo = false; cicloAbierto = false;   // se conservan rezagados y plazo
        if (huboCiclo) revisarDentro(ahora);
      }
      else avisoCierre(ahora);
      if (fallaPortillon || fallaHaz) {           // doble destello cada 2 s
        unsigned int t = ahora % 2000;
        digitalWrite(PIN_LED, t < 120 || (t >= 300 && t < 420));
      } else digitalWrite(PIN_LED, LOW);
      break;

    case VIGILANDO:
      if (!cerrado) estado = DORMIDO;
      else if (intrusion) {
        if (cruceDeRezagado(ahora) || cruceDeDentro() || cruceDeGracia(ahora)) estado = DORMIDO;   // se rearma con el haz libre T_ARMADO
        else iniciarAlarma(ahora);
      }
      digitalWrite(PIN_LED, HIGH);
      break;

    case ALARMA:
      if (!cerrado) {
        salirAlarma(FIN_PORTILLON);
      } else {
        seguirPersona(ahora, corte, intrusion);
        if (estado == ALARMA) avanzarCiclo(ahora);
      }
      digitalWrite(PIN_LED, (ahora / 250) % 2);
      break;

    case MANTENIMIENTO:
      digitalWrite(PIN_LED, (ahora / 1000) % 2);
      break;
  }

  vencerGracia(ahora);
  avisoDentroServicio(ahora);
  supervisar(ahora, cerrado, corte);
  dfServicio(ahora);
  ampServicio(ahora);
  volumenGuardar(ahora);
  // Reafirma el volumen al DFPlayer en reposo: si se reinició por una caída de voltaje, recupera el nivel
  if (estado != ALARMA && ahora - tReafirmar >= T_REAFIRMAR_DF && !dfPendiente
      && ahora - tUltimoDF >= T_DF_MIN && ahora - tUltimaVoz >= T_VOZ_LIBRE) {
    dfComando(0x06, 0x00, volumen);
    tReafirmar = ahora;
  }
  dbgActualizar(ahora);
}
