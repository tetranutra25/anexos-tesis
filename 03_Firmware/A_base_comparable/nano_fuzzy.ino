#include <Arduino.h>
#include <avr/pgmspace.h>
struct ControlProfileFuzzy {
  float errorP = 0.35f;
  float derivP = 0.35f;
  float derivadaScale = 1.0f;
  float derivadaFilterAlpha = 0.35f;
  float oPequena = 0.03f;
  float oGrande = 0.05f;
  float deadzoneNorm = 0.03f;
  float pwmCrucero = 0.045f;
  float pwmMinCurva = 0.02f;
  float decaimientoCurva = 3.0f;
  float autoridadMaxima = 0.85f;
  float autoridadReversa = 0.30f;
  float umbralLineaFuerte = 0.55f;
  float umbralLineaMin = 0.30f;
  uint32_t timeoutLineaPerdidaMs = 500;
  float slewMaxPorSeg = 5.0f;
};
enum class ConfianzaLinea : uint8_t { FUERTE, DEBIL, PERDIDA };
struct EstadoNucleoFuzzy {
  float errorAnterior = 0.0f;
  float derivadaFiltrada = 0.0f;
  bool primerTick = true;
  float ultimaPosNormalizada = 0.0f;
  bool huboLineaAlgunaVez = false;
  uint32_t msSinLineaUsable = 0;
  float pwmIzqAnterior = 0.0f;
  float pwmDerAnterior = 0.0f;
};
struct ComandoRuedas {
  float pwmIzquierda = 0.0f;
  float pwmDerecha = 0.0f;
  bool detenidoPorSeguridad = false;
};
enum HilType : uint8_t {
  HELLO = 0x01, CAPABILITIES = 0x02, CONFIG = 0x03, CONFIG_ACK = 0x04,
  START = 0x10, STOP = 0x11, ARM_MOTORS = 0x12, ARM_ACK = 0x13,
  SENSOR_FRAME = 0x20, ACTUATOR_FRAME = 0x21,
  PROFILE_REPORT = 0x30, LOG = 0x40, ERROR_FRAME = 0x7E, RESET = 0x7F
};
const size_t MAX_RAW_FRAME = 96;
const size_t FRAME_HEADER_SIZE = 4;
const size_t FRAME_CRC_SIZE = 2;
const size_t MAX_PAYLOAD = MAX_RAW_FRAME - FRAME_HEADER_SIZE - FRAME_CRC_SIZE;
uint8_t g_frameBuf[MAX_RAW_FRAME];
uint8_t g_frameEncoded[MAX_RAW_FRAME + 2];
class Writer {
 public:
  uint8_t *data; size_t length = 0; bool ok = true;
  explicit Writer(uint8_t *buf) : data(buf) {}
  void u8(uint8_t v) { put(v); }
  void u32(uint32_t v) { for (uint8_t i = 0; i < 4; ++i) put((v >> (8 * i)) & 0xFF); }
  void f32(float v) { union { float f; uint8_t b[4]; } x; x.f = v; for (uint8_t i = 0; i < 4; ++i) put(x.b[i]); }
  void str(const char *s) { size_t n = strlen(s); if (n > 255) { ok = false; return; } u8((uint8_t)n); for (size_t i = 0; i < n; ++i) put((uint8_t)s[i]); }
 private:
  void put(uint8_t v) { if (length < MAX_PAYLOAD) data[length++] = v; else ok = false; }
};
class Reader {
 public:
  const uint8_t *data; size_t length, offset = 0;
  Reader(const uint8_t *p, size_t n) : data(p), length(n) {}
  bool u8(uint8_t &v) { if (offset >= length) return false; v = data[offset++]; return true; }
  bool u32(uint32_t &v) { uint8_t b[4]; for (uint8_t i = 0; i < 4; i++) if (!u8(b[i])) return false; v = (uint32_t)b[0] | ((uint32_t)b[1] << 8) | ((uint32_t)b[2] << 16) | ((uint32_t)b[3] << 24); return true; }
  bool f32(float &v) { union { float f; uint8_t b[4]; } x; for (uint8_t i = 0; i < 4; i++) if (!u8(x.b[i])) return false; v = x.f; return isfinite(v); }
  bool end() const { return offset == length; }
};
float calcularErrorYConfianza(const float *lecturas, float &confianza);
ConfianzaLinea clasificarConfianza(float confianza, const ControlProfileFuzzy &cfg);
float avanzarSlew(float anterior, float objetivo, float dtSeconds, float maxPorSeg);
void pertenenciaTriangularFuerte(float x, float p, float *pert);
ComandoRuedas calcularNucleoControlFuzzy(const float *lecturas, float dtSeconds, EstadoNucleoFuzzy &estado, const ControlProfileFuzzy &cfg);
void reiniciarEstadoNucleo(EstadoNucleoFuzzy &estado);
void detenerMotores();
void aplicarPwmFisico(float pwmIzq, float pwmDer);
void seleccionarCanalMux(uint8_t canal);
void leerSensoresCrudos(int16_t *destino);
void leerSensoresReales(float *destino);
void ejecutarCalibracion();
uint16_t calcularConfigHash();
uint16_t crc16(const uint8_t *bytes, size_t length, uint16_t crcInicial = 0xFFFF);
size_t cobsEncode(const uint8_t *input, size_t length, uint8_t *output, size_t capacity);
bool cobsDecode(const uint8_t *input, size_t length, uint8_t *output, size_t &outLength);
void sendFrame(uint8_t type, const Writer &payload);
void sendError(const char *code, const char *message);
void sendConfigAck(bool ok, const char *message);
void sendArmAck(bool ok, bool armado, const char *message);
void sendCapabilities();
void processMessage(uint8_t type, const uint8_t *payload, size_t length);
void processEncodedFrame(const uint8_t *encoded, size_t length);
bool esCaracterComandoValido(uint8_t b);
void reinyectarCandidatoComoBinario();
void procesarEntradaSerial();
void imprimirAyuda();
void imprimirEstado();
void ejecutarDump();
void ejecutarMedirCiclo();
void procesarComando(const char *cmd);
void inicializarCanarioPila();
int medirRamLibreActual();
uint16_t medirRamLibreMinimaHistorica();
#define NUM_SENSORS 16
const uint8_t PIN_MUX_OM = A2;
const uint8_t PIN_MUX_S0 = A0;
const uint8_t PIN_MUX_S1 = 9;
const uint8_t PIN_MUX_S2 = A1;
const uint8_t PIN_MUX_S3 = A3;
const uint16_t MUX_ASENTAMIENTO_US = 20;
const uint8_t PIN_DIR_IZQUIERDA = 5;
const uint8_t PIN_PWM_IZQUIERDA = 10;
const uint8_t PIN_DIR_DERECHA = 7;
const uint8_t PIN_PWM_DERECHA = 6;
const float POSICION_SENSOR_MM[NUM_SENSORS] PROGMEM = {
  -43.76f, -38.56f, -32.76f, -26.76f, -20.46f, -13.96f, -8.06f, -1.96f,
  4.04f, 9.84f, 15.44f, 20.84f, 26.64f, 32.04f, 37.34f, 42.64f,
};
const float SEMI_ANCHO_ARREGLO_MM = 43.76f;
#define CONTROL_PROFILE_ID "VELOCISTA_NANO_FUZZY_V1"
#define FIRMWARE_ARM_CAPABILITY_VERSION 1
ControlProfileFuzzy perfil;
uint16_t calcularConfigHash() {
  char pieza[32];
  char numBuf[16];
  uint16_t crc = 0xFFFF;
#define HASH_ACUM(...) do { snprintf(pieza, sizeof(pieza), __VA_ARGS__); crc = crc16((const uint8_t *)pieza, strlen(pieza), crc); } while (0)
#define HASH_ACUM_F(etiqueta, valor, prec) do { dtostrf((double)(valor), 0, (prec), numBuf); snprintf(pieza, sizeof(pieza), "|%s=%s", etiqueta, numBuf); crc = crc16((const uint8_t *)pieza, strlen(pieza), crc); } while (0)
  HASH_ACUM("%s", CONTROL_PROFILE_ID);
  HASH_ACUM_F("eP", perfil.errorP, 3);
  HASH_ACUM_F("dP", perfil.derivP, 3);
  HASH_ACUM_F("dScale", perfil.derivadaScale, 3);
  HASH_ACUM_F("dAlpha", perfil.derivadaFilterAlpha, 3);
  HASH_ACUM_F("oPeq", perfil.oPequena, 4);
  HASH_ACUM_F("oGra", perfil.oGrande, 4);
  HASH_ACUM_F("dz", perfil.deadzoneNorm, 3);
  HASH_ACUM_F("crucero", perfil.pwmCrucero, 3);
  HASH_ACUM_F("minCurva", perfil.pwmMinCurva, 3);
  HASH_ACUM_F("decay", perfil.decaimientoCurva, 2);
  HASH_ACUM_F("autMax", perfil.autoridadMaxima, 2);
  HASH_ACUM_F("autRev", perfil.autoridadReversa, 2);
  HASH_ACUM_F("thFuerte", perfil.umbralLineaFuerte, 2);
  HASH_ACUM_F("thMin", perfil.umbralLineaMin, 2);
  HASH_ACUM_F("slew", perfil.slewMaxPorSeg, 2);
  HASH_ACUM("|ns=%d", NUM_SENSORS);
#undef HASH_ACUM
#undef HASH_ACUM_F
  return crc;
}
float calcularErrorYConfianza(const float *lecturas, float &confianza) {
  float pesos = 0.0f, valores = 0.0f, maxValor = 0.0f;
  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    float v = constrain(lecturas[i], 0.0f, 1.0f);
    pesos += v * pgm_read_float(&POSICION_SENSOR_MM[i]);
    valores += v;
    if (v > maxValor) maxValor = v;
  }
  confianza = maxValor;
  if (valores <= 0.0f) return 0.0f;
  return (pesos / valores) / SEMI_ANCHO_ARREGLO_MM;
}
ConfianzaLinea clasificarConfianza(float confianza, const ControlProfileFuzzy &cfg) {
  if (confianza < cfg.umbralLineaMin) return ConfianzaLinea::PERDIDA;
  if (confianza < cfg.umbralLineaFuerte) return ConfianzaLinea::DEBIL;
  return ConfianzaLinea::FUERTE;
}
float avanzarSlew(float anterior, float objetivo, float dtSeconds, float maxPorSeg) {
  float delta = objetivo - anterior;
  float maxDelta = maxPorSeg * dtSeconds;
  if (delta > maxDelta) delta = maxDelta;
  else if (delta < -maxDelta) delta = -maxDelta;
  return anterior + delta;
}
const uint8_t FUZZY_NB = 0, FUZZY_NS = 1, FUZZY_ZE = 2, FUZZY_PS = 3, FUZZY_PB = 4;
void pertenenciaTriangularFuerte(float x, float p, float *pert) {
  float centros[5] = {-1.0f, -p, 0.0f, p, 1.0f};
  for (uint8_t i = 0; i < 5; i++) pert[i] = 0.0f;
  for (uint8_t i = 0; i < 5; i++) {
    float c = centros[i];
    if (x == c) { pert[i] = 1.0f; continue; }
    if (i > 0 && x > centros[i - 1] && x < c) {
      pert[i] = (x - centros[i - 1]) / (c - centros[i - 1]);
    } else if (i < 4 && x > c && x < centros[i + 1]) {
      pert[i] = (centros[i + 1] - x) / (centros[i + 1] - c);
    } else if (i == 0 && x <= c) {
      pert[i] = 1.0f;
    } else if (i == 4 && x >= c) {
      pert[i] = 1.0f;
    }
  }
}
const uint8_t TABLA_REGLAS[5][5] PROGMEM = {
    {FUZZY_NB, FUZZY_NB, FUZZY_NB, FUZZY_NS, FUZZY_ZE},
    {FUZZY_NB, FUZZY_NB, FUZZY_NS, FUZZY_ZE, FUZZY_PS},
    {FUZZY_NB, FUZZY_NS, FUZZY_ZE, FUZZY_PS, FUZZY_PB},
    {FUZZY_NS, FUZZY_ZE, FUZZY_PS, FUZZY_PB, FUZZY_PB},
    {FUZZY_ZE, FUZZY_PS, FUZZY_PB, FUZZY_PB, FUZZY_PB},
};
ComandoRuedas calcularNucleoControlFuzzy(const float *lecturas, float dtSeconds, EstadoNucleoFuzzy &estado, const ControlProfileFuzzy &cfg) {
  if (!(dtSeconds > 0.0f) || dtSeconds > 0.5f) dtSeconds = 0.004f;
  float confianza = 0.0f;
  float posNorm = calcularErrorYConfianza(lecturas, confianza);
  ConfianzaLinea nivel = clasificarConfianza(confianza, cfg);
  ComandoRuedas salida;
  if (nivel == ConfianzaLinea::PERDIDA) {
    estado.msSinLineaUsable += (uint32_t)(dtSeconds * 1000.0f);
    posNorm = estado.huboLineaAlgunaVez ? estado.ultimaPosNormalizada : 0.0f;
    if (estado.msSinLineaUsable >= cfg.timeoutLineaPerdidaMs) {
      salida.pwmIzquierda = avanzarSlew(estado.pwmIzqAnterior, 0.0f, dtSeconds, cfg.slewMaxPorSeg);
      salida.pwmDerecha = avanzarSlew(estado.pwmDerAnterior, 0.0f, dtSeconds, cfg.slewMaxPorSeg);
      salida.detenidoPorSeguridad = true;
      estado.pwmIzqAnterior = salida.pwmIzquierda;
      estado.pwmDerAnterior = salida.pwmDerecha;
      return salida;
    }
  } else {
    estado.msSinLineaUsable = 0;
    estado.ultimaPosNormalizada = posNorm;
    estado.huboLineaAlgunaVez = true;
  }
  float error = -posNorm;
  if (fabsf(error) < cfg.deadzoneNorm) error = 0.0f;
  float derivadaCruda = estado.primerTick ? 0.0f : (error - estado.errorAnterior) / dtSeconds;
  float derivadaFiltrada = cfg.derivadaFilterAlpha * derivadaCruda + (1.0f - cfg.derivadaFilterAlpha) * estado.derivadaFiltrada;
  float derivadaNorm = constrain(derivadaFiltrada / cfg.derivadaScale, -1.0f, 1.0f);
  float errorNorm = constrain(error, -1.0f, 1.0f);
  float pertError[5], pertDeriv[5];
  pertenenciaTriangularFuerte(errorNorm, cfg.errorP, pertError);
  pertenenciaTriangularFuerte(derivadaNorm, cfg.derivP, pertDeriv);
  float singletons[5] = {-cfg.oGrande, -cfg.oPequena, 0.0f, cfg.oPequena, cfg.oGrande};
  float sumaPesada = 0.0f, sumaFuerzas = 0.0f;
  for (uint8_t ie = 0; ie < 5; ie++) {
    if (pertError[ie] == 0.0f) continue;
    for (uint8_t id = 0; id < 5; id++) {
      if (pertDeriv[id] == 0.0f) continue;
      float fuerza = min(pertError[ie], pertDeriv[id]);
      if (fuerza == 0.0f) continue;
      uint8_t claseSalida = pgm_read_byte(&TABLA_REGLAS[ie][id]);
      sumaPesada += fuerza * singletons[claseSalida];
      sumaFuerzas += fuerza;
    }
  }
  float correccion = (sumaFuerzas > 0.0f) ? (sumaPesada / sumaFuerzas) : 0.0f;
  float factorConfianza = (nivel == ConfianzaLinea::FUERTE) ? 1.0f : 0.6f;
  float pwmCruceroEfectivo = factorConfianza *
      (cfg.pwmMinCurva + (cfg.pwmCrucero - cfg.pwmMinCurva) * expf(-cfg.decaimientoCurva * fabsf(error)));
  float vIzqObjetivo = pwmCruceroEfectivo + correccion;
  float vDerObjetivo = pwmCruceroEfectivo - correccion;
  float techoIzq = (vIzqObjetivo >= 0.0f) ? cfg.autoridadMaxima : cfg.autoridadReversa;
  float techoDer = (vDerObjetivo >= 0.0f) ? cfg.autoridadMaxima : cfg.autoridadReversa;
  vIzqObjetivo = constrain(vIzqObjetivo, -techoIzq, techoIzq);
  vDerObjetivo = constrain(vDerObjetivo, -techoDer, techoDer);
  salida.pwmIzquierda = avanzarSlew(estado.pwmIzqAnterior, vIzqObjetivo, dtSeconds, cfg.slewMaxPorSeg);
  salida.pwmDerecha = avanzarSlew(estado.pwmDerAnterior, vDerObjetivo, dtSeconds, cfg.slewMaxPorSeg);
  estado.errorAnterior = error;
  estado.derivadaFiltrada = derivadaFiltrada;
  estado.primerTick = false;
  estado.pwmIzqAnterior = salida.pwmIzquierda;
  estado.pwmDerAnterior = salida.pwmDerecha;
  return salida;
}
void reiniciarEstadoNucleo(EstadoNucleoFuzzy &estado) {
  estado = EstadoNucleoFuzzy();
}
void detenerMotores() {
  analogWrite(PIN_PWM_IZQUIERDA, 0);
  analogWrite(PIN_PWM_DERECHA, 0);
  digitalWrite(PIN_DIR_IZQUIERDA, LOW);
  digitalWrite(PIN_DIR_DERECHA, LOW);
}
void aplicarPwmFisico(float pwmIzq, float pwmDer) {
  const int pasos255 = 255;
  int magIzq = (int)(constrain(fabsf(pwmIzq), 0.0f, 1.0f) * pasos255);
  int magDer = (int)(constrain(fabsf(pwmDer), 0.0f, 1.0f) * pasos255);
  digitalWrite(PIN_DIR_IZQUIERDA, pwmIzq >= 0.0f ? HIGH : LOW);
  digitalWrite(PIN_DIR_DERECHA, pwmDer >= 0.0f ? HIGH : LOW);
  analogWrite(PIN_PWM_IZQUIERDA, magIzq);
  analogWrite(PIN_PWM_DERECHA, magDer);
}
int16_t calMinOn[NUM_SENSORS];
int16_t calMaxOn[NUM_SENSORS];
bool calibracionValida = false;
void seleccionarCanalMux(uint8_t canal) {
  digitalWrite(PIN_MUX_S0, bitRead(canal, 0));
  digitalWrite(PIN_MUX_S1, bitRead(canal, 1));
  digitalWrite(PIN_MUX_S2, bitRead(canal, 2));
  digitalWrite(PIN_MUX_S3, bitRead(canal, 3));
  delayMicroseconds(MUX_ASENTAMIENTO_US);
}
void leerSensoresCrudos(int16_t *destino) {
  for (uint8_t canal = 0; canal < NUM_SENSORS; canal++) {
    seleccionarCanalMux(canal);
    destino[canal] = (int16_t)analogRead(PIN_MUX_OM);
  }
}
void leerSensoresReales(float *destino) {
  int16_t crudos[NUM_SENSORS];
  leerSensoresCrudos(crudos);
  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    if (!calibracionValida || calMaxOn[i] <= calMinOn[i]) { destino[i] = 0.0f; continue; }
    float v = (float)(crudos[i] - calMinOn[i]) / (float)(calMaxOn[i] - calMinOn[i]);
    destino[i] = constrain(v, 0.0f, 1.0f);
  }
}
void ejecutarCalibracion() {
  for (uint8_t i = 0; i < NUM_SENSORS; i++) { calMinOn[i] = 1023; calMaxOn[i] = 0; }
  Serial.println(F("Calibrando (~5s) -- mueve la regleta sobre linea y fondo..."));
  unsigned long inicio = millis();
  while (millis() - inicio < 5000) {
    int16_t crudos[NUM_SENSORS];
    leerSensoresCrudos(crudos);
    for (uint8_t i = 0; i < NUM_SENSORS; i++) {
      if (crudos[i] < calMinOn[i]) calMinOn[i] = crudos[i];
      if (crudos[i] > calMaxOn[i]) calMaxOn[i] = crudos[i];
    }
  }
  calibracionValida = true;
  Serial.println(F("Calibracion completa."));
}
bool fisicoActivo = false;
unsigned long ultimoCicloFisicoUs = 0;
bool primerCicloFisico = true;
bool motoresFisicosArmados = false;
#define HIL_ARM_CONFIRMATION_CODE 0x41524D31UL
const uint32_t HIL_TIMEOUT_MS = 500;
const uint8_t NUM_PWM_HIL = 2;
const uint8_t PROTOCOL_VERSION = 1;
uint8_t serialFrame[MAX_RAW_FRAME];
size_t serialFrameLength = 0;
#define MAX_CANDIDATO_COMANDO 16
uint8_t bufferCandidatoBytes[MAX_CANDIDATO_COMANDO];
size_t bufferCandidatoLength = 0;
bool hilHandshake = false, hilConfigured = false, hilRunning = false;
unsigned long ultimoFrameHilMs = 0;
float sensoresHil[NUM_SENSORS] = {0};
float configuredDtSeconds = 0.004f;
EstadoNucleoFuzzy g_estadoNucleoCompartido;
EstadoNucleoFuzzy &estadoFisico = g_estadoNucleoCompartido;
EstadoNucleoFuzzy &estadoHil = g_estadoNucleoCompartido;
uint16_t crc16(const uint8_t *bytes, size_t length, uint16_t crcInicial) {
  uint16_t crc = crcInicial;
  for (size_t i = 0; i < length; ++i) {
    crc ^= (uint16_t)bytes[i] << 8;
    for (uint8_t bit = 0; bit < 8; ++bit) crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
  }
  return crc;
}
size_t cobsEncode(const uint8_t *input, size_t length, uint8_t *output, size_t capacity) {
  if (capacity == 0) return 0;
  size_t read = 0, write = 1, codeIndex = 0; uint8_t code = 1;
  while (read < length) {
    if (input[read] == 0) { if (codeIndex >= capacity) return 0; output[codeIndex] = code; code = 1; codeIndex = write++; if (write > capacity) return 0; ++read; }
    else { if (write >= capacity) return 0; output[write++] = input[read++]; if (++code == 0xFF) { output[codeIndex] = code; code = 1; codeIndex = write++; if (write > capacity) return 0; } }
  }
  if (codeIndex >= capacity) return 0; output[codeIndex] = code;
  return write;
}
bool cobsDecode(const uint8_t *input, size_t length, uint8_t *output, size_t &outLength) {
  size_t read = 0, write = 0; outLength = 0;
  while (read < length) {
    uint8_t code = input[read++]; if (code == 0) return false;
    for (uint8_t i = 1; i < code; ++i) { if (read >= length || write >= MAX_RAW_FRAME) return false; output[write++] = input[read++]; }
    if (code < 0xFF && read < length) { if (write >= MAX_RAW_FRAME) return false; output[write++] = 0; }
  }
  outLength = write; return true;
}
void sendFrame(uint8_t type, const Writer &payload) {
  if (!payload.ok || payload.length > 0xFFFF) return;
  g_frameBuf[0] = PROTOCOL_VERSION; g_frameBuf[1] = type;
  g_frameBuf[2] = payload.length & 0xFF; g_frameBuf[3] = payload.length >> 8;
  size_t n = FRAME_HEADER_SIZE + payload.length;
  uint16_t crc = crc16(g_frameBuf, n); g_frameBuf[n++] = crc & 0xFF; g_frameBuf[n++] = crc >> 8;
  size_t enc = cobsEncode(g_frameBuf, n, g_frameEncoded, sizeof(g_frameEncoded));
  if (enc) { Serial.write(g_frameEncoded, enc); Serial.write((uint8_t)0x00); }
}
void sendError(const char *code, const char *message) { Writer p(g_frameBuf + FRAME_HEADER_SIZE); p.str(code); p.str(message); sendFrame(ERROR_FRAME, p); }
void sendConfigAck(bool ok, const char *message) { Writer p(g_frameBuf + FRAME_HEADER_SIZE); p.u8(ok ? 1 : 0); p.str(message); sendFrame(CONFIG_ACK, p); }
void sendArmAck(bool ok, bool armado, const char *message) {
  Writer p(g_frameBuf + FRAME_HEADER_SIZE); p.u8(ok ? 1 : 0); p.u8(armado ? 1 : 0); p.str(message); sendFrame(ARM_ACK, p);
}
void sendCapabilities() {
  char *plataforma = (char *)g_frameEncoded;
  snprintf(plataforma, sizeof(g_frameEncoded), "Arduino Nano VELOCISTA|perfil=%s|hash=%04X|armCap=%d", CONTROL_PROFILE_ID, calcularConfigHash(), FIRMWARE_ARM_CAPABILITY_VERSION);
  Writer p(g_frameBuf + FRAME_HEADER_SIZE); p.u8(PROTOCOL_VERSION); p.str(plataforma); p.u8(NUM_SENSORS); p.u8(NUM_PWM_HIL); p.f32(-1.0f); p.f32(1.0f);
  sendFrame(CAPABILITIES, p);
}
void processMessage(uint8_t type, const uint8_t *payload, size_t length) {
  Reader r(payload, length);
  if (type == HELLO) {
    uint8_t requested; if (!r.u8(requested) || !r.end()) { sendError("INVALID_MESSAGE", "HELLO payload invalid"); return; }
    if (requested != PROTOCOL_VERSION) { sendError("UNSUPPORTED_VERSION", "Only protocol version 1 is supported"); return; }
    detenerMotores(); motoresFisicosArmados = false;
    hilHandshake = true; hilConfigured = false; hilRunning = false; reiniciarEstadoNucleo(estadoHil); sendCapabilities(); return;
  }
  if (!hilHandshake) { sendError("HANDSHAKE_REQUIRED", "Send HELLO before this message"); return; }
  if (type == CONFIG) {
    float dt, scale; uint8_t n;
    if (!r.f32(dt) || !r.u8(n) || !r.f32(scale) || !r.end() || dt <= 0 || scale <= 0) { sendConfigAck(false, "Invalid CONFIG"); return; }
    if (n != NUM_SENSORS) { sendConfigAck(false, "This firmware requires 16 sensors"); return; }
    configuredDtSeconds = dt;
    hilConfigured = true; hilRunning = false; reiniciarEstadoNucleo(estadoHil); ultimoFrameHilMs = millis(); sendConfigAck(true, ""); return;
  }
  if (type == ARM_MOTORS) {
    uint8_t armarByte; uint32_t codigo;
    if (!r.u8(armarByte) || !r.u32(codigo) || !r.end()) { sendError("INVALID_MESSAGE", "ARM_MOTORS payload invalid"); return; }
    bool armar = armarByte != 0;
    if (!armar) {
      motoresFisicosArmados = false;
      detenerMotores();
      sendArmAck(true, false, "");
      return;
    }
    if (fisicoActivo) {
      sendArmAck(false, false, "Modo fisico standalone activo -- DETENER primero.");
      return;
    }
    if (codigo != HIL_ARM_CONFIRMATION_CODE) {
      motoresFisicosArmados = false;
      sendArmAck(false, false, "Codigo de confirmacion invalido -- armado rechazado.");
      return;
    }
    motoresFisicosArmados = true;
    sendArmAck(true, true, "");
    return;
  }
  if (type == START) {
    if (!r.end()) { sendError("INVALID_MESSAGE", "START must have empty payload"); return; }
    if (!hilConfigured) { sendError("CONFIG_REQUIRED", "Configure before START"); return; }
    fisicoActivo = false;
    detenerMotores(); hilRunning = true; ultimoFrameHilMs = millis(); reiniciarEstadoNucleo(estadoHil); return;
  }
  if (type == STOP || type == RESET) {
    if (!r.end()) { sendError("INVALID_MESSAGE", "Control message must have empty payload"); return; }
    hilRunning = false; motoresFisicosArmados = false; detenerMotores(); reiniciarEstadoNucleo(estadoHil); if (type == RESET) hilConfigured = false; return;
  }
  if (type == SENSOR_FRAME) {
    uint32_t tick; float dt; uint8_t count;
    if (!r.u32(tick) || !r.f32(dt) || !r.u8(count) || count != NUM_SENSORS || dt <= 0) { sendError("INVALID_SENSOR_FRAME", "Expected 16 finite readings"); return; }
    for (uint8_t i = 0; i < NUM_SENSORS; ++i) if (!r.f32(sensoresHil[i])) { sendError("INVALID_SENSOR_FRAME", "Truncated readings"); return; }
    if (!r.end()) { sendError("INVALID_SENSOR_FRAME", "Unexpected payload bytes"); return; }
    if (!hilRunning) { sendError("NOT_RUNNING", "START required before SENSOR_FRAME"); return; }
    ultimoFrameHilMs = millis();
    unsigned long t0 = micros();
    ComandoRuedas cmd = calcularNucleoControlFuzzy(sensoresHil, dt, estadoHil, perfil);
    uint32_t tAlgoritmo = micros() - t0;
    if (motoresFisicosArmados) aplicarPwmFisico(cmd.pwmIzquierda, cmd.pwmDerecha);
    else detenerMotores();
    Writer out(g_frameBuf + FRAME_HEADER_SIZE);
    out.u32(tick); out.f32(cmd.pwmIzquierda); out.f32(cmd.pwmDerecha); out.u8(1); out.u32(tAlgoritmo);
    out.u32(0); out.u32(0);
    sendFrame(ACTUATOR_FRAME, out); return;
  }
  sendError("UNEXPECTED_MESSAGE", "Message type not accepted from LVRV");
}
void processEncodedFrame(const uint8_t *encoded, size_t length) {
  size_t rawLength;
  if (!cobsDecode(encoded, length, g_frameBuf, rawLength) || rawLength < 6) { sendError("MALFORMED_FRAME", "Invalid COBS frame"); return; }
  uint16_t received = (uint16_t)g_frameBuf[rawLength - 2] | ((uint16_t)g_frameBuf[rawLength - 1] << 8);
  if (crc16(g_frameBuf, rawLength - 2) != received) { sendError("CRC_MISMATCH", "CRC-16 validation failed"); return; }
  if (g_frameBuf[0] != PROTOCOL_VERSION) { sendError("UNSUPPORTED_VERSION", "Frame version is not supported"); return; }
  uint16_t declared = (uint16_t)g_frameBuf[2] | ((uint16_t)g_frameBuf[3] << 8);
  if (declared != rawLength - 6) { sendError("MALFORMED_FRAME", "LEN does not match payload"); return; }
  processMessage(g_frameBuf[1], g_frameBuf + FRAME_HEADER_SIZE, declared);
}
bool esCaracterComandoValido(uint8_t b) { return (b >= 'A' && b <= 'Z') || b == '_'; }
void reinyectarCandidatoComoBinario() {
  for (size_t i = 0; i < bufferCandidatoLength; i++) {
    if (serialFrameLength < sizeof(serialFrame)) {
      serialFrame[serialFrameLength++] = bufferCandidatoBytes[i];
    } else {
      serialFrameLength = 0;
      sendError("MALFORMED_FRAME", "Frame exceeds buffer");
    }
  }
  bufferCandidatoLength = 0;
}
void procesarEntradaSerial() {
  while (Serial.available()) {
    int incoming = Serial.read();
    if (incoming < 0) break;
    uint8_t b = (uint8_t)incoming;
    if (bufferCandidatoLength > 0) {
      if (b == '\n' || b == '\r') {
        bufferCandidatoBytes[bufferCandidatoLength] = 0;
        procesarComando((const char *)(bufferCandidatoBytes + 1));
        bufferCandidatoLength = 0;
        continue;
      }
      if (esCaracterComandoValido(b) && bufferCandidatoLength < MAX_CANDIDATO_COMANDO - 1) {
        bufferCandidatoBytes[bufferCandidatoLength++] = b;
        continue;
      }
      reinyectarCandidatoComoBinario();
    }
    if (b == 0x00) {
      if (serialFrameLength) processEncodedFrame(serialFrame, serialFrameLength);
      serialFrameLength = 0;
      continue;
    }
    if (b == '!' && serialFrameLength == 0) {
      bufferCandidatoBytes[0] = b;
      bufferCandidatoLength = 1;
      continue;
    }
    if (serialFrameLength < sizeof(serialFrame)) {
      serialFrame[serialFrameLength++] = b;
    } else {
      serialFrameLength = 0;
      sendError("MALFORMED_FRAME", "Frame exceeds buffer");
    }
  }
}
void imprimirAyuda() {
  Serial.println(F("=== Velocista (Nano) Fuzzy — demo HIL con motores fisicos — comandos ==="));
  Serial.println(F("Todo comando debe empezar con '!':"));
  Serial.println(F("!AYUDA           - este mensaje"));
  Serial.println(F("!ESTADO          - perfil activo, hash, modo actual, calibracion, armado HIL, RAM"));
  Serial.println(F("!MEMORIA         - RAM libre ahora + minima historica (canario de pila)"));
  Serial.println(F("!CALIBRAR        - calibracion guiada (~5s) de los 16 canales del mux"));
  Serial.println(F("!DUMP            - 16 lecturas calibradas del mux (canal 0..15)"));
  Serial.println(F("!MEDIR_CICLO     - tiempo real de un calculo del nucleo, sin motores"));
  Serial.println(F("!ACTIVAR_FISICO  - activa el modo fisico standalone (requiere CALIBRAR previo)"));
  Serial.println(F("!DETENER         - para motores y desactiva el modo fisico"));
  Serial.println(F("NOTA: el armado/desarmado de motores fisicos en modo HIL (ARM_MOTORS/ARM_ACK)"));
  Serial.println(F("solo se controla por el protocolo binario HIL, desde la app -- no hay comando Serial para armar."));
}
void imprimirEstado() {
  Serial.print(F("Perfil: ")); Serial.print(CONTROL_PROFILE_ID);
  Serial.print(F(" hash=")); Serial.println(calcularConfigHash(), HEX);
  Serial.print(F("Calibracion valida: ")); Serial.println(calibracionValida ? "SI" : "NO");
  Serial.print(F("Modo fisico activo: ")); Serial.println(fisicoActivo ? "SI" : "NO");
  Serial.print(F("Modo HIL activo: ")); Serial.println(hilRunning ? "SI" : "NO");
  Serial.print(F("Motores fisicos ARMADOS (HIL): ")); Serial.println(motoresFisicosArmados ? "SI" : "NO");
  Serial.print(F("RAM libre ahora (bytes): ")); Serial.println(medirRamLibreActual());
  Serial.print(F("RAM libre MINIMA historica (bytes, canario de pila): ")); Serial.println(medirRamLibreMinimaHistorica());
}
uint8_t *g_canarioInicio = nullptr;
const uint8_t CANARIO_PATRON = 0xC5;
void inicializarCanarioPila() {
  extern unsigned int __heap_start;
  extern void *__brkval;
  uint8_t *inicio = __brkval ? (uint8_t *)__brkval : (uint8_t *)&__heap_start;
  uint8_t marcaPila;
  uint8_t *finConMargen = (uint8_t *)&marcaPila - 32;
  g_canarioInicio = inicio;
  for (uint8_t *p = inicio; p < finConMargen; p++) *p = CANARIO_PATRON;
}
int medirRamLibreActual() {
  extern unsigned int __heap_start;
  extern void *__brkval;
  uint8_t marcaPila;
  return (int)&marcaPila - (__brkval ? (int)__brkval : (int)&__heap_start);
}
uint16_t medirRamLibreMinimaHistorica() {
  if (!g_canarioInicio) return 0;
  uint8_t *p = g_canarioInicio;
  uint16_t n = 0;
  while (*p == CANARIO_PATRON) { p++; n++; }
  return n;
}
void ejecutarDump() {
  if (!calibracionValida) Serial.println(F("AVISO: sin CALIBRAR previo -- valores no representativos."));
  float lecturas[NUM_SENSORS];
  leerSensoresReales(lecturas);
  Serial.print(F("DIAG"));
  for (uint8_t i = 0; i < NUM_SENSORS; i++) { Serial.print(','); Serial.print(lecturas[i], 4); }
  Serial.println();
}
void ejecutarMedirCiclo() {
  const int N = 200;
  float lecturas[NUM_SENSORS];
  EstadoNucleoFuzzy estadoTmp;
  unsigned long minUs = 0xFFFFFFFF, maxUs = 0, sumaUs = 0;
  for (int i = 0; i < N; i++) {
    unsigned long t0 = micros();
    leerSensoresReales(lecturas);
    ComandoRuedas cmd = calcularNucleoControlFuzzy(lecturas, 0.004f, estadoTmp, perfil);
    (void)cmd;
    unsigned long dt = micros() - t0;
    if (dt < minUs) minUs = dt;
    if (dt > maxUs) maxUs = dt;
    sumaUs += dt;
  }
  Serial.print(F("MEDIR_CICLO,n=")); Serial.print(N);
  Serial.print(F(",min_us=")); Serial.print(minUs);
  Serial.print(F(",max_us=")); Serial.print(maxUs);
  Serial.print(F(",media_us=")); Serial.println((float)sumaUs / N, 1);
}
void procesarComando(const char *cmd) {
  if (cmd[0] == '\0') return;
  if (strcmp(cmd, "AYUDA") == 0) imprimirAyuda();
  else if (strcmp(cmd, "ESTADO") == 0) imprimirEstado();
  else if (strcmp(cmd, "MEMORIA") == 0) {
    Serial.print(F("RAM libre ahora (bytes): ")); Serial.println(medirRamLibreActual());
    Serial.print(F("RAM libre MINIMA historica (bytes, canario de pila): ")); Serial.println(medirRamLibreMinimaHistorica());
  }
  else if (strcmp(cmd, "CALIBRAR") == 0) ejecutarCalibracion();
  else if (strcmp(cmd, "DUMP") == 0) ejecutarDump();
  else if (strcmp(cmd, "MEDIR_CICLO") == 0) ejecutarMedirCiclo();
  else if (strcmp(cmd, "ACTIVAR_FISICO") == 0) {
    if (hilRunning) { Serial.println(F("RECHAZADO: HIL esta activo — DETENER o esperar STOP primero.")); return; }
    if (motoresFisicosArmados) { Serial.println(F("RECHAZADO: motores armados en modo HIL — DESARMAR desde la app primero.")); return; }
    if (!calibracionValida) { Serial.println(F("RECHAZADO: ejecuta CALIBRAR primero.")); return; }
    fisicoActivo = true; primerCicloFisico = true; reiniciarEstadoNucleo(estadoFisico);
    Serial.println(F("Modo fisico ACTIVADO."));
  } else if (strcmp(cmd, "DETENER") == 0) {
    fisicoActivo = false; hilRunning = false; motoresFisicosArmados = false; detenerMotores();
    Serial.println(F("Motores detenidos, modos desactivados."));
  } else {
    Serial.println(F("Comando no reconocido. Escribe !AYUDA."));
  }
}
void setup() {
  inicializarCanarioPila();
  Serial.begin(115200);
  pinMode(PIN_DIR_IZQUIERDA, OUTPUT); pinMode(PIN_DIR_DERECHA, OUTPUT);
  pinMode(PIN_PWM_IZQUIERDA, OUTPUT); pinMode(PIN_PWM_DERECHA, OUTPUT);
  pinMode(PIN_MUX_S0, OUTPUT); pinMode(PIN_MUX_S1, OUTPUT); pinMode(PIN_MUX_S2, OUTPUT); pinMode(PIN_MUX_S3, OUTPUT);
  pinMode(PIN_MUX_OM, INPUT);
  detenerMotores();
  fisicoActivo = false;
  motoresFisicosArmados = false;
}
void loop() {
  procesarEntradaSerial();
  if (hilRunning && millis() - ultimoFrameHilMs > HIL_TIMEOUT_MS) {
    hilRunning = false; motoresFisicosArmados = false; detenerMotores(); reiniciarEstadoNucleo(estadoHil);
    sendError("TIMEOUT", "No SENSOR_FRAME received within 500 ms");
  }
  if (fisicoActivo && !hilRunning) {
    unsigned long ahoraUs = micros();
    float dtSeconds = primerCicloFisico ? configuredDtSeconds : (float)(ahoraUs - ultimoCicloFisicoUs) / 1000000.0f;
    ultimoCicloFisicoUs = ahoraUs;
    primerCicloFisico = false;
    float lecturas[NUM_SENSORS];
    leerSensoresReales(lecturas);
    ComandoRuedas cmd = calcularNucleoControlFuzzy(lecturas, dtSeconds, estadoFisico, perfil);
    aplicarPwmFisico(cmd.pwmIzquierda, cmd.pwmDerecha);
  }
}
