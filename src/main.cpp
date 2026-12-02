#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>  // Dependencia usada pela Adafruit BusIO
#include <DHT.h>
#include <Adafruit_BMP085.h>
#include <hd44780.h>
#include <hd44780ioClass/hd44780_I2Cexp.h>
#include <ESP32Encoder.h>
#include <esp_timer.h>
#include <math.h>
#include <memory>
#include <new>


constexpr uint8_t PIN_LCD_SDA = 21, PIN_LCD_SCL = 22;
constexpr uint8_t PIN_BMP_SDA = 25, PIN_BMP_SCL = 26;
constexpr uint8_t PIN_DHT = 4, PIN_CHUVA = 27;
constexpr uint8_t PIN_CLK = 18, PIN_DT = 19, PIN_SW = 23;
constexpr uint8_t PIN_MAGNETICO = 33;
constexpr uint8_t NIVEL_CHUVA = LOW;
constexpr double RAIO_MEDICAO_M = 0.165;
constexpr int64_t FILTRO_REPIQUE_US = 20000;        
constexpr int64_t TEMPO_SEM_PULSO_US = 15000000;   
constexpr bool INVERTER_ENCODER = false;
constexpr int TICKS_POR_VOLTA_ENCODER = 30;
constexpr int CONTAGENS_POR_TICK = 2;
constexpr int CONTAGENS_POR_VOLTA_BIRUTA =
    TICKS_POR_VOLTA_ENCODER * CONTAGENS_POR_TICK * 2 / 3;
constexpr uint8_t TOTAL_PAGINAS = 3;
constexpr uint32_t TEMPO_PAGINA_MS = 5000;
constexpr uint32_t INTERVALO_LCD_MS = 2000;

DHT dht(PIN_DHT, DHT11);
Adafruit_BMP085 bmp;
std::unique_ptr<hd44780_I2Cexp> lcd;
ESP32Encoder encoder;

bool lcdOk = false, bmpOk = false, dhtOk = false;
float umidade = NAN, tempBmp = NAN, pressao = NAN;

// Desenhos do LCD
uint8_t iconeNuvem[8] = {
  0b00000, 0b01100, 0b10010, 0b10001,
  0b10001, 0b01110, 0b00000, 0b00000
};
uint8_t iconeChuva[8] = {
  0b00000, 0b01100, 0b10010, 0b10001,
  0b01110, 0b00100, 0b01010, 0b10001
};
uint8_t iconeVento[8] = {
  0b00000, 0b11100, 0b00010, 0b11100,
  0b00000, 0b11110, 0b00001, 0b11110
};
uint8_t iconeTermometro[8] = {
  0b00100, 0b01010, 0b01010, 0b01010,
  0b01110, 0b11111, 0b11111, 0b01110
};

// Filtro
struct EntradaDigital {
  uint8_t pino;
  uint32_t filtroMs;
  int bruta = HIGH, estavel = HIGH;
  uint32_t ultimaMudanca = 0;

  EntradaDigital(uint8_t gpio, uint32_t filtro) : pino(gpio), filtroMs(filtro) {}

  void iniciar() {
    pinMode(pino, INPUT_PULLUP);
    bruta = estavel = digitalRead(pino);
    ultimaMudanca = millis();
  }

  bool mudou(uint32_t agora) {
    const int leitura = digitalRead(pino);
    if (leitura != bruta) {
      bruta = leitura;
      ultimaMudanca = agora;
    }
    if (bruta == estavel || agora - ultimaMudanca < filtroMs) return false;
    estavel = bruta;
    return true;
  }
};

EntradaDigital chuva(PIN_CHUVA, 50);
EntradaDigital botaoNorte(PIN_SW, 30);
uint32_t tDht = 0, tBmp = 0, tAtualizacao = 0, tSerial = 0;
uint8_t pagina = 0;
uint32_t inicioPagina = 0;
uint32_t fimTentativaLcd = 0;
String linhasExibidas[4];

portMUX_TYPE travaRotor = portMUX_INITIALIZER_UNLOCKED;
volatile int64_t ultimoPulsoUs = -1;
volatile int64_t periodoVoltaUs = 0;

void IRAM_ATTR registrarPulsoRotor() {
  const int64_t agora = esp_timer_get_time();
  portENTER_CRITICAL_ISR(&travaRotor);
  const int64_t anterior = ultimoPulsoUs;
  const int64_t intervalo = agora - anterior;
  if (anterior < 0 || intervalo >= FILTRO_REPIQUE_US) {
    ultimoPulsoUs = agora;
    // Ao ligar ou reiniciar o movimento, o primeiro pulso apenas marca o inicio.
    periodoVoltaUs = (anterior >= 0 && intervalo < TEMPO_SEM_PULSO_US) ? intervalo : 0;
  }
  portEXIT_CRITICAL_ISR(&travaRotor);
}

struct LeituraRotor {
  double periodoS;
  double velocidadeKmh;
};

LeituraRotor lerRotor() {
  portENTER_CRITICAL(&travaRotor);
  const int64_t ultimo = ultimoPulsoUs;
  const int64_t periodo = periodoVoltaUs;
  const int64_t agora = esp_timer_get_time();
  portEXIT_CRITICAL(&travaRotor);

  const int64_t inicioEspera = (ultimo < 0) ? 0 : ultimo;
  if (agora - inicioEspera >= TEMPO_SEM_PULSO_US) return {NAN, 0.0};
  if (periodo == 0) return {NAN, NAN};

  const double periodoS = periodo / 1000000.0;
  const double distanciaPorVoltaM = 2.0 * PI * RAIO_MEDICAO_M;
  return {periodoS, distanciaPorVoltaM / periodoS * 3.6};
}

// Escreve exatamente 20 caracteres, apagando sobras sem piscar com lcd.clear().
void linha(uint8_t numero, const String &texto) {
  if (linhasExibidas[numero] == texto) return;
  linhasExibidas[numero] = texto;
  lcd->setCursor(0, numero);
  for (uint8_t i = 0; i < 20; i++) {
    lcd->write(i < texto.length() ? texto[i] : ' ');
  }
}

void titulo(uint8_t icone, const String &texto) {
  linha(0, "    " + texto);
  lcd->setCursor(1, 0);
  lcd->write(icone);
}

int64_t contagemVento() {
  const int64_t valor = encoder.getCount();
  return INVERTER_ENCODER ? -valor : valor;
}

float anguloVento(int64_t contagem) {
  int64_t resto = contagem % CONTAGENS_POR_VOLTA_BIRUTA;
  if (resto < 0) resto += CONTAGENS_POR_VOLTA_BIRUTA;
  return resto * 360.0f / CONTAGENS_POR_VOLTA_BIRUTA;
}

const char *direcao(float angulo) {
  const char *nomes[] = {"N", "NE", "L", "SE", "S", "SO", "O", "NO"};
  return nomes[static_cast<int>((angulo + 22.5f) / 45.0f) % 8];
}

bool iniciarBmp() {
  if (!Wire1.begin(PIN_BMP_SDA, PIN_BMP_SCL, 100000)) return false;
  Wire1.setTimeOut(50);
  return bmp.begin(BMP085_ULTRAHIGHRES, &Wire1);
}

// Neste par de pinos ha apenas o LCD. O endereco depende de A0/A1/A2 do
// adaptador PCF8574 (0x20 a 0x27) ou PCF8574A (0x38 a 0x3F).
bool iniciarLcd() {
  if (!Wire.begin(PIN_LCD_SDA, PIN_LCD_SCL, 100000)) {
    Serial.println("LCD: falha ao iniciar I2C nos GPIO21/22.");
    return false;
  }
  Wire.setTimeOut(50);
  if (!digitalRead(PIN_LCD_SDA) || !digitalRead(PIN_LCD_SCL)) {
    Serial.println("LCD: SDA ou SCL em nivel baixo com barramento parado.");
    return false;
  }

  uint8_t encontrado = 0;
  for (uint8_t base : {0x20, 0x38}) {
    for (uint8_t endereco = base; endereco < base + 8; ++endereco) {
      Wire.beginTransmission(endereco);
      if (Wire.endTransmission() != 0) continue;
      if (encontrado) {
        Serial.println("LCD: varios enderecos responderam no barramento do display.");
        return false;
      }
      encontrado = endereco;
    }
  }
  if (!encontrado) {
    Serial.println("LCD: nenhum adaptador PCF8574 respondeu.");
    return false;
  }

  lcd.reset(new (std::nothrow) hd44780_I2Cexp(encontrado));
  if (!lcd) {
    Serial.println("LCD: memoria insuficiente.");
    return false;
  }
  const int resultado = lcd->begin(20, 4);
  Serial.printf("LCD em 0x%02X: codigo %d (0 = OK).\n", encontrado, resultado);
  if (resultado != 0) {
    lcd.reset();
    return false;
  }
  lcd->backlight();
  lcd->createChar(0, iconeNuvem);
  lcd->createChar(1, iconeChuva);
  lcd->createChar(2, iconeVento);
  lcd->createChar(3, iconeTermometro);
  for (String &texto : linhasExibidas) texto = "";
  lcd->clear();
  return true;
}

void tentarIniciarLcd() {
  lcdOk = iniciarLcd();
  fimTentativaLcd = millis();
  if (lcdOk) inicioPagina = fimTentativaLcd;
}

void atualizarSensores(uint32_t agora) {
  if (agora - tDht >= 2000) {
    tDht = agora;
    umidade = dht.readHumidity();
    dhtOk = !isnan(umidade);
  }
  if (agora - tBmp >= (bmpOk ? 1000U : 5000U)) {
    tBmp = agora;
    if (!bmpOk) bmpOk = iniciarBmp();
    if (bmpOk) {
      tempBmp = bmp.readTemperature();
      const int32_t pa = bmp.readPressure();
      pressao = pa / 100.0f;
      // Verificacao de plausibilidade; nao representa calibracao.
      bmpOk = isfinite(tempBmp) && tempBmp >= -40 && tempBmp <= 85 &&
              pa >= 30000 && pa <= 110000;
    }
  }
}

void mostrarPagina() {
  if (!lcdOk) return;
  switch (pagina) {
    case 0: {
      const bool molhado = chuva.estavel == NIVEL_CHUVA;
      titulo(molhado ? 1 : 0, "CHUVA");
      linha(1, "");
      linha(2, " Esta chovendo?");
      linha(3, molhado ? "        SIM" : "        NAO");
      break;
    }
    case 1: {
      const float angulo = anguloVento(contagemVento());
      const LeituraRotor rotor = lerRotor();
      titulo(2, "VENTO");
      linha(1, isfinite(rotor.velocidadeKmh)
                    ? " Vel.: " + String(rotor.velocidadeKmh, 1) + " km/h"
                    : " Vel.: -- km/h");
      linha(2, String(" Direcao: ") + direcao(angulo));
      linha(3, " Angulo: " + String(angulo, 0) + " graus");
      break;
    }
    case 2:
      titulo(3, "TEMPO AGORA");
      linha(1, bmpOk && isfinite(tempBmp)
                    ? " Temp.: " + String(tempBmp, 1) + " C"
                    : " Temp.: -- C");
      linha(2, dhtOk ? " Umidade: " + String(umidade, 0) + " %"
                     : " Umidade: -- %");
      linha(3, bmpOk && isfinite(pressao)
                    ? " Pressao: " + String(pressao, 0) + " hPa"
                    : " Pressao: -- hPa");
      break;
  }
}

void setup() {
  Serial.begin(115200);
  chuva.iniciar();
  pinMode(PIN_MAGNETICO, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PIN_MAGNETICO), registrarPulsoRotor, RISING);
  botaoNorte.iniciar();

  ESP32Encoder::useInternalWeakPullResistors = puType::up;
  encoder.attachFullQuad(PIN_CLK, PIN_DT);
  encoder.setFilter(1023);
  encoder.clearCount();

  dht.begin();
  bmpOk = iniciarBmp();
  Serial.printf("BMP180: %s\n", bmpOk ? "OK" : "FALHA");
  tentarIniciarLcd();
  Serial.println("Chuva, vento e tempo: tres telas automaticas a cada 5 s.");
  Serial.println("Temperatura do BMP180. Umidade do DHT11. SW do encoder: zerar Norte.");
  tDht = tBmp = millis();
  mostrarPagina();
}

void loop() {
  if (!lcdOk && millis() - fimTentativaLcd >= INTERVALO_LCD_MS) {
    tentarIniciarLcd();
  }
  const uint32_t agora = millis();
  chuva.mudou(agora);
  if (botaoNorte.mudou(agora) && botaoNorte.estavel == LOW) {
    encoder.clearCount();
    Serial.println("Vento: posicao atual definida como Norte (0 graus).");
  }
  const bool avancar = lcdOk && agora - inicioPagina >= TEMPO_PAGINA_MS;
  if (avancar) {
    inicioPagina = agora;
    pagina = (pagina + 1) % TOTAL_PAGINAS;
  }
  atualizarSensores(agora);
  if (avancar || agora - tAtualizacao >= 250) {
    tAtualizacao = agora;
    mostrarPagina();
  }
  if (agora - tSerial >= 2000) {
    tSerial = agora;
    const int64_t contagem = contagemVento();
    Serial.printf("Tela %u | DHT: %s | BMP: %s | Chuva: %s | Vento: %.1f graus | Contagens: %lld",
                  pagina + 1, dhtOk ? "OK" : "FALHA", bmpOk ? "OK" : "FALHA",
                  chuva.estavel == NIVEL_CHUVA ? "SIM" : "NAO",
                  anguloVento(contagem), (long long)contagem);
    const LeituraRotor rotor = lerRotor();
    if (isfinite(rotor.periodoS)) {
      Serial.printf(" | Rotor: %.2f km/h | Periodo: %.3f s\n", rotor.velocidadeKmh, rotor.periodoS);
    } else {
      Serial.println(isfinite(rotor.velocidadeKmh) ? " | Rotor: 0.00 km/h (sem pulsos)" : " | Rotor: aguardando uma volta");
    }
  }
}
