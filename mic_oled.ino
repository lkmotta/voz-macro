#include <Arduino.h>
#include <driver/i2s.h>
#include <SPIFFS.h>
#include <BleKeyboard.h>
#include <math.h>
#include <stdlib.h>
#include <esp_bt.h>
#include "config.h"
#include "pds.h"
#include "tela.h"

const char* NOME[NCMD] = {"Explorador de Arquivos", "Gerenciador de Tarefas", "Captura de tela", "Bloquear"};
const char* NOME_OLED[NCMD] = {"Expl. Arquivos", "Ger. Tarefas", "Captura de tela", "Bloquear tela"};
BleKeyboard kb("Voz-Macro", "ESP32", 100);

static Tpl (*tpl)[NTRAIN] = nullptr;
static float lim[NCMD], cap[MAXF][NCOEF];
static MetricasQuadro metricas[MAXF];
static QualidadeEvento qualidade;
static const char* motivoCaptura = nullptr;
static int capN;
static float limiar;
static bool flashOk = false;
static bool recuperadoDaReserva = false;
static bool modelosProntos = false;
static bool diagnostico = INICIAR_EM_DIAGNOSTICO;
static bool aguardarSilencio = false;
static int32_t raw[HOP];

void erroFatal(const char* mensagem) {
  Serial.println(mensagem);
  oled("Erro no sistema", mensagem, "Veja o log serial");
  while (true) delay(1000);
}

MetricasQuadro lerQuadro(float* feat) {
  size_t got = 0;
  while (got < sizeof(raw)) {
    size_t recebidos = 0;
    esp_err_t erro = i2s_read(I2S_NUM_0, reinterpret_cast<uint8_t*>(raw) + got,
                            sizeof(raw) - got, &recebidos, pdMS_TO_TICKS(250));
    if (erro != ESP_OK || recebidos == 0) erroFatal("Falha no I2S");
    got += recebidos;
  }
  return processarBloco(raw, feat);
}

void descartar(int ms) {
  float f[NCOEF];
  for (int i = 0; i < ms / 10; ++i) lerQuadro(f);
}

void mostrarEspera() {
  oled(diagnostico ? "Ouvindo (sem teclas)" : "Ouvindo...",
       kb.isConnected() ? "BLE: Conectado" : "BLE: Aguardando",
       "t:treino r:ruido", "v:modo diagnostico");
}

// Retornos: -1 retreino, -2 recalibracao, -3 troca de modo, 0 nenhum.
int comandoUsuario() {
  static uint32_t inicioPressao = 0;
  static uint32_t ultimoBotao = 0;

  char c = 0;
  if (Serial.available()) c = Serial.read();

  if (millis() - ultimoBotao > 250) {          // debounce simples
    bool b1 = digitalRead(PIN_BT1) == LOW;
    bool b2 = digitalRead(PIN_BT2) == LOW;
    bool b3 = digitalRead(PIN_BT3) == LOW;
    if (c == 't' || b1) { ultimoBotao = millis(); return -1; }
    if (c == 'r' || b2) { ultimoBotao = millis(); return -2; }
    if (c == 'v' || b3) { ultimoBotao = millis(); diagnostico = !diagnostico; return -3; }
  }
  if (digitalRead(PIN_BTN) == LOW) {
    if (!inicioPressao) inicioPressao = millis();
    else if (millis() - inicioPressao > 1500) {
      inicioPressao = 0;
      while (digitalRead(PIN_BTN) == LOW) delay(10);
      return -1;
    }
  } else inicioPressao = 0;
  return 0;
}

// Energia detecta um evento candidato, nao identifica uma palavra.
int capturar(bool podeInteragir) {
  static float ring[RING][NCOEF];
  static MetricasQuadro ringMetricas[RING];
  float f[NCOEF];
  int rpos = 0, rcount = 0, consecutivos = 0, silencio = 0;
  motivoCaptura = nullptr;
  const float limiarSaida = limiar - HISTERESE_DB;
  while (true) {
    if (podeInteragir) {
      int comando = comandoUsuario();
      if (comando) return comando;
    }
    MetricasQuadro q = lerQuadro(f);
    
    if (aguardarSilencio) {
      silencio = q.db < limiarSaida ? silencio + 1 : 0;
      if (silencio >= FIM) aguardarSilencio = false;
      continue;
    }
    memcpy(ring[rpos], f, sizeof(f));
    ringMetricas[rpos] = q;
    rpos = (rpos + 1) % RING;
    if (rcount < RING) ++rcount;
    consecutivos = q.db > limiar ? consecutivos + 1 : 0;
    if (consecutivos >= ONSET) break;
  }
  capN = 0;
  int inicio = (rpos - rcount + RING) % RING;
  for (int i = 0; i < rcount; ++i) {
    int pos = (inicio + i) % RING;
    memcpy(cap[capN], ring[pos], sizeof(f));
    metricas[capN++] = ringMetricas[pos];
  }
  silencio = 0;
  while (capN < MAXF && silencio < FIM) {
    if (podeInteragir) {
      int comando = comandoUsuario();
      if (comando) { aguardarSilencio = true; return comando; }
    }
    MetricasQuadro q = lerQuadro(f);
    memcpy(cap[capN], f, sizeof(f));
    metricas[capN++] = q;
    silencio = q.db < limiarSaida ? silencio + 1 : 0;
  }
  bool truncado = silencio < FIM;
  aguardarSilencio = truncado;
  if (silencio > CAUDA) capN -= silencio - CAUDA;
  qualidade = medirEvento(metricas, capN, limiarSaida);
  motivoCaptura = rejeicaoEvento(qualidade, capN, truncado);
  // Rejeita antes da CMN, que remove a media espectral e pode mascarar ruidos.
  if (!motivoCaptura) removerMediaCepstral(cap, capN);
  Serial.printf("evento: total=%dms ativo=%dms ocupacao=%.2f pico3=%.2f clip=%.3f motivo=%s\n",
                capN * 10, qualidade.ativos * 10, qualidade.proporcaoAtiva,
                qualidade.concentracao, qualidade.saturacao,
                motivoCaptura ? motivoCaptura : "candidato");
  return capN;
}

void calibrar() {
  Serial.println("Calibrando ruido (1 s de silencio)...");
  oled("Calibrando...", "Fique em silencio!");
  digitalWrite(PIN_LED, HIGH);
  float f[NCOEF], v[100];
  for (int i = 0; i < 30; i++) lerQuadro(f);
  for (int i = 0; i < 100; i++) { v[i] = lerQuadro(f).db; }
  for (int i = 1; i < 100; i++) {                  // ordena (inserção)
    float x = v[i]; int j = i - 1;
    while (j >= 0 && v[j] > x) { v[j + 1] = v[j]; j--; }
    v[j + 1] = x;
  }
  limiar = v[50] + MARGEM_RUIDO_DB;
  digitalWrite(PIN_LED, LOW);
  char buf[22];
  snprintf(buf, sizeof(buf), "Limiar: %.1f dB", limiar);
  oled("Calibrado!", buf);
  Serial.printf("piso %.1f dB -> limiar %.1f dB\n", v[50], limiar);
  descartar(250);
  aguardarSilencio = false;
}

void calcularLimites() {
  estimarLimites(tpl, lim);
  for (int c = 0; c < NCMD; ++c) {
    Serial.printf("%s: limite %.2f%s\n", NOME[c], lim[c],
                  lim[c] > 0 ? "" : " DESABILITADO: treinos inconsistentes/sobrepostos; use t");
  }
}


// SPIFFS  : formato novo, leituras completas e checksum FNV-1a.
// O arquivo /tpl.bin original fica preservado para voltar ao firmware antigo.
const uint32_t CABECALHO[] = {0x564D0003, SR, HOP, WIN, NFFT, NMEL, NCOEF,
                              NCMD, NTRAIN, MAXF, GAIN_SHIFT, ESCALA_MFCC};
const char* ARQUIVO = "/tpl.bin";
const char* RESERVA = "/tpl.bak";
const char* TEMPORARIO = "/tpl.tmp";

uint32_t atualizarHash(uint32_t hash, const uint8_t* dados, size_t n) {
  for (size_t i = 0; i < n; ++i) hash = (hash ^ dados[i]) * 16777619u;
  return hash;
}

bool lerModelos(const char* caminho) {
  File f = SPIFFS.open(caminho, "r");
  if (!f) return false;
  uint32_t hash = 2166136261u, cabecalho[sizeof(CABECALHO) / sizeof(uint32_t)];
  auto ler = [&](void* destino, size_t bytes) -> bool {
    if (f.read(static_cast<uint8_t*>(destino), bytes) != bytes) return false;
    hash = atualizarHash(hash, static_cast<uint8_t*>(destino), bytes);
    return true;
  };
  if (!ler(cabecalho, sizeof(cabecalho)) || memcmp(cabecalho, CABECALHO, sizeof(CABECALHO))) return false;
  for (int c = 0; c < NCMD; ++c) {
    for (int k = 0; k < NTRAIN; ++k) {
      Tpl& t = tpl[c][k];
      if (!ler(&t.n, sizeof(t.n)) || t.n < MIN_FRAMES || t.n > MAXF) return false;
      if (!ler(t.c, t.n * sizeof(t.c[0]))) return false;
    }
  }
  uint32_t gravado = 0;
  return f.read(reinterpret_cast<uint8_t*>(&gravado), sizeof(gravado)) == sizeof(gravado)
         && gravado == hash && f.position() == f.size();
}

bool carregar() {
  if (!flashOk) return false;
  recuperadoDaReserva = false;
  if (lerModelos(ARQUIVO)) return true;
  if (lerModelos(RESERVA)) {
    recuperadoDaReserva = true;
    Serial.println("Recuperados modelos da copia de reserva.");
    return true;
  }
  return false;
}

bool salvar() {
  if (!flashOk) return false;
  File f = SPIFFS.open(TEMPORARIO, "w");
  if (!f) return false;
  uint32_t hash = 2166136261u;
  auto escrever = [&](const void* dados, size_t bytes) -> bool {
    const uint8_t* p = static_cast<const uint8_t*>(dados);
    hash = atualizarHash(hash, p, bytes);
    return f.write(p, bytes) == bytes;
  };
  bool ok = escrever(CABECALHO, sizeof(CABECALHO));
  for (int c = 0; c < NCMD && ok; ++c)
    for (int k = 0; k < NTRAIN && ok; ++k) {
      const Tpl& t = tpl[c][k];
      ok = escrever(&t.n, sizeof(t.n)) && escrever(t.c, t.n * sizeof(t.c[0]));
    }
  if (ok) ok = f.write(reinterpret_cast<const uint8_t*>(&hash), sizeof(hash)) == sizeof(hash);
  f.close();
  if (!ok) { SPIFFS.remove(TEMPORARIO); return false; }
  // Mantem uma geracao anterior; ao reiniciar, carregar() tenta a reserva.
  if (SPIFFS.exists(ARQUIVO)) {
    if (recuperadoDaReserva) {
      // O principal falhou na leitura: preserve a reserva que foi validada.
      if (!SPIFFS.remove(ARQUIVO)) return false;
    } else {
      if (SPIFFS.exists(RESERVA) && !SPIFFS.remove(RESERVA)) return false;
      if (!SPIFFS.rename(ARQUIVO, RESERVA)) return false;
    }
  }
  if (!SPIFFS.rename(TEMPORARIO, ARQUIVO)) return false;
  recuperadoDaReserva = false;
  return true;
}

void mostrarEspaco() {
  if (flashOk) Serial.printf("SPIFFS: %u/%u bytes usados\n",
      unsigned(SPIFFS.usedBytes()), unsigned(SPIFFS.totalBytes()));
  Serial.printf("Heap livre: %u bytes; modelos RAM: %u bytes\n",
                unsigned(ESP.getFreeHeap()), unsigned(sizeof(Tpl) * NCMD * NTRAIN));
}

void treinar() {
  int somenteComando = -1;
  if (modelosProntos) {
    Serial.println("\n=== RETREINO === Digite A para todos ou 1-4 para regravar um comando:");
    oled("Regravar treino", "A: todos", "Serial: 1 a 4");
    while (true) {
      while (!Serial.available()) delay(10);
      char escolha = Serial.read();
      if (escolha == '\r' || escolha == '\n') continue;
      if (escolha == 'a' || escolha == 'A') break;
      if (escolha >= '1' && escolha < '1' + NCMD) {
        somenteComando = escolha - '1';
        break;
      }
      Serial.println("Opcao invalida. Digite A ou um numero de 1 a 4:");
    }
    if (somenteComando >= 0)
      Serial.printf("Regravando somente: %s\n", NOME[somenteComando]);
    else Serial.println("Regravando todos os comandos.");
  } else {
    Serial.println("\n=== TREINO INICIAL === Repita a mesma palavra para a mesma acao.");
  }
  oled("Treino", "Prepare a voz...");
  descartar(600);
  for (int c = 0; c < NCMD; ++c) {
    if (somenteComando >= 0 && c != somenteComando) continue;
    for (int k = 0; k < NTRAIN; ++k) {
      char amostra[22];
      snprintf(amostra, sizeof(amostra), "Amostra %d/%d", k + 1, NTRAIN);
      // Drena audio acumulado enquanto havia tela/log/calculos antes do FALE.
      descartar(250);
      oled("FALE!", NOME_OLED[c], amostra);
      Serial.printf("[%d] %s - amostra %d/%d: FALE\n", c + 1, NOME[c], k + 1, NTRAIN);
      digitalWrite(PIN_LED, HIGH);
      int n = capturar(false);
      digitalWrite(PIN_LED, LOW);
      if (motivoCaptura) {
        oled("Repita a amostra", motivoCaptura, NOME_OLED[c]);
        Serial.printf("Treino rejeitado: %s. Repita apos FALE.\n", motivoCaptura);
        descartar(800);
        --k;
        continue;
      }
      if (!guardarModelo(tpl[c][k], cap, n)) {
        Serial.println("MFCC fora da faixa do modelo. Repita o treino.");
        oled("Repita a amostra", "MFCC fora da faixa");
        descartar(800);
        --k;
        continue;
      }
      oled("Amostra gravada", NOME_OLED[c], amostra);
      descartar(700);
    }
  }
  calcularLimites();
  modelosProntos = true;
  bool ok = salvar();
  Serial.println(ok ? "Modelos   salvos." : "Falha ao salvar: modelos validos somente nesta sessao.");
  mostrarEspaco();
  bool desabilitado = false;
  for (int c = 0; c < NCMD; ++c) if (lim[c] <= 0) desabilitado = true;
  oled(ok ? "Treino salvo" : "Treino so em RAM",
       desabilitado ? "Reveja treinos!" : "Treino concluido",
       desabilitado ? "Veja serial; use t" : "Pronto");
  descartar(1500);
  mostrarEspera();
}

void executar(int c) {
  if (diagnostico) { Serial.println("Diagnostico: nenhuma tecla enviada."); return; }
  if (!kb.isConnected()) { Serial.println("BLE desconectado: acao nao executada."); return; }
  switch (c) {
    case 0: kb.press(KEY_LEFT_GUI); kb.press('e'); break; // Win+E
    case 1: kb.press(KEY_LEFT_CTRL); kb.press(KEY_LEFT_SHIFT); kb.press(KEY_ESC); break;
    case 2: kb.press(KEY_LEFT_GUI); kb.press(KEY_LEFT_SHIFT); kb.press('s'); break;
    case 3: kb.press(KEY_LEFT_GUI); kb.press('l'); break; // Win+L
    default: return;
  }
  delay(60);
  kb.releaseAll();
}


// Logs distinguem heap total de bloco contiguo disponivel para uma alocacao.
void registrarMemoria(const char* etapa) {
  Serial.printf("[RAM] %s: livre=%u maior_bloco=%u minimo=%u\n", etapa,
                unsigned(ESP.getFreeHeap()), unsigned(ESP.getMaxAllocHeap()),
                unsigned(ESP.getMinFreeHeap()));
}

bool reservarModelos() {
  if (tpl) return true;
  const size_t bytes = sizeof(Tpl) * NCMD * NTRAIN;
  if (ESP.getFreeHeap() < bytes + FOLGA_HEAP_MODELOS || ESP.getMaxAllocHeap() < bytes) {
    Serial.printf("Modelos precisam de %u bytes contiguos + %u bytes de folga.\n",
                  unsigned(bytes), unsigned(FOLGA_HEAP_MODELOS));
    return false;
  }
  tpl = static_cast<Tpl (*)[NTRAIN]>(calloc(NCMD, sizeof(Tpl) * NTRAIN));
  return tpl != nullptr;
}

void iniciarBluetooth() {
  registrarMemoria("antes do BLE (sem modelos)");
  // Teclado usa somente BLE. Libera Classic antes de inicializar o controlador.
  // Nao liberar BLE/BTDM: essa memoria ainda e necessaria ao teclado.
  if (esp_bt_controller_get_status() != ESP_BT_CONTROLLER_STATUS_IDLE)
    erroFatal("Controlador BT ativo");
  if (esp_bt_controller_mem_release(ESP_BT_MODE_CLASSIC_BT) != ESP_OK)
    erroFatal("Liberacao BT Classic");
  esp_bt_controller_config_t btCfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
  btCfg.mode = ESP_BT_MODE_BLE;
  if (esp_bt_controller_init(&btCfg) != ESP_OK) erroFatal("Init controlador BLE");
  if (esp_bt_controller_enable(ESP_BT_MODE_BLE) != ESP_OK) erroFatal("Enable BLE");
  // No core 2.0.17, btStart() ve o controlador habilitado e nao tenta modo duplo.
  kb.begin();
  registrarMemoria("depois do BLE");
}

void setup() {
  Serial.begin(115200);
  Serial.println("\nVoz-Macro");
  pinMode(PIN_BTN, INPUT_PULLUP);
  pinMode(PIN_BT1, INPUT_PULLUP);
  pinMode(PIN_BT2, INPUT_PULLUP);
  pinMode(PIN_BT3, INPUT_PULLUP);
  pinMode(PIN_LED, OUTPUT);

  iniciarTela();
  oled("Voz-Macro PDS  ", "Iniciando...");
  // Nao formatar automaticamente: falha de montagem nao deve apagar treinos.
  flashOk = SPIFFS.begin(false);
  if (!flashOk) Serial.println("SPIFFS indisponivel: treino somente em RAM.");
  iniciarPds();

  i2s_config_t cfg = {};
  cfg.mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_RX);
  cfg.sample_rate = SR;
  cfg.bits_per_sample = I2S_BITS_PER_SAMPLE_32BIT;
  cfg.channel_format = I2S_CHANNEL_FMT_ONLY_RIGHT;
  cfg.communication_format = I2S_COMM_FORMAT_STAND_I2S;
  cfg.intr_alloc_flags = ESP_INTR_FLAG_LEVEL1;
  cfg.dma_buf_count = 8;
  cfg.dma_buf_len = 256;
  cfg.use_apll = false;
  i2s_pin_config_t pins = {};
  pins.mck_io_num = I2S_PIN_NO_CHANGE;
  pins.bck_io_num = PIN_SCK;
  pins.ws_io_num = PIN_WS;
  pins.data_out_num = I2S_PIN_NO_CHANGE;
  pins.data_in_num = PIN_SD;
  if (i2s_driver_install(I2S_NUM_0, &cfg, 0, NULL) != ESP_OK) erroFatal("Instalacao I2S");
  if (i2s_set_pin(I2S_NUM_0, &pins) != ESP_OK) erroFatal("Pinos I2S");

  oled("Voz-Macro PDS  ", "Iniciando BLE...");
  iniciarBluetooth();
  if (!reservarModelos()) erroFatal("Sem RAM para modelos");
  registrarMemoria("modelos reservados");
  calibrar();

  if (carregar()) {
    modelosProntos = true;
    Serial.println("Templates carregados da flash.");
    mostrarEspaco();
    calcularLimites();
    Serial.println("Ouvindo...");
    oled("Templates OK!", "Ouvindo...",
         kb.isConnected() ? "BLE: Conectado" : "BLE: Aguardando");
  } else {
    Serial.println("Sem modelos   validos: novo treino necessario.");
    treinar();
  }
  descartar(250);
  mostrarEspera();
}


void loop() {
  int n = capturar(true);
  if (n == -1 ) { calibrar(); treinar(); return; }
  if (n == -2) { calibrar(); mostrarEspera(); return; }
  if (n == -3) {
    Serial.println(diagnostico ? "Diagnostico: SEM teclas" : "Execucao BLE habilitada");
    mostrarEspera();
    descartar(250);
    return;
  }
  if (motivoCaptura) {
    oled("Evento rejeitado", motivoCaptura);
    descartar(250);
    mostrarEspera();
    return;
  }
  uint32_t inicio = micros();
  Decisao d = classificar(cap, n, tpl, lim);
  uint32_t tempoDtw = micros() - inicio;
  Serial.print("distancias (media dos 2 melhores): ");
  for (int c = 0; c < NCMD; ++c) Serial.printf("%d=%.2f(lim %.2f) ", c + 1, d.distancias[c], lim[c]);
  Serial.printf("| razao=%.3f | %s | DTW=%uus\n", d.razao, d.motivo, unsigned(tempoDtw));
  if (d.aceito) {
    Serial.printf("Reconhecido: %s\n", NOME[d.candidato]);
    oled("Reconhecido", NOME_OLED[d.candidato],
         diagnostico ? "Diagnostico sem tecla" : (kb.isConnected() ? "Executando..." : "BLE desconectado"));
    executar(d.candidato);
    descartar(1000);
  } else {
    oled("Rejeitado", d.motivo,
         d.candidato >= 0 ? NOME_OLED[d.candidato] : "");
    descartar(250);
  }
  mostrarEspera();
}
