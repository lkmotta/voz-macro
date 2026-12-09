#pragma once
#include <stddef.h>

#define PIN_WS    15
#define PIN_BT1   16
#define PIN_BT2   17
#define PIN_BT3   18
#define PIN_SCK   19
#define PIN_SD    23
#define PIN_BTN   0
#define PIN_LED   2
#define OLED_SDA  21
#define OLED_SCL  22
#define SCR_W     128
#define SCR_H     64

#define SR       16000   // frequencia de amostragem, Hz
#define HOP        160   // amostras novas: 10 ms
#define WIN        400   // janela: 25 ms (sobreposicao de 15 ms)
#define NFFT       512   // FFT radix-2, grade de 31,25 Hz
#define NMEL        26   // filtros triangulares de 80 a 7600 Hz
#define NCOEF       12   // coeficientes MFCC, sem o coeficiente zero
#define MAXF       170   // inclui pre-evento e silencio de encerramento
#define GAIN_SHIFT  16   // mantido; aumente se o log indicar saturacao
#define NCMD         4
#define NTRAIN       3
#define MIN_FRAMES  20   // tamanho minimo da sequencia recortada
#define ONSET        4   // 60 ms consecutivos para disparar captura
#define FIM         40   // 400 ms abaixo do limiar de saida
#define RING        12   // guarda 120 ms anteriores ao disparo
#define CAUDA       10   // conserva 100 ms depois do ultimo quadro ativo

constexpr float MARGEM_RUIDO_DB = 12.0f;
constexpr float HISTERESE_DB = 3.0f;
constexpr int MIN_ATIVOS = 15;             // 180 ms realmente acima do limiar
constexpr float MIN_PROPORCAO_ATIVA = 0.25f;
constexpr float MAX_CONCENTRACAO = 0.60f;   // fracao da energia nos 3 maiores hops
constexpr float MAX_SATURACAO = 0.02f;     // fracao de amostras limitadas a 16 bits

constexpr float FATOR_LIMIAR = 1.36f;

constexpr float MARGEM_ENTRE_CLASSES = 0.96175f; // evitar ambiguidade
constexpr float LIMITE_ENTRE_CLASSES = 1.0775f; // permite sobreposicao entre classes
constexpr float BIG = 1e30f;
constexpr bool INICIAR_EM_DIAGNOSTICO = true; // true: reconhece, nao envia teclas

static_assert(NFFT == 512, "A inversao de bits usa 9 bits para FFT 512.");
static_assert(HOP <= WIN && WIN <= NFFT, "Dimensoes incompatíveis.");
static_assert(NTRAIN >= 3 && NCMD >= 2, "Decisao exige varios treinos e classes.");

// ponto fixo: passo 1/32, erro maximo de arredondamento 1/64.
// FFT, o MFCC e o calculo das distancias continuam em float.
constexpr int ESCALA_MFCC = 32;
constexpr size_t FOLGA_HEAP_MODELOS = 24 * 1024;
