#include "pds.h"
#include <math.h>
#include <string.h>

namespace {
constexpr float PI = 3.14159265358979323846f;
float win[WIN], ham[WIN], twC[NFFT / 2], twS[NFFT / 2];
float dct[NCOEF][NMEL], re[NFFT], im[NFFT];
uint16_t rev[NFFT];
int melBin[NMEL + 2];
float entradaAnterior = 0, saidaAnterior = 0, anteriorJanela = 0;
float bufA[MAXF + 1], bufB[MAXF + 1];
}

// FFT e MFCC preservados do prototipo, com pre-enfase continua na borda.
// Hamming reduz vazamento; completar com zeros nao acrescenta informacao.
static inline int imax(int a, int b) { return a > b ? a : b; }
static inline int imin(int a, int b) { return a < b ? a : b; }

// ------------------------ PDS (MFCC) ------------------------
static float hz2mel(float f) { return 2595.0f * log10f(1.0f + f / 700.0f); }
static float mel2hz(float m) { return 700.0f * (powf(10.0f, m / 2595.0f) - 1.0f); }

void iniciarPds() {
  reiniciarFiltro();
  for (int i = 0; i < WIN; i++) ham[i] = 0.54f - 0.46f * cosf(2 * PI * i / (WIN - 1));
  for (int i = 0; i < NFFT / 2; i++) {
    twC[i] = cosf(2 * PI * i / NFFT);
    twS[i] = -sinf(2 * PI * i / NFFT);
  }
  for (int i = 0; i < NFFT; i++) {
    int r = 0;
    for (int b = 0; b < 9; b++) if (i & (1 << b)) r |= 1 << (8 - b);
    rev[i] = r;
  }
  float mlo = hz2mel(80), mhi = hz2mel(7600);
  for (int i = 0; i < NMEL + 2; i++)
    melBin[i] = (int)floorf((NFFT + 1) * mel2hz(mlo + (mhi - mlo) * i / (NMEL + 1)) / SR);
  for (int j = 0; j < NCOEF; j++)
    for (int m = 0; m < NMEL; m++)
      dct[j][m] = cosf(PI / NMEL * (m + 0.5f) * (j + 1));
}

static void fft() {
  for (int i = 0; i < NFFT; i++) {
    int j = rev[i];
    if (j > i) { float t = re[i]; re[i] = re[j]; re[j] = t; t = im[i]; im[i] = im[j]; im[j] = t; }
  }
  for (int len = 2; len <= NFFT; len <<= 1) {
    int half = len >> 1, step = NFFT / len;
    for (int i = 0; i < NFFT; i += len)
      for (int k = 0; k < half; k++) {
        float wr = twC[k * step], wi = twS[k * step];
        int a = i + k, b = a + half;
        float tr = re[b] * wr - im[b] * wi, ti = re[b] * wi + im[b] * wr;
        re[b] = re[a] - tr; im[b] = im[a] - ti;
        re[a] += tr;        im[a] += ti;
      }
  }
}

static void extrairMfcc(float* out) {
  for (int i = 0; i < WIN; i++) {
    float x = win[i] - 0.97f * (i ? win[i - 1] : anteriorJanela);   // pré-ênfase
    re[i] = x * ham[i];
    im[i] = 0;
  }
  for (int i = WIN; i < NFFT; i++) { re[i] = 0; im[i] = 0; }
  fft();

  float e[NMEL];
  for (int m = 1; m <= NMEL; m++) {
    int l = melBin[m - 1], c = melBin[m], r = melBin[m + 1];
    float s = 0;
    for (int k = l; k < c; k++) s += (float)(k - l) / imax(c - l, 1) * (re[k] * re[k] + im[k] * im[k]);
    for (int k = c; k < r; k++) s += (float)(r - k) / imax(r - c, 1) * (re[k] * re[k] + im[k] * im[k]);
    e[m - 1] = logf(s + 1e-6f);
  }
  for (int j = 0; j < NCOEF; j++) {
    float s = 0;
    for (int m = 0; m < NMEL; m++) s += dct[j][m] * e[m];
    out[j] = s;
  }
}


void reiniciarFiltro() {
  memset(win, 0, sizeof(win));
  entradaAnterior = saidaAnterior = anteriorJanela = 0;
}

MetricasQuadro processarBloco(const int32_t* raw, float* mfcc) {
  // Mantem o estado entre blocos. Reiniciar aqui criaria bordas artificiais.
  anteriorJanela = win[HOP - 1];
  memmove(win, win + HOP, (WIN - HOP) * sizeof(float));
  double energia = 0;
  uint16_t saturadas = 0;
  for (int i = 0; i < HOP; ++i) {
    int32_t x = raw[i] >> GAIN_SHIFT;
    if (x > 32767) { x = 32767; ++saturadas; }
    else if (x < -32768) { x = -32768; ++saturadas; }
    // IIR de primeira ordem: H(z) = (1-z^-1)/(1-0,995z^-1).
    float y = x - entradaAnterior + 0.995f * saidaAnterior;
    entradaAnterior = float(x);
    saidaAnterior = y;
    win[WIN - HOP + i] = y;
    energia += double(y) * y;
  }
  float potencia = float(energia / HOP);
  extrairMfcc(mfcc);
  return {potencia, 10.0f * log10f(potencia + 1.0f), saturadas};
}

void removerMediaCepstral(float (*c)[NCOEF], int n) {
  if (n <= 0 || n > MAXF) return;
  for (int j = 0; j < NCOEF; ++j) {
    float media = 0;
    for (int i = 0; i < n; ++i) media += c[i][j];
    media /= n;
    for (int i = 0; i < n; ++i) c[i][j] -= media;
  }
}

QualidadeEvento medirEvento(const MetricasQuadro* quadros, int n, float limiarDb) {
  QualidadeEvento q = {};
  if (n <= 0 || n > MAXF) return q;
  float maiores[3] = {}, total = 0;
  unsigned saturadas = 0;
  for (int i = 0; i < n; ++i) {
    if (quadros[i].db >= limiarDb) ++q.ativos;
    saturadas += quadros[i].saturadas;
    float energia = quadros[i].potencia;
    total += energia;
    // As tres maiores potencias, sem ordenar o evento inteiro.
    for (int k = 0; k < 3; ++k) {
      if (energia > maiores[k]) {
        float anterior = maiores[k]; maiores[k] = energia; energia = anterior;
      }
    }
  }
  q.proporcaoAtiva = float(q.ativos) / n;
  q.concentracao = total > 0 ? (maiores[0] + maiores[1] + maiores[2]) / total : 1;
  q.saturacao = float(saturadas) / (n * HOP);
  return q;
}

const char* rejeicaoEvento(const QualidadeEvento& q, int n, bool truncado) {
  if (truncado) return "evento longo";
  if (n < MIN_FRAMES || q.ativos < MIN_ATIVOS) return "pouca atividade";
  if (q.saturacao > MAX_SATURACAO) return "audio saturado";
  if (q.concentracao > MAX_CONCENTRACAO) return "energia impulsiva";
  if (q.proporcaoAtiva < MIN_PROPORCAO_ATIVA) return "atividade esparsa";
  return nullptr; // Passar aqui nao prova que e voz; ainda precisa do DTW.
}

// DTW: custo acumulado minimo; normalizacao convencional por n+m.
static float valorMfcc(float x) { return x; }
static float valorMfcc(int16_t x) { return float(x) / ESCALA_MFCC; }

template<typename A, typename B>
static float dist12(const A* a, const B* b) {
  float s = 0;
  for (int i = 0; i < NCOEF; i++) { float d = valorMfcc(a[i]) - valorMfcc(b[i]); s += d * d; }
  return sqrtf(s);
}

template<typename A, typename B>
static float calcularDtw(const A (*a)[NCOEF], int n, const B (*b)[NCOEF], int m) {
  if (n <= 0 || m <= 0 || n > MAXF || m > MAXF) return BIG;
  if (n > 2 * m || m > 2 * n) return BIG;
  float *prev = bufA, *cur = bufB;
  int w = imax(10, (int)(0.25f * imax(n, m)));
  for (int j = 0; j <= m; j++) prev[j] = BIG;
  prev[0] = 0;
  for (int i = 1; i <= n; i++) {
    for (int j = 0; j <= m; j++) cur[j] = BIG;
    int c = i * m / n;
    int j0 = imax(1, c - w), j1 = imin(m, c + w);
    for (int j = j0; j <= j1; j++) {
      float best = prev[j];
      if (cur[j - 1] < best) best = cur[j - 1];
      if (prev[j - 1] < best) best = prev[j - 1];
      cur[j] = dist12(a[i - 1], b[j - 1]) + best;
    }
    float* t = prev; prev = cur; cur = t;
  }
  return prev[m] / (n + m);
}


float distanciaDtw(const float (*a)[NCOEF], int n, const float (*b)[NCOEF], int m) {
  return calcularDtw(a,n,b,m);
}
float distanciaDtw(const float (*a)[NCOEF], int n, const int16_t (*b)[NCOEF], int m) {
  return calcularDtw(a,n,b,m);
}
float distanciaDtw(const int16_t (*a)[NCOEF], int n, const int16_t (*b)[NCOEF], int m) {
  return calcularDtw(a,n,b,m);
}
bool guardarModelo(Tpl& destino, const float (*c)[NCOEF], int n) {
  if (n < MIN_FRAMES || n > MAXF) return false;
  for (int i=0;i<n;++i) for (int j=0;j<NCOEF;++j) {
    float q = roundf(c[i][j] * ESCALA_MFCC);
    if (!isfinite(q) || q < INT16_MIN || q > INT16_MAX) return false;
  }
  for (int i=0;i<n;++i) for (int j=0;j<NCOEF;++j)
    destino.c[i][j] = int16_t(roundf(c[i][j] * ESCALA_MFCC));
  destino.n = n;
  return true;
}
