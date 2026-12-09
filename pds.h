#pragma once
#include <stdint.h>
#include "config.h"

struct Tpl {
  uint16_t n;
  int16_t c[MAXF][NCOEF]; // valor real = inteiro / ESCALA_MFCC
};

struct MetricasQuadro {
  float potencia;       // media de y[n]^2, depois do bloqueador de DC
  float db;             // 10 log10(potencia + 1); nao e dB SPL
  uint16_t saturadas;   // amostras que precisaram de clipping
};

struct QualidadeEvento {
  int ativos;
  float proporcaoAtiva;
  float concentracao;
  float saturacao;
};

struct Decisao {
  int candidato;       // mais proximo, mesmo quando rejeitado
  bool aceito;
  float distancias[NCMD];
  float razao;         // melhor / segundo melhor; nao e probabilidade
  const char* motivo;
};

void iniciarPds();
void reiniciarFiltro();
MetricasQuadro processarBloco(const int32_t* raw, float* mfcc);
void removerMediaCepstral(float (*c)[NCOEF], int n);
QualidadeEvento medirEvento(const MetricasQuadro* quadros, int n, float limiarDb);
const char* rejeicaoEvento(const QualidadeEvento& q, int n, bool truncado);
float distanciaDtw(const float (*a)[NCOEF], int n, const float (*b)[NCOEF], int m);
float pontuarClasse(const float (*c)[NCOEF], int n, const Tpl* modelos, int ignorar = -1);
void estimarLimites(const Tpl (*modelos)[NTRAIN], float* limites);
Decisao classificar(const float (*c)[NCOEF], int n,
                   const Tpl (*modelos)[NTRAIN], const float* limites);

// Recusa NaN, infinito e valores fora da faixa; nunca satura silenciosamente.
bool guardarModelo(Tpl& destino, const float (*c)[NCOEF], int n);
float distanciaDtw(const float (*a)[NCOEF], int n, const int16_t (*b)[NCOEF], int m);
float distanciaDtw(const int16_t (*a)[NCOEF], int n, const int16_t (*b)[NCOEF], int m);
float pontuarClasse(const int16_t (*c)[NCOEF], int n, const Tpl* modelos, int ignorar = -1);
