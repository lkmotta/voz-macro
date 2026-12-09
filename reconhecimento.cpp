#include "pds.h"
#include <math.h>

template<typename T>
static float pontuar(const T (*c)[NCOEF], int n, const Tpl* modelos, int ignorar) {
  float primeiro = BIG, segundo = BIG;
  for (int k = 0; k < NTRAIN; ++k) {
    if (k == ignorar) continue; // leave-one-out: nao comparar treino consigo mesmo
    float d = distanciaDtw(c, n, modelos[k].c, modelos[k].n);
    if (d < primeiro) { segundo = primeiro; primeiro = d; }
    else if (d < segundo) segundo = d;
  }
  // Um unico modelo parecido nao basta. Exige dois treinos compativeis.
  if (segundo >= BIG / 2) return BIG;
  return (primeiro + segundo) / 2;
}

float pontuarClasse(const float (*c)[NCOEF], int n, const Tpl* modelos, int ignorar) {
  return pontuar(c,n,modelos,ignorar);
}
float pontuarClasse(const int16_t (*c)[NCOEF], int n, const Tpl* modelos, int ignorar) {
  return pontuar(c,n,modelos,ignorar);
}

void estimarLimites(const Tpl (*modelos)[NTRAIN], float* limites) {
  for (int c = 0; c < NCMD; ++c) {
    float maiorInterna = 0, menorExterna = BIG;
    for (int k = 0; k < NTRAIN; ++k) {
      const Tpl& t = modelos[c][k];
      float interna = pontuarClasse(t.c, t.n, modelos[c], k);
      if (interna > maiorInterna) maiorInterna = interna;
      // Quanto outra palavra se parece com esta classe?
      for (int outra = 0; outra < NCMD; ++outra) {
        if (outra == c) continue;
        const Tpl& negativo = modelos[outra][k];
        float externa = pontuarClasse(negativo.c, negativo.n, modelos[c]);
        if (externa < menorExterna) menorExterna = externa;
      }
    }
    float teto = menorExterna * LIMITE_ENTRE_CLASSES;
    float limite = maiorInterna * FATOR_LIMIAR;
    if (limite > teto) limite = teto;
    // Se o teto exclui os proprios treinos, avisa por limite zero.
    limites[c] = (maiorInterna >= BIG / 2 || !isfinite(limite) ||
                  limite <= maiorInterna) ? 0 : limite;
  }
}

Decisao classificar(const float (*c)[NCOEF], int n,
                   const Tpl (*modelos)[NTRAIN], const float* limites) {
  Decisao d = {};
  d.candidato = -1;
  d.razao = 1;
  d.motivo = "sem modelo valido";
  float melhor = BIG, segundo = BIG;
  for (int classe = 0; classe < NCMD; ++classe) {
    float score = pontuarClasse(c, n, modelos[classe]);
    d.distancias[classe] = score;
    // Classes desabilitadas continuam como concorrentes: nao esconder ambiguidade.
    if (score < melhor) {
      segundo = melhor; melhor = score; d.candidato = classe;
    } else if (score < segundo) segundo = score;
  }
  if (d.candidato < 0) return d;
  d.razao = segundo > 1e-6f ? melhor / segundo : 1;
  if (limites[d.candidato] <= 0) return d;
  if (!(melhor < limites[d.candidato])) { d.motivo = "distante dos treinos"; return d; }
  if (!(d.razao < MARGEM_ENTRE_CLASSES)) { d.motivo = "comandos ambiguos"; return d; }
  d.aceito = true;
  d.motivo = "aceito";
  return d;
}
