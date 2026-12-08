#include "as5600_lut.h"
#include "as5600_lut_store.h"
#include "enc_track.h"

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(expr)                                                            \
  do {                                                                         \
    ++g_checks;                                                                \
    if (!(expr)) {                                                             \
      (void)fprintf(stderr, "%s:%d: FAIL: %s\n", __FILE__, __LINE__, #expr);   \
      exit(EXIT_FAILURE);                                                      \
    }                                                                          \
  } while (0)

static unsigned long g_checks = 0UL;

/* NOR-semantics mock STM32H7 Flash sector (4 append-only slots). */
typedef struct {
  uint8_t mem[4U * sizeof(as5600_lut_record_t)];
  uint32_t erases;
} nor_flash_t;

static void nor_init(nor_flash_t *f) {
  (void)memset(f->mem, 0xFF, sizeof(f->mem));
  f->erases = 0U;
}

static bool nor_read(void *ctx, uint32_t offset, uint8_t *dst, size_t len) {
  const nor_flash_t *f = (const nor_flash_t *)ctx;
  if ((offset + len) > sizeof(f->mem)) {
    return false;
  }
  (void)memcpy(dst, f->mem + offset, len);
  return true;
}

static bool nor_erase(void *ctx) {
  nor_flash_t *f = (nor_flash_t *)ctx;
  (void)memset(f->mem, 0xFF, sizeof(f->mem));
  f->erases++;
  return true;
}

static bool nor_prog(void *ctx, uint32_t offset, const uint8_t data32[32]) {
  nor_flash_t *f = (nor_flash_t *)ctx;
  size_t i;
  if (((offset & 31U) != 0U) || ((offset + 32U) > sizeof(f->mem))) {
    return false;
  }
  for (i = 0U; i < 32U; ++i) {
    /* NOR invariant: cannot program 0 -> 1 without erase */
    if ((data32[i] & (uint8_t)(~f->mem[offset + i])) != 0U) {
      return false;
    }
    f->mem[offset + i] &= data32[i];
  }
  return true;
}

/* Synthetic encoder model with H1/H2/H4 harmonics + zero-wrap + backlash. */
static uint16_t synth_raw(double true_deg, double backlash_deg,
                          int8_t noise_lsb) {
  const double two_pi = 6.28318530717958647692;
  const double rad = (two_pi * true_deg) / 360.0;
  const double err_deg = 0.29 * sin(rad + 0.3) + 0.41 * sin(2.0 * rad - 0.5) +
                         0.40 * sin(4.0 * rad + 0.8) + backlash_deg;
  double meas = ((true_deg + err_deg) * (4096.0 / 360.0)) + (double)noise_lsb;
  while (meas < 0.0) {
    meas += 4096.0;
  }
  while (meas >= 4096.0) {
    meas -= 4096.0;
  }
  return (uint16_t)((uint32_t)floor(meas + 0.5) & 4095U);
}

int main(void) {
  enum { STOPS = 50, SAMPLES = 16 };
  float ref_deg[STOPS];
  uint16_t cw_raw[STOPS];
  uint16_t ccw_raw[STOPS];
  as5600_lut_t lut;
  as5600_lut_t reloaded;
  as5600_lut_metrics_t metrics;
  nor_flash_t flash;
  as5600_lut_flash_ops_t ops;
  enc_track_t track;
  int i;

  /* 1. 50-stop CW + CCW synthetic sweep with 16-sample circular mean per stop */
  for (i = 0; i < STOPS; ++i) {
    uint16_t cw_s[SAMPLES];
    uint16_t ccw_s[SAMPLES];
    const double deg = (double)i * (360.0 / (double)STOPS);
    int k;
    ref_deg[i] = (float)deg;
    for (k = 0; k < SAMPLES; ++k) {
      const int8_t n = (int8_t)((k % 3) - 1); /* -1, 0, +1 LSB dither */
      cw_s[k] = synth_raw(deg, +0.08, n);
      ccw_s[k] = synth_raw(deg, -0.08, (int8_t)(-n));
    }
    cw_raw[i] = as5600_lut_circular_mean_u12(cw_s, SAMPLES);
    ccw_raw[i] = as5600_lut_circular_mean_u12(ccw_s, SAMPLES);
  }

  /* 2. Build 6-harmonic LUT + verify monotonicity and >5x INL reduction */
  CHECK(as5600_lut_build_cw_ccw(&lut, ref_deg, cw_raw, ccw_raw, STOPS, 0, 6U,
                                &metrics) == AS5600_OK);
  CHECK(metrics.detected_sign == 1);
  CHECK(as5600_lut_is_monotone(&lut));
  CHECK(metrics.inl_before_p2p_deg > 1.2f);
  CHECK(metrics.inl_after_p2p_deg < 0.20f);

  /* 3. Save to NOR-mock Flash (append-only, 0 erases) and reload */
  nor_init(&flash);
  ops.context = &flash;
  ops.read = nor_read;
  ops.erase_sector = nor_erase;
  ops.program_flashword = nor_prog;
  ops.sector_size = (uint32_t)sizeof(flash.mem);

  CHECK(as5600_lut_store_save_axis(&ops, AS5600_LUT_STORE_AXIS_X, &lut) ==
        AS5600_OK);
  CHECK(flash.erases == 0U);
  CHECK(as5600_lut_store_load(&ops, AS5600_LUT_STORE_AXIS_X, &reloaded) ==
        AS5600_OK);
  CHECK(memcmp(&lut, &reloaded, sizeof(lut)) == 0);

  /* 4. Feed as5600_lut_apply() into stallguard_cli's real enc_track_update()
   *    across 3 full revolutions (1080 deg = 12288 counts) */
  enc_track_reset(&track);
  {
    int32_t last_counts = 0;
    double max_err_deg = 0.0;
    int step;
    for (step = 0; step <= 360; ++step) {
      const double true_deg = (double)step * 3.0; /* 0..1080 deg */
      const uint16_t raw = synth_raw(true_deg, 0.0, 0);
      const uint16_t cal = as5600_lut_apply(&reloaded, raw);
      const int32_t counts = enc_track_update(&track, cal);
      const double meas_deg = (double)counts * (360.0 / 4096.0);
      const double err = fabs(meas_deg - true_deg);
      if (step > 0) {
        CHECK(counts > last_counts); /* strictly monotone multi-turn unwrap */
      }
      if (err > max_err_deg) {
        max_err_deg = err;
      }
      last_counts = counts;
    }
    /* After 3 full turns, multi-turn count must match 12288 within +/- 3 LSB */
    CHECK(abs(last_counts - 12288) <= 3);
    CHECK(max_err_deg < 0.25);
  }

  /* 5. enc_track_reset cleanly re-bases after LUT clear */
  enc_track_reset(&track);
  CHECK(enc_track_update(&track, 100U) == 100);
  CHECK(enc_track_update(&track, 150U) == 150);

  (void)printf("test_lut_cal: %lu checks passed\n", g_checks);
  return EXIT_SUCCESS;
}
