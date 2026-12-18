#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>

#include <inttypes.h>
#include <string.h>

#include "app.h"

// shared by the sampling, filter, tx and command threads
K_MUTEX_DEFINE(stats_mu);

static struct stats_snapshot cur;

void stat_add(enum stat_id id, int32_t cyc, bool missed) {
  k_mutex_lock(&stats_mu, K_FOREVER);
  struct stat *s = &cur.stat[id];
  if (s->n == 0 || cyc < s->min) {
    s->min = cyc;
  }
  if (s->n == 0 || cyc > s->max) {
    s->max = cyc;
  }
  s->n++;
  s->sum += cyc;
  if (missed) {
    s->missed++;
  }
  k_mutex_unlock(&stats_mu);
}

// a skipped release is a missed sampling deadline and a lost sample
void stat_add_skipped(uint32_t n) {
  k_mutex_lock(&stats_mu, K_FOREVER);
  cur.skipped += n;
  cur.stat[STAT_SAMPLE].missed += n;
  k_mutex_unlock(&stats_mu);
}

void stat_add_filter_fill(void) {
  k_mutex_lock(&stats_mu, K_FOREVER);
  cur.filter_fill++;
  k_mutex_unlock(&stats_mu);
}

void stat_raw_queue(uint32_t used) {
  k_mutex_lock(&stats_mu, K_FOREVER);
  if (used > cur.raw_q_max) {
    cur.raw_q_max = used;
  }
  k_mutex_unlock(&stats_mu);
}

void stat_filt_queue(uint32_t used) {
  k_mutex_lock(&stats_mu, K_FOREVER);
  if (used > cur.filt_q_max) {
    cur.filt_q_max = used;
  }
  k_mutex_unlock(&stats_mu);
}

void stats_reset(void) {
  k_mutex_lock(&stats_mu, K_FOREVER);
  memset(&cur, 0, sizeof(cur));
  k_mutex_unlock(&stats_mu);
}

void stats_get(struct stats_snapshot *out) {
  k_mutex_lock(&stats_mu, K_FOREVER);
  *out = cur;
  k_mutex_unlock(&stats_mu);
  out->raw_overflows = read_overflow_raw();
  out->filtered_overflows = read_overflow_filtered();
}

// signed cycles -> signed us
static int64_t cyc_to_us(int64_t cyc) {
  const uint64_t us = k_cyc_to_us_floor64((uint64_t)(cyc < 0 ? -cyc : cyc));
  return cyc < 0 ? -(int64_t)us : (int64_t)us;
}

static void print_stat(const char *name, const struct stat *s,
                       bool with_missed) {
  int32_t min = 0, avg = 0, max = 0;
  if (s->n > 0) {
    min = (int32_t)cyc_to_us(s->min);
    max = (int32_t)cyc_to_us(s->max);
    avg = (int32_t)(cyc_to_us(s->sum) / (int64_t)s->n);
  }
  printk("TIMING,%s,%" PRIu32 ",%d,%d,%d", name, s->n, min, avg, max);
  if (with_missed) {
    printk(",%" PRIu32, s->missed);
  }
  printk("\n");
}

// caller holds comMU
void stats_print(const struct stats_snapshot *s) {
  print_stat("SAMPLE", &s->stat[STAT_SAMPLE], true);
  print_stat("FILTER", &s->stat[STAT_FILTER], true);
  print_stat("TX", &s->stat[STAT_TX], true);
  print_stat("JITTER", &s->stat[STAT_JITTER], false);
  print_stat("RELEASE", &s->stat[STAT_RELEASE], false);
  print_stat("LATENCY", &s->stat[STAT_LATENCY], false);
  print_stat("CMD", &s->stat[STAT_CMD], false);
  printk("TIMING,QUEUE,%" PRIu32 ",%" PRIu32 "\n", s->raw_q_max, s->filt_q_max);
  printk("TIMING,LOST,%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32 "\n",
         s->raw_overflows, s->filtered_overflows, s->skipped, s->filter_fill);
}
