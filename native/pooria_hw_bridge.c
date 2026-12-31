/*
 * pooria_hw_bridge.c - Official POORIA Robotics host hardware bridge daemon.
 *
 * Exposes a localhost TCP JSON-lines RPC v1 interface so stock `por` (pooria
 * 0.1.0) can communicate with real host hardware interfaces:
 *   - POSIX termios UART / serial ports (/dev/ttyUSBn, /dev/ttyACMn, /dev/pts/n)
 *   - Linux GPIO chardev v2 (/dev/gpiochipN)
 *   - Linux I2C (/dev/i2c-N)
 *   - Linux SPI (/dev/spidevX.Y)
 *   - Linux sysfs PWM (/sys/class/pwm/pwmchipN)
 *   - Raw binary TCP relay with hex encoding (for MQTT 3.1.1 over stock por)
 *   - Safe argv-only Wi-Fi / Bluetooth interface discovery
 *   - Device discovery, watchdog auto-estop, bearer token auth, PWM clamp
 *
 * Build (Linux/POSIX, zero external deps beyond libc):
 *   gcc -std=c11 -Wall -Wextra -O2 -o pooria-hw-bridge native/pooria_hw_bridge.c -lm
 */

#define _POSIX_C_SOURCE 200809L
#define _DEFAULT_SOURCE

#include <arpa/inet.h>
#include <ctype.h>
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <limits.h>
#include <math.h>
#include <netdb.h>
#include <netinet/in.h>
#include <signal.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

#ifdef __linux__
#include <linux/gpio.h>
#include <linux/i2c-dev.h>
#include <linux/spi/spidev.h>
#define HAVE_LINUX_HW 1
#else
#define HAVE_LINUX_HW 0
#endif

#define BRIDGE_PROTOCOL_VERSION 1
#define MAX_LINE_LEN 65536
#define MAX_JSON_DEPTH 32
#define MAX_UART_PORTS 16
#define MAX_I2C_BUSES 8
#define MAX_SPI_BUSES 8
#define MAX_TCP_RELAYS 16
#define MAX_SIM_PINS 64
#define MAX_PWM_CH 64
#define MAX_GPIO_HANDLES 64

#ifndef BRIDGE_NO_MAIN
static volatile sig_atomic_t g_stop = 0;

static void handle_sig(int sig) {
  (void)sig;
  g_stop = 1;
}
#endif

/* ---- Dynamic string buffer -------------------------------------------- */

typedef struct {
  char *data;
  size_t len;
  size_t cap;
} SBuf;

static void sb_init(SBuf *b) {
  b->data = NULL;
  b->len = 0;
  b->cap = 0;
}

static void sb_free(SBuf *b) {
  free(b->data);
  b->data = NULL;
  b->len = 0;
  b->cap = 0;
}

static bool sb_reserve(SBuf *b, size_t extra) {
  if (b->len + extra + 1 <= b->cap) return true;
  size_t ncap = b->cap ? b->cap * 2 : 256;
  while (ncap < b->len + extra + 1) ncap *= 2;
  char *nd = realloc(b->data, ncap);
  if (!nd) return false;
  b->data = nd;
  b->cap = ncap;
  return true;
}

static void sb_append_n(SBuf *b, const char *s, size_t n) {
  if (!sb_reserve(b, n)) return;
  memcpy(b->data + b->len, s, n);
  b->len += n;
  b->data[b->len] = '\0';
}

static void sb_append(SBuf *b, const char *s) {
  sb_append_n(b, s, strlen(s));
}

static void sb_append_char(SBuf *b, char c) {
  sb_append_n(b, &c, 1);
}

static void sb_append_json_str(SBuf *b, const char *s) {
  sb_append_char(b, '"');
  for (const unsigned char *p = (const unsigned char *)s; *p; p++) {
    switch (*p) {
      case '"': sb_append(b, "\\\""); break;
      case '\\': sb_append(b, "\\\\"); break;
      case '\b': sb_append(b, "\\b"); break;
      case '\f': sb_append(b, "\\f"); break;
      case '\n': sb_append(b, "\\n"); break;
      case '\r': sb_append(b, "\\r"); break;
      case '\t': sb_append(b, "\\t"); break;
      default:
        if (*p < 0x20) {
          char esc[8];
          snprintf(esc, sizeof esc, "\\u%04x", (unsigned)*p);
          sb_append(b, esc);
        } else {
          sb_append_char(b, (char)*p);
        }
    }
  }
  sb_append_char(b, '"');
}

/* ---- Minimal strict JSON DOM ------------------------------------------ */

typedef enum { J_NULL, J_BOOL, J_NUM, J_STR, J_ARR, J_OBJ } JKind;

typedef struct JVal JVal;
typedef struct JField {
  char *key;
  JVal *val;
} JField;

struct JVal {
  JKind kind;
  bool b;
  double num;
  bool is_int;
  long long i;
  char *str;
  JVal **items;
  size_t arr_len;
  JField *fields;
  size_t obj_len;
};

static void j_free(JVal *v) {
  if (!v) return;
  switch (v->kind) {
    case J_STR: free(v->str); break;
    case J_ARR:
      for (size_t i = 0; i < v->arr_len; i++) j_free(v->items[i]);
      free(v->items);
      break;
    case J_OBJ:
      for (size_t i = 0; i < v->obj_len; i++) {
        free(v->fields[i].key);
        j_free(v->fields[i].val);
      }
      free(v->fields);
      break;
    default: break;
  }
  free(v);
}

static const char *j_skip_ws(const char *p) {
  while (*p && (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n')) p++;
  return p;
}

static JVal *j_new(JKind k) {
  JVal *v = calloc(1, sizeof(JVal));
  if (v) v->kind = k;
  return v;
}

static int hex_nibble(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  return -1;
}

static char *j_parse_raw_str(const char **pp) {
  const char *p = *pp;
  if (*p != '"') return NULL;
  p++;
  SBuf b;
  sb_init(&b);
  while (*p && *p != '"') {
    unsigned char ch = (unsigned char)*p++;
    if (ch < 0x20) {
      sb_free(&b);
      return NULL;
    }
    if (ch == '\\') {
      char e = *p++;
      switch (e) {
        case '"': sb_append_char(&b, '"'); break;
        case '\\': sb_append_char(&b, '\\'); break;
        case '/': sb_append_char(&b, '/'); break;
        case 'b': sb_append_char(&b, '\b'); break;
        case 'f': sb_append_char(&b, '\f'); break;
        case 'n': sb_append_char(&b, '\n'); break;
        case 'r': sb_append_char(&b, '\r'); break;
        case 't': sb_append_char(&b, '\t'); break;
        case 'u': {
          unsigned cp = 0;
          for (int i = 0; i < 4; i++) {
            int nib = hex_nibble(p[i]);
            if (nib < 0) { sb_free(&b); return NULL; }
            cp = (cp << 4) | (unsigned)nib;
          }
          p += 4;
          if (cp == 0) {
            sb_free(&b);
            return NULL; /* disallow embedded NUL in JSON-RPC strings */
          } else if (cp < 0x80) {
            sb_append_char(&b, (char)cp);
          } else if (cp < 0x800) {
            sb_append_char(&b, (char)(0xC0 | (cp >> 6)));
            sb_append_char(&b, (char)(0x80 | (cp & 0x3F)));
          } else {
            sb_append_char(&b, (char)(0xE0 | (cp >> 12)));
            sb_append_char(&b, (char)(0x80 | ((cp >> 6) & 0x3F)));
            sb_append_char(&b, (char)(0x80 | (cp & 0x3F)));
          }
          break;
        }
        default: sb_free(&b); return NULL;
      }
    } else {
      sb_append_char(&b, (char)ch);
    }
  }
  if (*p != '"') {
    sb_free(&b);
    return NULL;
  }
  *pp = p + 1;
  if (!b.data) return strdup("");
  return b.data;
}

static JVal *j_parse_val(const char **pp, int depth) {
  if (depth > MAX_JSON_DEPTH) return NULL;
  const char *p = j_skip_ws(*pp);
  if (*p == '{') {
    p++;
    JVal *obj = j_new(J_OBJ);
    if (!obj) return NULL;
    p = j_skip_ws(p);
    if (*p == '}') {
      *pp = p + 1;
      return obj;
    }
    for (;;) {
      p = j_skip_ws(p);
      char *key = j_parse_raw_str(&p);
      if (!key) { j_free(obj); return NULL; }
      p = j_skip_ws(p);
      if (*p != ':') { free(key); j_free(obj); return NULL; }
      p++;
      JVal *val = j_parse_val(&p, depth + 1);
      if (!val) { free(key); j_free(obj); return NULL; }
      JField *nf = realloc(obj->fields, (obj->obj_len + 1) * sizeof(JField));
      if (!nf) { free(key); j_free(val); j_free(obj); return NULL; }
      obj->fields = nf;
      obj->fields[obj->obj_len].key = key;
      obj->fields[obj->obj_len].val = val;
      obj->obj_len++;
      p = j_skip_ws(p);
      if (*p == ',') { p++; continue; }
      if (*p == '}') { *pp = p + 1; return obj; }
      j_free(obj);
      return NULL;
    }
  }
  if (*p == '[') {
    p++;
    JVal *arr = j_new(J_ARR);
    if (!arr) return NULL;
    p = j_skip_ws(p);
    if (*p == ']') {
      *pp = p + 1;
      return arr;
    }
    for (;;) {
      JVal *item = j_parse_val(&p, depth + 1);
      if (!item) { j_free(arr); return NULL; }
      JVal **ni = realloc(arr->items, (arr->arr_len + 1) * sizeof(JVal *));
      if (!ni) { j_free(item); j_free(arr); return NULL; }
      arr->items = ni;
      arr->items[arr->arr_len++] = item;
      p = j_skip_ws(p);
      if (*p == ',') { p++; continue; }
      if (*p == ']') { *pp = p + 1; return arr; }
      j_free(arr);
      return NULL;
    }
  }
  if (*p == '"') {
    char *s = j_parse_raw_str(&p);
    if (!s) return NULL;
    JVal *v = j_new(J_STR);
    if (!v) { free(s); return NULL; }
    v->str = s;
    *pp = p;
    return v;
  }
  if (strncmp(p, "true", 4) == 0) {
    JVal *v = j_new(J_BOOL);
    if (!v) return NULL;
    v->b = true;
    *pp = p + 4;
    return v;
  }
  if (strncmp(p, "false", 5) == 0) {
    JVal *v = j_new(J_BOOL);
    if (!v) return NULL;
    v->b = false;
    *pp = p + 5;
    return v;
  }
  if (strncmp(p, "null", 4) == 0) {
    JVal *v = j_new(J_NULL);
    *pp = p + 4;
    return v;
  }
  if (*p == '-' || isdigit((unsigned char)*p)) {
    char *end = NULL;
    double d = strtod(p, &end);
    if (end == p || !isfinite(d)) return NULL;
    bool has_frac = false;
    for (const char *q = p; q < end; q++) {
      if (*q == '.' || *q == 'e' || *q == 'E') has_frac = true;
    }
    JVal *v = j_new(J_NUM);
    if (!v) return NULL;
    v->num = d;
    if (!has_frac) {
      char *iend = NULL;
      long long iv = strtoll(p, &iend, 10);
      if (iend == end) {
        v->is_int = true;
        v->i = iv;
      }
    }
    *pp = end;
    return v;
  }
  return NULL;
}

static JVal *j_parse(const char *src) {
  const char *p = src;
  JVal *v = j_parse_val(&p, 0);
  if (!v) return NULL;
  p = j_skip_ws(p);
  if (*p != '\0') {
    j_free(v);
    return NULL;
  }
  return v;
}

static JVal *j_get(const JVal *obj, const char *key) {
  if (!obj || obj->kind != J_OBJ) return NULL;
  for (size_t i = 0; i < obj->obj_len; i++) {
    if (strcmp(obj->fields[i].key, key) == 0) return obj->fields[i].val;
  }
  return NULL;
}

static const char *j_get_str(const JVal *obj, const char *key) {
  JVal *v = j_get(obj, key);
  return (v && v->kind == J_STR) ? v->str : NULL;
}

static bool j_get_int(const JVal *obj, const char *key, long long *out) {
  JVal *v = j_get(obj, key);
  if (!v || v->kind != J_NUM) return false;
  if (v->is_int) { *out = v->i; return true; }
  if (floor(v->num) == v->num && v->num >= -9e15 && v->num <= 9e15) {
    *out = (long long)v->num;
    return true;
  }
  return false;
}

static bool j_get_num(const JVal *obj, const char *key, double *out) {
  JVal *v = j_get(obj, key);
  if (!v || v->kind != J_NUM) return false;
  *out = v->num;
  return true;
}

static bool j_get_bool(const JVal *obj, const char *key, bool *out) {
  JVal *v = j_get(obj, key);
  if (!v || v->kind != J_BOOL) return false;
  *out = v->b;
  return true;
}

/* ---- Security & codec helpers ----------------------------------------- */

static bool ct_token_eq(const char *expected, const char *got) {
  if (!expected || expected[0] == '\0') return true;
  if (!got) return false;
  size_t le = strlen(expected);
  size_t lg = strlen(got);
  size_t n = le > lg ? le : lg;
  unsigned char diff = (unsigned char)(le ^ lg);
  for (size_t i = 0; i < n; i++) {
    unsigned char a = i < le ? (unsigned char)expected[i] : 0;
    unsigned char b = i < lg ? (unsigned char)got[i] : 0;
    diff |= (unsigned char)(a ^ b);
  }
  return diff == 0;
}

static bool validate_dev_path(const char *path, const char *kind) {
  if (!path || path[0] == '\0' || strlen(path) > 128) return false;
  if (strstr(path, "..") != NULL) return false;
  for (const char *p = path; *p; p++) {
    unsigned char c = (unsigned char)*p;
    if (!(isalnum(c) || c == '/' || c == '-' || c == '_' || c == '.')) return false;
  }
  if (strcmp(kind, "uart") == 0) {
    return strncmp(path, "/dev/tty", 8) == 0 || strncmp(path, "/dev/pts/", 9) == 0;
  }
  if (strcmp(kind, "i2c") == 0) {
    return strncmp(path, "/dev/i2c-", 9) == 0;
  }
  if (strcmp(kind, "spi") == 0) {
    return strncmp(path, "/dev/spidev", 11) == 0;
  }
  if (strcmp(kind, "gpio") == 0) {
    return strncmp(path, "/dev/gpiochip", 13) == 0;
  }
  return false;
}

static double clamp_duty_safe(double requested, double max_duty, bool estop) {
  if (!isfinite(requested) || estop) return 0.0;
  if (max_duty < 0.0) max_duty = 0.0;
  if (max_duty > 1.0) max_duty = 1.0;
  if (requested < 0.0) return 0.0;
  if (requested > max_duty) return max_duty;
  return requested;
}

static char *hex_encode_bytes(const unsigned char *buf, size_t n) {
  static const char *HEX = "0123456789abcdef";
  char *out = malloc(n * 2 + 1);
  if (!out) return NULL;
  for (size_t i = 0; i < n; i++) {
    out[i * 2] = HEX[(buf[i] >> 4) & 0x0F];
    out[i * 2 + 1] = HEX[buf[i] & 0x0F];
  }
  out[n * 2] = '\0';
  return out;
}

static unsigned char *hex_decode_bytes(const char *hex, size_t *out_len) {
  *out_len = 0;
  if (!hex) return NULL;
  size_t n = strlen(hex);
  if ((n % 2) != 0) return NULL;
  size_t bn = n / 2;
  unsigned char *buf = malloc(bn ? bn : 1);
  if (!buf) return NULL;
  for (size_t i = 0; i < bn; i++) {
    int hi = hex_nibble(hex[i * 2]);
    int lo = hex_nibble(hex[i * 2 + 1]);
    if (hi < 0 || lo < 0) { free(buf); return NULL; }
    buf[i] = (unsigned char)((hi << 4) | lo);
  }
  *out_len = bn;
  return buf;
}

static long long now_ms_mono(void) {
  struct timespec ts;
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return (long long)ts.tv_sec * 1000LL + (long long)(ts.tv_nsec / 1000000LL);
}

static bool parse_int_arg(const char *s, long long lo, long long hi, long long *out) {
  if (!s || !*s) return false;
  char *end = NULL;
  errno = 0;
  long long value = strtoll(s, &end, 10);
  if (errno == ERANGE || !end || *end != '\0' || value < lo || value > hi) return false;
  *out = value;
  return true;
}

static bool parse_num_arg(const char *s, double lo, double hi, double *out) {
  if (!s || !*s) return false;
  char *end = NULL;
  errno = 0;
  double value = strtod(s, &end);
  if (errno == ERANGE || !end || *end != '\0' || !isfinite(value) || value < lo || value > hi) return false;
  *out = value;
  return true;
}

static speed_t baud_to_termios(long long baud) {
  switch (baud) {
    case 300: return B300;
    case 1200: return B1200;
    case 2400: return B2400;
    case 4800: return B4800;
    case 9600: return B9600;
    case 19200: return B19200;
    case 38400: return B38400;
    case 57600: return B57600;
    case 115200: return B115200;
    case 230400: return B230400;
#ifdef B460800
    case 460800: return B460800;
#endif
#ifdef B921600
    case 921600: return B921600;
#endif
    default: return 0;
  }
}

/* ---- Bridge runtime state --------------------------------------------- */

typedef struct { char path[129]; int fd; long long baud; } UartSlot;
typedef struct { char path[129]; int fd; } I2cSlot;
typedef struct { char path[129]; int fd; uint32_t speed; uint8_t mode; } SpiSlot;
typedef struct { int handle; int fd; } TcpSlot;
typedef struct { bool active; int pin; int fd; bool is_output; } GpioSlot;

typedef struct {
  bool sim_mode;
  char token[128];
  double max_duty;
  long long watchdog_ms;
  long long last_cmd_ms;
  bool estop;
  char estop_reason[128];
  char gpiochip[129];
  char pwmchip[129];
  /* Simulated state */
  bool sim_gpio[MAX_SIM_PINS];
  int sim_edge[MAX_SIM_PINS];
  double sim_analog[MAX_SIM_PINS];
  double sim_pwm[MAX_PWM_CH];
  int sim_pwm_freq[MAX_PWM_CH];
  char sim_uart_buf[2048];
  size_t sim_uart_len;
  uint8_t sim_i2c_regs[128][256];
  bool sim_i2c_present[128];
  char sim_wifi_ssid[64];
  char sim_ble_addr[32];
  /* Small deterministic GATT model used only by --sim. */
  char sim_ble_uuid[8][64];
  uint8_t sim_ble_data[8][256];
  size_t sim_ble_len[8];
  /* Real OS descriptors */
  UartSlot uarts[MAX_UART_PORTS];
  I2cSlot i2cs[MAX_I2C_BUSES];
  SpiSlot spis[MAX_SPI_BUSES];
  TcpSlot tcps[MAX_TCP_RELAYS];
  GpioSlot gpios[MAX_GPIO_HANDLES];
  int next_tcp_handle;
} BridgeState;

static void state_init(BridgeState *st) {
  memset(st, 0, sizeof *st);
  st->max_duty = 0.85;
  st->next_tcp_handle = 1;
  snprintf(st->gpiochip, sizeof st->gpiochip, "/dev/gpiochip0");
  snprintf(st->pwmchip, sizeof st->pwmchip, "/sys/class/pwm/pwmchip0");
  for (int i = 0; i < MAX_UART_PORTS; i++) st->uarts[i].fd = -1;
  for (int i = 0; i < MAX_I2C_BUSES; i++) st->i2cs[i].fd = -1;
  for (int i = 0; i < MAX_SPI_BUSES; i++) st->spis[i].fd = -1;
  for (int i = 0; i < MAX_TCP_RELAYS; i++) st->tcps[i].fd = -1;
  for (int i = 0; i < MAX_GPIO_HANDLES; i++) st->gpios[i].fd = -1;
  /* Populate simulated MPU-6050 at 0x68 (WHO_AM_I = 0x68, az = 1g) */
  st->sim_i2c_present[0x68] = true;
  st->sim_i2c_regs[0x68][0x75] = 0x68;
  st->sim_i2c_regs[0x68][0x3B + 4] = 0x40;
  st->sim_i2c_regs[0x68][0x3B + 5] = 0x00;
  st->last_cmd_ms = now_ms_mono();
}

static void state_estop_all(BridgeState *st, const char *reason) {
  st->estop = true;
  snprintf(st->estop_reason, sizeof st->estop_reason, "%s", reason ? reason : "estop");
  for (int i = 0; i < MAX_PWM_CH; i++) st->sim_pwm[i] = 0.0;
  for (int i = 0; i < MAX_SIM_PINS; i++) st->sim_gpio[i] = false;
  /* Force real PWM sysfs channels to 0 and GPIO output lines low */
  for (int i = 0; i < MAX_GPIO_HANDLES; i++) {
    if (st->gpios[i].active && st->gpios[i].is_output && st->gpios[i].fd >= 0) {
#if HAVE_LINUX_HW && defined(GPIO_V2_LINE_SET_VALUES_IOCTL)
      struct gpio_v2_line_values lv;
      memset(&lv, 0, sizeof lv);
      lv.mask = 1ULL;
      lv.bits = 0ULL;
      (void)ioctl(st->gpios[i].fd, GPIO_V2_LINE_SET_VALUES_IOCTL, &lv);
#endif
    }
  }
  if (!st->sim_mode) {
    /* A bridge may manage more than eight PWM channels. */
    for (int ch = 0; ch < MAX_PWM_CH; ch++) {
      char path[256];
      snprintf(path, sizeof path, "%s/pwm%d/duty_cycle", st->pwmchip, ch);
      int fd = open(path, O_WRONLY);
      if (fd >= 0) {
        (void)write(fd, "0", 1);
        close(fd);
      }
    }
  }
}

static void state_cleanup(BridgeState *st) {
  state_estop_all(st, "bridge shutdown");
  for (int i = 0; i < MAX_UART_PORTS; i++) {
    if (st->uarts[i].fd >= 0) { close(st->uarts[i].fd); st->uarts[i].fd = -1; }
  }
  for (int i = 0; i < MAX_I2C_BUSES; i++) {
    if (st->i2cs[i].fd >= 0) { close(st->i2cs[i].fd); st->i2cs[i].fd = -1; }
  }
  for (int i = 0; i < MAX_SPI_BUSES; i++) {
    if (st->spis[i].fd >= 0) { close(st->spis[i].fd); st->spis[i].fd = -1; }
  }
  for (int i = 0; i < MAX_TCP_RELAYS; i++) {
    if (st->tcps[i].fd >= 0) { close(st->tcps[i].fd); st->tcps[i].fd = -1; }
  }
  for (int i = 0; i < MAX_GPIO_HANDLES; i++) {
    if (st->gpios[i].fd >= 0) { close(st->gpios[i].fd); st->gpios[i].fd = -1; }
  }
}

/* ---- Response formatters ---------------------------------------------- */

static void resp_ok_raw(SBuf *out, long long id, const char *result_json) {
  char hdr[96];
  snprintf(hdr, sizeof hdr, "{\"id\":%lld,\"ok\":true,\"result\":", id);
  sb_append(out, hdr);
  sb_append(out, result_json);
  sb_append(out, "}\n");
}

static void resp_err(SBuf *out, long long id, const char *cat, const char *msg) {
  char hdr[96];
  snprintf(hdr, sizeof hdr, "{\"id\":%lld,\"ok\":false,\"category\":", id);
  sb_append(out, hdr);
  sb_append_json_str(out, cat);
  sb_append(out, ",\"error\":");
  sb_append_json_str(out, msg);
  sb_append(out, "}\n");
}

/* ---- Device discovery helpers ----------------------------------------- */

static void append_dir_matches(SBuf *out, const char *dir, const char *prefix1, const char *prefix2) {
  DIR *d = opendir(dir);
  sb_append_char(out, '[');
  if (d) {
    struct dirent *e;
    bool first = true;
    while ((e = readdir(d)) != NULL) {
      if (e->d_name[0] == '.') continue;
      bool match = false;
      if (prefix1 && strncmp(e->d_name, prefix1, strlen(prefix1)) == 0) match = true;
      if (prefix2 && strncmp(e->d_name, prefix2, strlen(prefix2)) == 0) match = true;
      if (match) {
        if (!first) sb_append_char(out, ',');
        first = false;
        char full[512];
        snprintf(full, sizeof full, "%s/%s", dir, e->d_name);
        sb_append_json_str(out, full);
      }
    }
    closedir(d);
  }
  sb_append_char(out, ']');
}

static void append_wifi_ifaces(SBuf *out) {
  DIR *d = opendir("/sys/class/net");
  sb_append_char(out, '[');
  if (d) {
    struct dirent *e;
    bool first = true;
    while ((e = readdir(d)) != NULL) {
      if (e->d_name[0] == '.') continue;
      char wpath[512];
      snprintf(wpath, sizeof wpath, "/sys/class/net/%s/wireless", e->d_name);
      struct stat st;
      if (stat(wpath, &st) == 0) {
        if (!first) sb_append_char(out, ',');
        first = false;
        sb_append_json_str(out, e->d_name);
      }
    }
    closedir(d);
  }
  sb_append_char(out, ']');
}

static bool write_sysfs_str(const char *path, const char *val) {
  int fd = open(path, O_WRONLY);
  if (fd < 0) return false;
  size_t n = strlen(val);
  ssize_t w = write(fd, val, n);
  close(fd);
  return w == (ssize_t)n;
}

/* Bounded readiness wait used by the real transports. */
static int wait_fd_timeout(int fd, bool for_write, int timeout_ms) {
  fd_set fds;
  FD_ZERO(&fds);
  FD_SET(fd, &fds);
  struct timeval tv;
  tv.tv_sec = timeout_ms / 1000;
  tv.tv_usec = (timeout_ms % 1000) * 1000;
  int sr;
  do {
    sr = select(fd + 1, for_write ? NULL : &fds, for_write ? &fds : NULL, NULL, &tv);
  } while (sr < 0 && errno == EINTR);
  if (sr == 0) errno = ETIMEDOUT;
  return sr;
}

/* send(2) may write only a prefix. Never report a partial RPC as complete. */
static bool send_all(int fd, const char *data, size_t len) {
  size_t done = 0;
  while (done < len) {
    if (wait_fd_timeout(fd, true, 2000) <= 0) {
      if (errno == 0) errno = ETIMEDOUT;
      return false;
    }
    ssize_t n = send(fd, data + done, len - done, 0);
    if (n < 0) {
      if (errno == EINTR) continue;
      return false;
    }
    if (n == 0) { errno = EIO; return false; }
    done += (size_t)n;
  }
  return true;
}

/* UART descriptors are nonblocking; wait for writability and finish the
 * complete payload instead of silently returning a short write. */
static bool write_all_fd(int fd, const unsigned char *data, size_t len) {
  size_t done = 0;
  while (done < len) {
    ssize_t n = write(fd, data + done, len - done);
    if (n < 0) {
      if (errno == EINTR) continue;
      if (errno == EAGAIN || errno == EWOULDBLOCK) {
        if (wait_fd_timeout(fd, true, 2000) <= 0) { errno = ETIMEDOUT; return false; }
        continue;
      }
      return false;
    }
    if (n == 0) { errno = EIO; return false; }
    done += (size_t)n;
  }
  return true;
}

/* ---- Slot lookups ----------------------------------------------------- */

static UartSlot *find_uart(BridgeState *st, const char *path) {
  for (int i = 0; i < MAX_UART_PORTS; i++) {
    if (st->uarts[i].fd >= 0 && strcmp(st->uarts[i].path, path) == 0) return &st->uarts[i];
  }
  return NULL;
}

static I2cSlot *find_i2c(BridgeState *st, const char *path) {
  for (int i = 0; i < MAX_I2C_BUSES; i++) {
    if (st->i2cs[i].fd >= 0 && strcmp(st->i2cs[i].path, path) == 0) return &st->i2cs[i];
  }
  return NULL;
}

static SpiSlot *find_spi(BridgeState *st, const char *path) {
  for (int i = 0; i < MAX_SPI_BUSES; i++) {
    if (st->spis[i].fd >= 0 && strcmp(st->spis[i].path, path) == 0) return &st->spis[i];
  }
  return NULL;
}

static TcpSlot *find_tcp(BridgeState *st, long long handle) {
  for (int i = 0; i < MAX_TCP_RELAYS; i++) {
    if (st->tcps[i].fd >= 0 && st->tcps[i].handle == (int)handle) return &st->tcps[i];
  }
  return NULL;
}

static GpioSlot *find_gpio(BridgeState *st, int pin) {
  for (int i = 0; i < MAX_GPIO_HANDLES; i++) {
    if (st->gpios[i].active && st->gpios[i].pin == pin) return &st->gpios[i];
  }
  return NULL;
}

/* ---- Real TCP connect with timeout ------------------------------------ */

static int tcp_connect_timeout(const char *host, int port, int timeout_ms) {
  char pstr[16];
  snprintf(pstr, sizeof pstr, "%d", port);
  struct addrinfo hints, *res = NULL;
  memset(&hints, 0, sizeof hints);
  hints.ai_family = AF_UNSPEC;
  hints.ai_socktype = SOCK_STREAM;
  if (getaddrinfo(host, pstr, &hints, &res) != 0) return -1;
  int fd = -1;
  for (struct addrinfo *it = res; it; it = it->ai_next) {
    fd = socket(it->ai_family, it->ai_socktype, it->ai_protocol);
    if (fd < 0) continue;
    int fl = fcntl(fd, F_GETFL, 0);
    if (fl >= 0) (void)fcntl(fd, F_SETFL, fl | O_NONBLOCK);
    int r = connect(fd, it->ai_addr, it->ai_addrlen);
    if (r < 0 && errno == EINPROGRESS) {
      fd_set wf;
      FD_ZERO(&wf);
      FD_SET(fd, &wf);
      struct timeval tv;
      tv.tv_sec = timeout_ms / 1000;
      tv.tv_usec = (timeout_ms % 1000) * 1000;
      int sr = select(fd + 1, NULL, &wf, NULL, &tv);
      if (sr <= 0) { close(fd); fd = -1; continue; }
      int so_err = 0;
      socklen_t sl = sizeof so_err;
      if (getsockopt(fd, SOL_SOCKET, SO_ERROR, &so_err, &sl) != 0 || so_err != 0) {
        close(fd); fd = -1; continue;
      }
    } else if (r < 0) {
      close(fd); fd = -1; continue;
    }
    if (fl >= 0) (void)fcntl(fd, F_SETFL, fl);
    break;
  }
  freeaddrinfo(res);
  return fd;
}

/* ---- Capability advertisement ---------------------------------------- */

/* Capabilities describe implemented drivers/transports, not attached devices.
 * Discovery remains necessary before touching a particular /dev node. */
static const char *capability_json(bool sim_mode) {
  if (sim_mode) {
    return "{\"gpio\":true,\"gpio_edge_count\":true,\"pwm\":true,\"adc\":true,\"dac\":true,"
           "\"uart\":true,\"uart_hex\":true,\"i2c\":true,\"spi\":true,"
           "\"stepper\":true,\"hcsr04\":true,\"wifi_scan\":true,"
           "\"wifi_status\":true,\"wifi_connect\":true,\"wifi_disconnect\":true,"
           "\"ble_scan\":true,\"ble_connect\":true,\"ble_gatt\":true,"
           "\"ble_disconnect\":true,\"tcp\":true,\"discover\":true}";
  }
  return "{\"gpio\":true,\"gpio_edge_count\":false,\"pwm\":true,\"adc\":false,\"dac\":false,"
         "\"uart\":true,\"uart_hex\":true,\"i2c\":true,\"spi\":true,"
         "\"stepper\":false,\"hcsr04\":false,\"wifi_scan\":false,"
         "\"wifi_status\":false,\"wifi_connect\":false,\"wifi_disconnect\":false,"
         "\"ble_scan\":false,\"ble_connect\":false,\"ble_gatt\":false,"
         "\"ble_disconnect\":false,\"tcp\":true,\"discover\":true}";
}

/* ---- RPC dispatcher --------------------------------------------------- */

static void dispatch_rpc(BridgeState *st, const char *line, SBuf *out) {
  JVal *req = j_parse(line);
  if (!req || req->kind != J_OBJ) {
    j_free(req);
    resp_err(out, 0, "protocol", "invalid JSON request");
    return;
  }
  long long id = 0;
  (void)j_get_int(req, "id", &id);
  const char *op = j_get_str(req, "op");
  if (!op) {
    j_free(req);
    resp_err(out, id, "protocol", "missing op field");
    return;
  }
  const char *tok = j_get_str(req, "token");
  if (!ct_token_eq(st->token, tok)) {
    j_free(req);
    resp_err(out, id, "safety", "unauthorized token");
    return;
  }
  JVal *params = j_get(req, "params");
  st->last_cmd_ms = now_ms_mono();

  if (strcmp(op, "ping") == 0 || strcmp(op, "capabilities") == 0) {
    if (strcmp(op, "capabilities") == 0) {
      resp_ok_raw(out, id, capability_json(st->sim_mode));
    } else {
      char buf[2048];
      snprintf(buf, sizeof buf,
        "{\"ok\":true,\"protocol\":%d,\"backend\":%s,\"estop\":%s,\"max_duty\":%.4f,\"watchdog_ms\":%lld,\"capabilities\":%s}",
        BRIDGE_PROTOCOL_VERSION,
        st->sim_mode ? "\"sim\"" : "\"host-linux\"",
        st->estop ? "true" : "false",
        st->max_duty,
        st->watchdog_ms,
        capability_json(st->sim_mode));
      resp_ok_raw(out, id, buf);
    }
  } else if (strcmp(op, "estop") == 0) {
    const char *reason = j_get_str(params, "reason");
    state_estop_all(st, reason ? reason : "rpc estop");
    resp_ok_raw(out, id, "true");
  } else if (strcmp(op, "estop.reset") == 0) {
    bool confirm = false;
    (void)j_get_bool(params, "confirm", &confirm);
    if (!confirm) {
      resp_err(out, id, "safety", "estop.reset requires confirm=true");
    } else {
      st->estop = false;
      st->estop_reason[0] = '\0';
      st->last_cmd_ms = now_ms_mono();
      resp_ok_raw(out, id, "true");
    }
  } else if (strcmp(op, "discover") == 0) {
    SBuf d;
    sb_init(&d);
    sb_append(&d, "{\"backend\":");
    sb_append_json_str(&d, st->sim_mode ? "sim" : "host-linux");
    sb_append(&d, ",\"serial_ports\":");
    append_dir_matches(&d, "/dev", "ttyUSB", "ttyACM");
    sb_append(&d, ",\"i2c_buses\":");
    append_dir_matches(&d, "/dev", "i2c-", NULL);
    sb_append(&d, ",\"spi_devices\":");
    append_dir_matches(&d, "/dev", "spidev", NULL);
    sb_append(&d, ",\"gpio_chips\":");
    append_dir_matches(&d, "/dev", "gpiochip", NULL);
    sb_append(&d, ",\"pwm_chips\":");
    append_dir_matches(&d, "/sys/class/pwm", "pwmchip", NULL);
    sb_append(&d, ",\"wifi_interfaces\":");
    append_wifi_ifaces(&d);
    sb_append(&d, ",\"bluetooth_adapters\":");
    append_dir_matches(&d, "/sys/class/bluetooth", "hci", NULL);
    sb_append_char(&d, '}');
    resp_ok_raw(out, id, d.data ? d.data : "{}");
    sb_free(&d);
  } else if (strcmp(op, "gpio.mode") == 0) {
    long long pin = -1;
    const char *mode = j_get_str(params, "mode");
    bool valid_mode = mode && (strcmp(mode, "input") == 0 ||
      strcmp(mode, "input_pullup") == 0 || strcmp(mode, "input_pulldown") == 0 ||
      strcmp(mode, "output") == 0);
    if (!j_get_int(params, "pin", &pin) || pin < 0 || pin >= MAX_SIM_PINS || !valid_mode) {
      resp_err(out, id, "validation", "gpio.mode requires valid pin and mode");
    } else if (!st->sim_mode && strcmp(mode, "input") != 0 && strcmp(mode, "output") != 0) {
      resp_err(out, id, "unsupported", "Linux GPIO bias modes require a GPIO v2 bias-capable driver update");
    } else if (st->sim_mode) {
      resp_ok_raw(out, id, "true");
    } else {
#if HAVE_LINUX_HW && defined(GPIO_V2_GET_LINE_IOCTL)
      int cfd = open(st->gpiochip, O_RDONLY);
      if (cfd < 0) {
        resp_err(out, id, "hardware", "cannot open gpiochip device (check permissions)");
      } else {
        GpioSlot *slot = find_gpio(st, (int)pin);
        if (slot && slot->fd >= 0) { close(slot->fd); slot->fd = -1; slot->active = false; }
        if (!slot) {
          for (int i = 0; i < MAX_GPIO_HANDLES; i++) {
            if (!st->gpios[i].active) { slot = &st->gpios[i]; break; }
          }
        }
        if (!slot) {
          close(cfd);
          resp_err(out, id, "limit", "GPIO handle table full");
        } else {
          struct gpio_v2_line_request rq;
          memset(&rq, 0, sizeof rq);
          rq.offsets[0] = (uint32_t)pin;
          rq.num_lines = 1;
          snprintf(rq.consumer, sizeof rq.consumer, "pooria-robotics");
          rq.config.flags = (strcmp(mode, "output") == 0)
            ? GPIO_V2_LINE_FLAG_OUTPUT : GPIO_V2_LINE_FLAG_INPUT;
          if (ioctl(cfd, GPIO_V2_GET_LINE_IOCTL, &rq) < 0) {
            close(cfd);
            resp_err(out, id, "hardware", strerror(errno));
          } else {
            close(cfd);
            slot->active = true;
            slot->pin = (int)pin;
            slot->fd = rq.fd;
            slot->is_output = (strcmp(mode, "output") == 0);
            resp_ok_raw(out, id, "true");
          }
        }
      }
#else
      resp_err(out, id, "unsupported", "Linux GPIO v2 chardev unavailable on this host");
#endif
    }
  } else if (strcmp(op, "gpio.write") == 0) {
    long long pin = -1;
    bool val = false;
    if (!j_get_int(params, "pin", &pin) || pin < 0 || pin >= MAX_SIM_PINS || !j_get_bool(params, "value", &val)) {
      resp_err(out, id, "validation", "gpio.write requires valid pin and bool value");
    } else if (st->estop && val) {
      resp_err(out, id, "estop", "high output blocked while E-stop is latched");
    } else if (st->sim_mode) {
      if (st->sim_gpio[pin] != val) st->sim_edge[pin]++;
      st->sim_gpio[pin] = val;
      resp_ok_raw(out, id, "true");
    } else {
#if HAVE_LINUX_HW && defined(GPIO_V2_LINE_SET_VALUES_IOCTL)
      GpioSlot *slot = find_gpio(st, (int)pin);
      if (!slot || slot->fd < 0 || !slot->is_output) {
        resp_err(out, id, "hardware", "GPIO pin not opened for output");
      } else {
        struct gpio_v2_line_values lv;
        memset(&lv, 0, sizeof lv);
        lv.mask = 1ULL;
        lv.bits = val ? 1ULL : 0ULL;
        if (ioctl(slot->fd, GPIO_V2_LINE_SET_VALUES_IOCTL, &lv) < 0) {
          resp_err(out, id, "hardware", strerror(errno));
        } else {
          resp_ok_raw(out, id, "true");
        }
      }
#else
      resp_err(out, id, "unsupported", "Linux GPIO v2 chardev unavailable on this host");
#endif
    }
  } else if (strcmp(op, "gpio.read") == 0) {
    long long pin = -1;
    if (!j_get_int(params, "pin", &pin) || pin < 0 || pin >= MAX_SIM_PINS) {
      resp_err(out, id, "validation", "gpio.read requires valid pin");
    } else if (st->sim_mode) {
      resp_ok_raw(out, id, st->sim_gpio[pin] ? "true" : "false");
    } else {
#if HAVE_LINUX_HW && defined(GPIO_V2_LINE_GET_VALUES_IOCTL)
      GpioSlot *slot = find_gpio(st, (int)pin);
      if (!slot || slot->fd < 0) {
        resp_err(out, id, "hardware", "GPIO pin not opened");
      } else {
        struct gpio_v2_line_values lv;
        memset(&lv, 0, sizeof lv);
        lv.mask = 1ULL;
        if (ioctl(slot->fd, GPIO_V2_LINE_GET_VALUES_IOCTL, &lv) < 0) {
          resp_err(out, id, "hardware", strerror(errno));
        } else {
          resp_ok_raw(out, id, (lv.bits & 1ULL) ? "true" : "false");
        }
      }
#else
      resp_err(out, id, "unsupported", "Linux GPIO v2 chardev unavailable on this host");
#endif
    }
  } else if (strcmp(op, "gpio.edge_count") == 0) {
    long long pin = -1;
    if (!j_get_int(params, "pin", &pin) || pin < 0 || pin >= MAX_SIM_PINS) {
      resp_err(out, id, "validation", "gpio.edge_count requires a valid pin");
    } else if (!st->sim_mode) {
      resp_err(out, id, "unsupported", "GPIO edge counting requires a GPIO event/edge driver; polled reads are not edge counts");
    } else {
      char nb[32];
      snprintf(nb, sizeof nb, "%d", st->sim_edge[pin]);
      resp_ok_raw(out, id, nb);
    }
  } else if (strcmp(op, "pwm.open") == 0) {
    long long pin = -1, freq = 0;
    if (!j_get_int(params, "pin", &pin) || pin < 0 || pin >= MAX_PWM_CH ||
        !j_get_int(params, "freq_hz", &freq) || freq < 1) {
      resp_err(out, id, "validation", "pwm.open requires valid pin and freq_hz");
    } else if (st->sim_mode) {
      st->sim_pwm_freq[pin] = (int)freq;
      st->sim_pwm[pin] = 0.0;
      resp_ok_raw(out, id, "true");
    } else {
      char pbuf[256], vbuf[64];
      long long period_ns = 1000000000LL / freq;
      snprintf(pbuf, sizeof pbuf, "%s/export", st->pwmchip);
      snprintf(vbuf, sizeof vbuf, "%lld", pin);
      (void)write_sysfs_str(pbuf, vbuf);
      snprintf(pbuf, sizeof pbuf, "%s/pwm%lld/period", st->pwmchip, pin);
      snprintf(vbuf, sizeof vbuf, "%lld", period_ns);
      if (!write_sysfs_str(pbuf, vbuf)) {
        resp_err(out, id, "hardware", "failed writing sysfs PWM period (check pwmchip/permissions)");
      } else {
        st->sim_pwm_freq[pin] = (int)freq;
        snprintf(pbuf, sizeof pbuf, "%s/pwm%lld/duty_cycle", st->pwmchip, pin);
        (void)write_sysfs_str(pbuf, "0");
        snprintf(pbuf, sizeof pbuf, "%s/pwm%lld/enable", st->pwmchip, pin);
        (void)write_sysfs_str(pbuf, "1");
        resp_ok_raw(out, id, "true");
      }
    }
  } else if (strcmp(op, "pwm.duty") == 0) {
    long long pin = -1;
    double duty = 0.0;
    if (!j_get_int(params, "pin", &pin) || pin < 0 || pin >= MAX_PWM_CH ||
        !j_get_num(params, "duty", &duty) || !isfinite(duty)) {
      resp_err(out, id, "validation", "pwm.duty requires valid pin and finite duty");
    } else {
      double clamped = clamp_duty_safe(duty, st->max_duty, st->estop);
      if (st->sim_mode) {
        st->sim_pwm[pin] = clamped;
        char numbuf[64];
        snprintf(numbuf, sizeof numbuf, "%.6f", clamped);
        resp_ok_raw(out, id, numbuf);
      } else {
        int freq = st->sim_pwm_freq[pin] > 0 ? st->sim_pwm_freq[pin] : 50;
        long long period_ns = 1000000000LL / freq;
        long long duty_ns = (long long)llround(clamped * (double)period_ns);
        char pbuf[256], vbuf[64];
        snprintf(pbuf, sizeof pbuf, "%s/pwm%lld/duty_cycle", st->pwmchip, pin);
        snprintf(vbuf, sizeof vbuf, "%lld", duty_ns);
        if (!write_sysfs_str(pbuf, vbuf)) {
          resp_err(out, id, "hardware", "failed writing sysfs PWM duty_cycle");
        } else {
          char numbuf[64];
          snprintf(numbuf, sizeof numbuf, "%.6f", clamped);
          resp_ok_raw(out, id, numbuf);
        }
      }
    }
  } else if (strcmp(op, "analog.read") == 0) {
    long long pin = -1;
    if (!j_get_int(params, "pin", &pin) || pin < 0 || pin >= MAX_SIM_PINS) {
      resp_err(out, id, "validation", "invalid analog pin");
    } else if (st->sim_mode) {
      char numbuf[64];
      snprintf(numbuf, sizeof numbuf, "%.6f", st->sim_analog[pin]);
      resp_ok_raw(out, id, numbuf);
    } else {
      resp_err(out, id, "unsupported", "generic Linux host has no onboard ADC; attach external I2C/SPI ADC or MCU bridge");
    }
  } else if (strcmp(op, "analog.write") == 0) {
    long long pin = -1;
    double val = 0.0;
    if (!j_get_int(params, "pin", &pin) || pin < 0 || pin >= MAX_SIM_PINS || !j_get_num(params, "value", &val)) {
      resp_err(out, id, "validation", "invalid analog.write params");
    } else if (st->sim_mode) {
      st->sim_analog[pin] = clamp_duty_safe(val, 1.0, st->estop);
      resp_ok_raw(out, id, "true");
    } else {
      resp_err(out, id, "unsupported", "generic Linux host has no onboard DAC");
    }
  } else if (strcmp(op, "uart.open") == 0) {
    const char *path = j_get_str(params, "path");
    long long baud = 115200;
    (void)j_get_int(params, "baud", &baud);
    speed_t sp = baud_to_termios(baud);
    if (!validate_dev_path(path, "uart")) {
      resp_err(out, id, "validation", "disallowed UART path (must be /dev/tty* or /dev/pts/*)");
    } else if (sp == 0) {
      resp_err(out, id, "validation", "unsupported baud rate");
    } else if (st->sim_mode && strncmp(path, "/dev/pts/", 9) != 0) {
      resp_ok_raw(out, id, "true");
    } else {
      UartSlot *existing = find_uart(st, path);
      if (existing) { close(existing->fd); existing->fd = -1; }
      UartSlot *slot = NULL;
      for (int i = 0; i < MAX_UART_PORTS; i++) {
        if (st->uarts[i].fd < 0) { slot = &st->uarts[i]; break; }
      }
      if (!slot) {
        resp_err(out, id, "limit", "UART slot table full");
      } else {
        int fd = open(path, O_RDWR | O_NOCTTY | O_NONBLOCK);
        if (fd < 0) {
          resp_err(out, id, "hardware", strerror(errno));
        } else {
          struct termios tio;
          if (tcgetattr(fd, &tio) < 0) {
            close(fd);
            resp_err(out, id, "hardware", "tcgetattr failed; not a configurable serial port");
          } else {
            tio.c_iflag &= (tcflag_t)~(IGNBRK | BRKINT | PARMRK | ISTRIP | INLCR | IGNCR | ICRNL | IXON | IXOFF | IXANY);
            tio.c_oflag &= (tcflag_t)~OPOST;
            tio.c_lflag &= (tcflag_t)~(ECHO | ECHONL | ICANON | ISIG | IEXTEN);
            tio.c_cflag &= (tcflag_t)~(CSIZE | PARENB | CSTOPB);
            tio.c_cflag |= (tcflag_t)(CS8 | CREAD | CLOCAL);
            tio.c_cc[VMIN] = 0;
            tio.c_cc[VTIME] = 0;
            cfsetispeed(&tio, sp);
            cfsetospeed(&tio, sp);
            if (tcsetattr(fd, TCSANOW, &tio) < 0) {
              close(fd);
              resp_err(out, id, "hardware", "tcsetattr failed; UART was not configured");
            } else {
              snprintf(slot->path, sizeof slot->path, "%s", path);
              slot->fd = fd;
              slot->baud = baud;
              resp_ok_raw(out, id, "true");
            }
          }
        }
      }
    }
  } else if (strcmp(op, "uart.write_hex") == 0) {
    const char *path = j_get_str(params, "path");
    const char *hex = j_get_str(params, "hex");
    if (!validate_dev_path(path, "uart") || !hex) {
      resp_err(out, id, "validation", "uart.write_hex requires a valid path and hex payload");
    } else {
      size_t bn = 0;
      unsigned char *raw = hex_decode_bytes(hex, &bn);
      if (!raw) {
        resp_err(out, id, "validation", "invalid UART hex payload");
      } else if (st->sim_mode && strncmp(path, "/dev/pts/", 9) != 0) {
        if (st->sim_uart_len + bn >= sizeof st->sim_uart_buf) {
          free(raw);
          resp_err(out, id, "limit", "simulated UART buffer full");
        } else {
          memcpy(st->sim_uart_buf + st->sim_uart_len, raw, bn);
          st->sim_uart_len += bn;
          st->sim_uart_buf[st->sim_uart_len] = '\0';
          free(raw);
          char nb[32]; snprintf(nb, sizeof nb, "%zu", bn);
          resp_ok_raw(out, id, nb);
        }
      } else {
        UartSlot *slot = find_uart(st, path);
        if (!slot) {
          free(raw);
          resp_err(out, id, "bus", "UART port not open");
        } else if (!write_all_fd(slot->fd, raw, bn)) {
          int saved = errno;
          free(raw);
          resp_err(out, id, "bus", strerror(saved));
        } else {
          free(raw);
          char nb[32]; snprintf(nb, sizeof nb, "%zu", bn);
          resp_ok_raw(out, id, nb);
        }
      }
    }
  } else if (strcmp(op, "uart.write") == 0) {
    const char *path = j_get_str(params, "path");
    const char *data = j_get_str(params, "data");
    if (!validate_dev_path(path, "uart") || !data) {
      resp_err(out, id, "validation", "uart.write requires valid path and data");
    } else if (st->sim_mode && strncmp(path, "/dev/pts/", 9) != 0) {
      size_t n = strlen(data);
      if (st->sim_uart_len + n >= sizeof st->sim_uart_buf) {
        resp_err(out, id, "limit", "simulated UART TX buffer full");
      } else {
        memcpy(st->sim_uart_buf + st->sim_uart_len, data, n);
        st->sim_uart_len += n;
        st->sim_uart_buf[st->sim_uart_len] = '\0';
        char numbuf[32];
        snprintf(numbuf, sizeof numbuf, "%zu", n);
        resp_ok_raw(out, id, numbuf);
      }
    } else {
      UartSlot *slot = find_uart(st, path);
      if (!slot) {
        resp_err(out, id, "bus", "UART port not open");
      } else {
        size_t n = strlen(data);
        if (!write_all_fd(slot->fd, (const unsigned char *)data, n)) {
          resp_err(out, id, "bus", strerror(errno));
        } else {
          char numbuf[32];
          snprintf(numbuf, sizeof numbuf, "%zu", n);
          resp_ok_raw(out, id, numbuf);
        }
      }
    }
  } else if (strcmp(op, "uart.read_hex") == 0) {
    const char *path = j_get_str(params, "path");
    long long max_b = 256, timeout_ms = 200;
    (void)j_get_int(params, "max_bytes", &max_b);
    (void)j_get_int(params, "timeout_ms", &timeout_ms);
    if (!validate_dev_path(path, "uart") || max_b < 1 || max_b > 8192 || timeout_ms < 0 || timeout_ms > 10000) {
      resp_err(out, id, "validation", "invalid uart.read_hex params");
    } else if (st->sim_mode && strncmp(path, "/dev/pts/", 9) != 0) {
      size_t take = st->sim_uart_len < (size_t)max_b ? st->sim_uart_len : (size_t)max_b;
      char *hex = hex_encode_bytes((const unsigned char *)st->sim_uart_buf, take);
      if (!hex) {
        resp_err(out, id, "hardware", "oom");
      } else {
        memmove(st->sim_uart_buf, st->sim_uart_buf + take, st->sim_uart_len - take);
        st->sim_uart_len -= take;
        st->sim_uart_buf[st->sim_uart_len] = '\0';
        SBuf s; sb_init(&s); sb_append_json_str(&s, hex);
        resp_ok_raw(out, id, s.data ? s.data : "\"\"");
        sb_free(&s);
        free(hex);
      }
    } else {
      UartSlot *slot = find_uart(st, path);
      if (!slot) {
        resp_err(out, id, "bus", "UART port not open");
      } else {
        int sr = wait_fd_timeout(slot->fd, false, (int)timeout_ms);
        if (sr < 0) {
          resp_err(out, id, "bus", strerror(errno));
        } else if (sr == 0) {
          resp_ok_raw(out, id, "\"\"");
        } else {
          unsigned char *buf = malloc((size_t)max_b);
          if (!buf) {
            resp_err(out, id, "hardware", "oom");
          } else {
            ssize_t r = read(slot->fd, buf, (size_t)max_b);
            if (r < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
              free(buf);
              resp_ok_raw(out, id, "\"\"");
            } else if (r < 0) {
              int saved = errno;
              free(buf);
              resp_err(out, id, "bus", strerror(saved));
            } else {
              char *hex = hex_encode_bytes(buf, (size_t)r);
              free(buf);
              if (!hex) resp_err(out, id, "hardware", "oom");
              else {
                SBuf s; sb_init(&s); sb_append_json_str(&s, hex);
                resp_ok_raw(out, id, s.data ? s.data : "\"\"");
                sb_free(&s);
                free(hex);
              }
            }
          }
        }
      }
    }
  } else if (strcmp(op, "uart.read") == 0) {
    const char *path = j_get_str(params, "path");
    long long max_b = 256, timeout_ms = 200;
    (void)j_get_int(params, "max_bytes", &max_b);
    (void)j_get_int(params, "timeout_ms", &timeout_ms);
    if (!validate_dev_path(path, "uart") || max_b < 1 || max_b > 65536 || timeout_ms < 0 || timeout_ms > 10000) {
      resp_err(out, id, "validation", "invalid uart.read params");
    } else if (st->sim_mode && strncmp(path, "/dev/pts/", 9) != 0) {
      size_t take = st->sim_uart_len < (size_t)max_b ? st->sim_uart_len : (size_t)max_b;
      char *tmp = malloc(take + 1);
      if (!tmp) { resp_err(out, id, "hardware", "oom"); }
      else {
        memcpy(tmp, st->sim_uart_buf, take);
        tmp[take] = '\0';
        memmove(st->sim_uart_buf, st->sim_uart_buf + take, st->sim_uart_len - take);
        st->sim_uart_len -= take;
        st->sim_uart_buf[st->sim_uart_len] = '\0';
        SBuf s; sb_init(&s); sb_append_json_str(&s, tmp);
        resp_ok_raw(out, id, s.data ? s.data : "\"\"");
        sb_free(&s);
        free(tmp);
      }
    } else {
      UartSlot *slot = find_uart(st, path);
      if (!slot) {
        resp_err(out, id, "bus", "UART port not open");
      } else {
        if (timeout_ms < 0) timeout_ms = 0;
        if (timeout_ms > 10000) timeout_ms = 10000;
        int sr = wait_fd_timeout(slot->fd, false, (int)timeout_ms);
        if (sr < 0) {
          resp_err(out, id, "bus", strerror(errno));
        } else if (sr == 0) {
          resp_ok_raw(out, id, "\"\"");
        } else {
          char *buf = malloc((size_t)max_b + 1);
          if (!buf) { resp_err(out, id, "hardware", "oom"); }
          else {
            ssize_t r = read(slot->fd, buf, (size_t)max_b);
            if (r < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
              free(buf);
              resp_ok_raw(out, id, "\"\"");
            } else if (r < 0) {
              int saved = errno;
              free(buf);
              resp_err(out, id, "bus", strerror(saved));
            } else {
              buf[r] = '\0';
              SBuf s; sb_init(&s); sb_append_json_str(&s, buf);
              resp_ok_raw(out, id, s.data ? s.data : "\"\"");
              sb_free(&s);
              free(buf);
            }
          }
        }
      }
    }
  } else if (strcmp(op, "uart.close") == 0) {
    const char *path = j_get_str(params, "path");
    if (path) {
      UartSlot *slot = find_uart(st, path);
      if (slot) { close(slot->fd); slot->fd = -1; }
    }
    resp_ok_raw(out, id, "true");
  } else if (strcmp(op, "i2c.open") == 0) {
    const char *path = j_get_str(params, "path");
    if (!validate_dev_path(path, "i2c")) {
      resp_err(out, id, "validation", "disallowed I2C path");
    } else if (st->sim_mode) {
      resp_ok_raw(out, id, "true");
    } else {
#if HAVE_LINUX_HW
      I2cSlot *slot = find_i2c(st, path);
      if (!slot) {
        for (int i = 0; i < MAX_I2C_BUSES; i++) {
          if (st->i2cs[i].fd < 0) { slot = &st->i2cs[i]; break; }
        }
      }
      if (!slot) { resp_err(out, id, "limit", "I2C slot table full"); }
      else {
        int fd = open(path, O_RDWR);
        if (fd < 0) resp_err(out, id, "hardware", strerror(errno));
        else {
          if (slot->fd >= 0) close(slot->fd);
          snprintf(slot->path, sizeof slot->path, "%s", path);
          slot->fd = fd;
          resp_ok_raw(out, id, "true");
        }
      }
#else
      resp_err(out, id, "unsupported", "Linux i2c-dev unavailable");
#endif
    }
  } else if (strcmp(op, "i2c.scan") == 0) {
    const char *path = j_get_str(params, "path");
    if (!validate_dev_path(path, "i2c")) {
      resp_err(out, id, "validation", "disallowed I2C path");
    } else if (st->sim_mode) {
      SBuf arr; sb_init(&arr); sb_append_char(&arr, '[');
      bool first = true;
      for (int a = 0; a < 128; a++) {
        if (st->sim_i2c_present[a]) {
          if (!first) sb_append_char(&arr, ',');
          first = false;
          char nb[16]; snprintf(nb, sizeof nb, "%d", a);
          sb_append(&arr, nb);
        }
      }
      sb_append_char(&arr, ']');
      resp_ok_raw(out, id, arr.data ? arr.data : "[]");
      sb_free(&arr);
    } else {
#if HAVE_LINUX_HW
      I2cSlot *slot = find_i2c(st, path);
      if (!slot) resp_err(out, id, "bus", "I2C bus not open");
      else {
        SBuf arr; sb_init(&arr); sb_append_char(&arr, '[');
        bool first = true;
        for (int a = 0x03; a <= 0x77; a++) {
          if (ioctl(slot->fd, I2C_SLAVE, a) == 0) {
            uint8_t dummy = 0;
            if (read(slot->fd, &dummy, 1) == 1) {
              if (!first) sb_append_char(&arr, ',');
              first = false;
              char nb[16]; snprintf(nb, sizeof nb, "%d", a);
              sb_append(&arr, nb);
            }
          }
        }
        sb_append_char(&arr, ']');
        resp_ok_raw(out, id, arr.data ? arr.data : "[]");
        sb_free(&arr);
      }
#else
      resp_err(out, id, "unsupported", "Linux i2c-dev unavailable");
#endif
    }
  } else if (strcmp(op, "i2c.write_reg") == 0) {
    const char *path = j_get_str(params, "path");
    long long addr = -1, reg = -1, val = -1;
    if (!validate_dev_path(path, "i2c") || !j_get_int(params, "addr", &addr) ||
        !j_get_int(params, "reg", &reg) || !j_get_int(params, "value", &val) ||
        addr < 0 || addr > 127 || reg < 0 || reg > 255 || val < 0 || val > 255) {
      resp_err(out, id, "validation", "invalid i2c.write_reg params");
    } else if (st->sim_mode) {
      if (!st->sim_i2c_present[addr]) resp_err(out, id, "bus", "I2C NACK");
      else { st->sim_i2c_regs[addr][reg] = (uint8_t)val; resp_ok_raw(out, id, "true"); }
    } else {
#if HAVE_LINUX_HW
      I2cSlot *slot = find_i2c(st, path);
      if (!slot) resp_err(out, id, "bus", "I2C bus not open");
      else if (ioctl(slot->fd, I2C_SLAVE, (int)addr) < 0) resp_err(out, id, "bus", strerror(errno));
      else {
        uint8_t buf[2] = { (uint8_t)reg, (uint8_t)val };
        if (write(slot->fd, buf, 2) != 2) resp_err(out, id, "bus", strerror(errno));
        else resp_ok_raw(out, id, "true");
      }
#else
      resp_err(out, id, "unsupported", "Linux i2c-dev unavailable");
#endif
    }
  } else if (strcmp(op, "i2c.read_reg") == 0) {
    const char *path = j_get_str(params, "path");
    long long addr = -1, reg = -1;
    if (!validate_dev_path(path, "i2c") || !j_get_int(params, "addr", &addr) ||
        !j_get_int(params, "reg", &reg) || addr < 0 || addr > 127 || reg < 0 || reg > 255) {
      resp_err(out, id, "validation", "invalid i2c.read_reg params");
    } else if (st->sim_mode) {
      if (!st->sim_i2c_present[addr]) resp_err(out, id, "bus", "I2C NACK");
      else {
        char nb[16]; snprintf(nb, sizeof nb, "%u", (unsigned)st->sim_i2c_regs[addr][reg]);
        resp_ok_raw(out, id, nb);
      }
    } else {
#if HAVE_LINUX_HW
      I2cSlot *slot = find_i2c(st, path);
      if (!slot) resp_err(out, id, "bus", "I2C bus not open");
      else if (ioctl(slot->fd, I2C_SLAVE, (int)addr) < 0) resp_err(out, id, "bus", strerror(errno));
      else {
        uint8_t r = (uint8_t)reg, v = 0;
        if (write(slot->fd, &r, 1) != 1 || read(slot->fd, &v, 1) != 1)
          resp_err(out, id, "bus", strerror(errno));
        else {
          char nb[16]; snprintf(nb, sizeof nb, "%u", (unsigned)v);
          resp_ok_raw(out, id, nb);
        }
      }
#else
      resp_err(out, id, "unsupported", "Linux i2c-dev unavailable");
#endif
    }
  } else if (strcmp(op, "i2c.read_block") == 0) {
    const char *path = j_get_str(params, "path");
    long long addr = -1, reg = -1, cnt = 0;
    if (!validate_dev_path(path, "i2c") || !j_get_int(params, "addr", &addr) ||
        !j_get_int(params, "reg", &reg) || !j_get_int(params, "count", &cnt) ||
        addr < 0 || addr > 127 || reg < 0 || reg > 255 || cnt < 1 || cnt > 64) {
      resp_err(out, id, "validation", "invalid i2c.read_block params");
    } else if (st->sim_mode) {
      if (!st->sim_i2c_present[addr]) resp_err(out, id, "bus", "I2C NACK");
      else {
        SBuf arr; sb_init(&arr); sb_append_char(&arr, '[');
        for (long long i = 0; i < cnt; i++) {
          if (i) sb_append_char(&arr, ',');
          char nb[16]; snprintf(nb, sizeof nb, "%u", (unsigned)st->sim_i2c_regs[addr][(reg + i) % 256]);
          sb_append(&arr, nb);
        }
        sb_append_char(&arr, ']');
        resp_ok_raw(out, id, arr.data ? arr.data : "[]");
        sb_free(&arr);
      }
    } else {
#if HAVE_LINUX_HW
      I2cSlot *slot = find_i2c(st, path);
      if (!slot) resp_err(out, id, "bus", "I2C bus not open");
      else if (ioctl(slot->fd, I2C_SLAVE, (int)addr) < 0) resp_err(out, id, "bus", strerror(errno));
      else {
        uint8_t r = (uint8_t)reg, buf[64];
        if (write(slot->fd, &r, 1) != 1 || read(slot->fd, buf, (size_t)cnt) != (ssize_t)cnt)
          resp_err(out, id, "bus", strerror(errno));
        else {
          SBuf arr; sb_init(&arr); sb_append_char(&arr, '[');
          for (long long i = 0; i < cnt; i++) {
            if (i) sb_append_char(&arr, ',');
            char nb[16]; snprintf(nb, sizeof nb, "%u", (unsigned)buf[i]);
            sb_append(&arr, nb);
          }
          sb_append_char(&arr, ']');
          resp_ok_raw(out, id, arr.data ? arr.data : "[]");
          sb_free(&arr);
        }
      }
#else
      resp_err(out, id, "unsupported", "Linux i2c-dev unavailable");
#endif
    }
  } else if (strcmp(op, "spi.open") == 0) {
    const char *path = j_get_str(params, "path");
    long long speed = 1000000, mode = 0;
    (void)j_get_int(params, "speed_hz", &speed);
    (void)j_get_int(params, "mode", &mode);
    if (!validate_dev_path(path, "spi") || mode < 0 || mode > 3) {
      resp_err(out, id, "validation", "invalid spi.open params");
    } else if (st->sim_mode) {
      resp_ok_raw(out, id, "true");
    } else {
#if HAVE_LINUX_HW
      SpiSlot *slot = find_spi(st, path);
      if (!slot) {
        for (int i = 0; i < MAX_SPI_BUSES; i++) {
          if (st->spis[i].fd < 0) { slot = &st->spis[i]; break; }
        }
      }
      if (!slot) resp_err(out, id, "limit", "SPI slot table full");
      else {
        int fd = open(path, O_RDWR);
        if (fd < 0) resp_err(out, id, "hardware", strerror(errno));
        else {
          uint8_t m = (uint8_t)mode;
          uint32_t sp = (uint32_t)speed;
          (void)ioctl(fd, SPI_IOC_WR_MODE, &m);
          (void)ioctl(fd, SPI_IOC_WR_MAX_SPEED_HZ, &sp);
          if (slot->fd >= 0) close(slot->fd);
          snprintf(slot->path, sizeof slot->path, "%s", path);
          slot->fd = fd; slot->speed = sp; slot->mode = m;
          resp_ok_raw(out, id, "true");
        }
      }
#else
      resp_err(out, id, "unsupported", "Linux spidev unavailable");
#endif
    }
  } else if (strcmp(op, "spi.transfer") == 0) {
    const char *path = j_get_str(params, "path");
    JVal *tx = j_get(params, "tx");
    if (!validate_dev_path(path, "spi") || !tx || tx->kind != J_ARR || tx->arr_len < 1 || tx->arr_len > 4096) {
      resp_err(out, id, "validation", "invalid spi.transfer params");
    } else if (st->sim_mode) {
      /* Simulated loopback */
      SBuf arr; sb_init(&arr); sb_append_char(&arr, '[');
      for (size_t i = 0; i < tx->arr_len; i++) {
        if (i) sb_append_char(&arr, ',');
        char nb[16]; snprintf(nb, sizeof nb, "%lld", tx->items[i]->is_int ? tx->items[i]->i : 0LL);
        sb_append(&arr, nb);
      }
      sb_append_char(&arr, ']');
      resp_ok_raw(out, id, arr.data ? arr.data : "[]");
      sb_free(&arr);
    } else {
#if HAVE_LINUX_HW
      SpiSlot *slot = find_spi(st, path);
      if (!slot) resp_err(out, id, "bus", "SPI bus not open");
      else {
        uint8_t *tbuf = calloc(tx->arr_len, 1);
        uint8_t *rbuf = calloc(tx->arr_len, 1);
        if (!tbuf || !rbuf) { free(tbuf); free(rbuf); resp_err(out, id, "hardware", "oom"); }
        else {
          for (size_t i = 0; i < tx->arr_len; i++) tbuf[i] = (uint8_t)(tx->items[i]->i & 0xFF);
          struct spi_ioc_transfer tr;
          memset(&tr, 0, sizeof tr);
          tr.tx_buf = (uintptr_t)tbuf;
          tr.rx_buf = (uintptr_t)rbuf;
          tr.len = (uint32_t)tx->arr_len;
          tr.speed_hz = slot->speed;
          tr.bits_per_word = 8;
          if (ioctl(slot->fd, SPI_IOC_MESSAGE(1), &tr) < 1) {
            resp_err(out, id, "bus", strerror(errno));
          } else {
            SBuf arr; sb_init(&arr); sb_append_char(&arr, '[');
            for (size_t i = 0; i < tx->arr_len; i++) {
              if (i) sb_append_char(&arr, ',');
              char nb[16]; snprintf(nb, sizeof nb, "%u", (unsigned)rbuf[i]);
              sb_append(&arr, nb);
            }
            sb_append_char(&arr, ']');
            resp_ok_raw(out, id, arr.data ? arr.data : "[]");
            sb_free(&arr);
          }
          free(tbuf); free(rbuf);
        }
      }
#else
      resp_err(out, id, "unsupported", "Linux spidev unavailable");
#endif
    }
  } else if (strcmp(op, "tcp.open") == 0) {
    const char *host = j_get_str(params, "host");
    long long port = 0, tmo = 2000;
    (void)j_get_int(params, "port", &port);
    (void)j_get_int(params, "timeout_ms", &tmo);
    if (!host || port < 1 || port > 65535) {
      resp_err(out, id, "validation", "tcp.open requires host and valid port");
    } else {
      TcpSlot *slot = NULL;
      for (int i = 0; i < MAX_TCP_RELAYS; i++) {
        if (st->tcps[i].fd < 0) { slot = &st->tcps[i]; break; }
      }
      if (!slot) resp_err(out, id, "limit", "TCP relay slot table full");
      else {
        int fd = tcp_connect_timeout(host, (int)port, (int)(tmo > 0 ? tmo : 2000));
        if (fd < 0) resp_err(out, id, "disconnected", "TCP relay connect failed");
        else {
          slot->fd = fd;
          slot->handle = st->next_tcp_handle++;
          char nb[32]; snprintf(nb, sizeof nb, "%d", slot->handle);
          resp_ok_raw(out, id, nb);
        }
      }
    }
  } else if (strcmp(op, "tcp.send_hex") == 0) {
    long long h = -1;
    const char *hex = j_get_str(params, "hex");
    if (!j_get_int(params, "handle", &h) || !hex) {
      resp_err(out, id, "validation", "tcp.send_hex requires handle and hex");
    } else {
      TcpSlot *slot = find_tcp(st, h);
      size_t bn = 0;
      unsigned char *raw = hex_decode_bytes(hex, &bn);
      if (!slot) { free(raw); resp_err(out, id, "disconnected", "invalid TCP relay handle"); }
      else if (!raw) resp_err(out, id, "validation", "invalid hex payload");
      else {
        bool sent = send_all(slot->fd, (const char *)raw, bn);
        int saved = errno;
        free(raw);
        if (!sent) resp_err(out, id, "disconnected", strerror(saved));
        else {
          char nb[32]; snprintf(nb, sizeof nb, "%zu", bn);
          resp_ok_raw(out, id, nb);
        }
      }
    }
  } else if (strcmp(op, "tcp.recv_hex") == 0) {
    long long h = -1, max_b = 4096, tmo = 1000;
    (void)j_get_int(params, "max_bytes", &max_b);
    (void)j_get_int(params, "timeout_ms", &tmo);
    if (!j_get_int(params, "handle", &h) || max_b < 1 || max_b > 16384) {
      resp_err(out, id, "validation", "invalid tcp.recv_hex params");
    } else {
      TcpSlot *slot = find_tcp(st, h);
      if (!slot) resp_err(out, id, "disconnected", "invalid TCP relay handle");
      else {
        int wait_ms = (tmo > 0 ? tmo : 100);
        if (wait_ms > 30000) wait_ms = 30000;
        int sr = wait_fd_timeout(slot->fd, false, wait_ms);
        if (sr < 0) resp_err(out, id, "disconnected", strerror(errno));
        else if (sr == 0) resp_ok_raw(out, id, "\"\"");
        else {
          unsigned char *buf = malloc((size_t)max_b);
          if (!buf) resp_err(out, id, "hardware", "oom");
          else {
            ssize_t r = recv(slot->fd, buf, (size_t)max_b, 0);
            if (r < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
              free(buf);
              resp_ok_raw(out, id, "\"\"");
            } else if (r <= 0) {
              int saved = r == 0 ? ECONNRESET : errno;
              free(buf);
              resp_err(out, id, "disconnected", strerror(saved));
            } else {
              char *hex = hex_encode_bytes(buf, (size_t)r);
              free(buf);
              SBuf s; sb_init(&s); sb_append_json_str(&s, hex ? hex : "");
              resp_ok_raw(out, id, s.data ? s.data : "\"\"");
              sb_free(&s); free(hex);
            }
          }
        }
      }
    }
  } else if (strcmp(op, "tcp.close") == 0) {
    long long h = -1;
    if (j_get_int(params, "handle", &h)) {
      TcpSlot *slot = find_tcp(st, h);
      if (slot) { close(slot->fd); slot->fd = -1; }
    }
    resp_ok_raw(out, id, "true");
  } else if (strcmp(op, "wifi.connect") == 0) {
    if (!st->sim_mode) {
      resp_err(out, id, "unsupported", "real Wi-Fi connect requires a platform Wi-Fi driver adapter");
    } else {
      const char *ssid = j_get_str(params, "ssid");
      if (!ssid || !ssid[0] || strlen(ssid) > 32) {
        resp_err(out, id, "validation", "wifi.connect requires an SSID of 1..32 bytes");
      } else if (strcmp(ssid, "POORIA-LAB") != 0 && strcmp(ssid, "ROBOTICS-BENCH") != 0) {
        resp_err(out, id, "hardware", "SSID not found in simulated scan");
      } else {
        snprintf(st->sim_wifi_ssid, sizeof st->sim_wifi_ssid, "%s", ssid);
        SBuf result; sb_init(&result);
        sb_append(&result, "{\"connected\":true,\"ssid\":");
        sb_append_json_str(&result, ssid);
        sb_append(&result, ",\"backend\":\"sim\"}");
        resp_ok_raw(out, id, result.data ? result.data : "{}");
        sb_free(&result);
      }
    }
  } else if (strcmp(op, "wifi.disconnect") == 0) {
    if (!st->sim_mode) resp_err(out, id, "unsupported", "real Wi-Fi disconnect requires a platform Wi-Fi driver adapter");
    else { st->sim_wifi_ssid[0] = '\0'; resp_ok_raw(out, id, "true"); }
  } else if (strcmp(op, "ble.connect") == 0) {
    if (!st->sim_mode) {
      resp_err(out, id, "unsupported", "real BLE connect requires a BlueZ/GATT adapter");
    } else {
      const char *address = j_get_str(params, "address");
      if (!address || (strcmp(address, "AA:BB:CC:DD:EE:01") != 0 && strcmp(address, "AA:BB:CC:DD:EE:02") != 0)) {
        resp_err(out, id, "validation", "BLE address not found in simulated scan");
      } else {
        snprintf(st->sim_ble_addr, sizeof st->sim_ble_addr, "%s", address);
        SBuf result; sb_init(&result);
        sb_append(&result, "{\"connected\":true,\"address\":");
        sb_append_json_str(&result, address);
        sb_append(&result, ",\"backend\":\"sim\"}");
        resp_ok_raw(out, id, result.data ? result.data : "{}");
        sb_free(&result);
      }
    }
  } else if (strcmp(op, "ble.disconnect") == 0) {
    if (!st->sim_mode) resp_err(out, id, "unsupported", "real BLE disconnect requires a BlueZ/GATT adapter");
    else { st->sim_ble_addr[0] = '\0'; resp_ok_raw(out, id, "true"); }
  } else if (strcmp(op, "ble.write") == 0) {
    if (!st->sim_mode) {
      resp_err(out, id, "unsupported", "real BLE GATT write requires a BlueZ/GATT adapter");
    } else if (!st->sim_ble_addr[0]) {
      resp_err(out, id, "disconnected", "BLE device not connected");
    } else {
      const char *uuid = j_get_str(params, "uuid");
      const char *hex = j_get_str(params, "hex");
      size_t bn = 0;
      unsigned char *raw = hex ? hex_decode_bytes(hex, &bn) : NULL;
      if (!uuid || !uuid[0] || strlen(uuid) >= sizeof st->sim_ble_uuid[0] || !raw || bn > sizeof st->sim_ble_data[0]) {
        free(raw);
        resp_err(out, id, "validation", "invalid BLE characteristic UUID or hex payload");
      } else {
        int slot = -1;
        int free_slot = -1;
        for (int i = 0; i < 8; i++) {
          if (st->sim_ble_uuid[i][0] && strcmp(st->sim_ble_uuid[i], uuid) == 0) slot = i;
          else if (!st->sim_ble_uuid[i][0] && free_slot < 0) free_slot = i;
        }
        if (slot < 0) slot = free_slot;
        if (slot < 0) {
          free(raw);
          resp_err(out, id, "limit", "simulated BLE characteristic table full");
        } else {
          if (!st->sim_ble_uuid[slot][0]) snprintf(st->sim_ble_uuid[slot], sizeof st->sim_ble_uuid[slot], "%s", uuid);
          memcpy(st->sim_ble_data[slot], raw, bn);
          st->sim_ble_len[slot] = bn;
          free(raw);
          resp_ok_raw(out, id, "true");
        }
      }
    }
  } else if (strcmp(op, "ble.read") == 0) {
    if (!st->sim_mode) {
      resp_err(out, id, "unsupported", "real BLE GATT read requires a BlueZ/GATT adapter");
    } else if (!st->sim_ble_addr[0]) {
      resp_err(out, id, "disconnected", "BLE device not connected");
    } else {
      const char *uuid = j_get_str(params, "uuid");
      if (!uuid || !uuid[0]) resp_err(out, id, "validation", "BLE characteristic UUID required");
      else {
        int slot = -1;
        for (int i = 0; i < 8; i++) {
          if (st->sim_ble_uuid[i][0] && strcmp(st->sim_ble_uuid[i], uuid) == 0) slot = i;
        }
        if (slot < 0) resp_ok_raw(out, id, "\"\"");
        else {
          char *hex = hex_encode_bytes(st->sim_ble_data[slot], st->sim_ble_len[slot]);
          SBuf result; sb_init(&result);
          sb_append_json_str(&result, hex ? hex : "");
          resp_ok_raw(out, id, result.data ? result.data : "\"\"");
          sb_free(&result);
          free(hex);
        }
      }
    }
  } else if (strcmp(op, "wifi.status") == 0) {
    if (st->sim_mode) {
      SBuf s; sb_init(&s);
      sb_append(&s, "{\"supported\":true,\"connected\":");
      sb_append(&s, st->sim_wifi_ssid[0] ? "true" : "false");
      sb_append(&s, ",\"ssid\":");
      sb_append_json_str(&s, st->sim_wifi_ssid);
      sb_append(&s, ",\"backend\":\"sim\"}");
      resp_ok_raw(out, id, s.data ? s.data : "{}");
      sb_free(&s);
    } else {
      resp_err(out, id, "unsupported", "real Wi-Fi status requires a platform Wi-Fi driver adapter");
    }
  } else if (strcmp(op, "wifi.scan") == 0) {
    if (st->sim_mode) {
      resp_ok_raw(out, id, "[{\"ssid\":\"POORIA-LAB\",\"rssi_dbm\":-50,\"security\":\"WPA2\"}]");
    } else {
      resp_err(out, id, "unsupported", "Wi-Fi scan requires nmcli/wpa_supplicant on target Linux board");
    }
  } else if (strcmp(op, "ble.scan") == 0) {
    if (st->sim_mode) {
      resp_ok_raw(out, id, "[{\"address\":\"AA:BB:CC:DD:EE:01\",\"name\":\"POORIA-BOT-01\",\"rssi_dbm\":-58}]");
    } else {
      resp_err(out, id, "unsupported", "BLE GATT scan requires BlueZ/bluetoothctl on target Linux board");
    }
  } else if (strcmp(op, "sensor.hcsr04") == 0) {
    if (st->sim_mode) {
      resp_ok_raw(out, id, "42.5");
    } else {
      resp_err(out, id, "unsupported", "microsecond HC-SR04 timing requires MCU companion firmware");
    }
  } else if (strcmp(op, "stepper.move") == 0) {
    if (st->estop) {
      resp_err(out, id, "estop", "stepper motion blocked while E-stop is latched");
    } else if (st->sim_mode) {
      resp_ok_raw(out, id, "true");
    } else {
      resp_err(out, id, "unsupported", "deterministic stepper pulse trains require MCU companion firmware");
    }
  } else {
    resp_err(out, id, "unsupported", "unknown RPC op");
  }
  j_free(req);
}

/* ---- Server loop ------------------------------------------------------ */

#ifndef BRIDGE_NO_MAIN

static int serve_client(BridgeState *st, int cfd) {
  char *buf = malloc(MAX_LINE_LEN + 1);
  if (!buf) return -1;
  size_t len = 0;
  while (!g_stop) {
    if (st->watchdog_ms > 0 && !st->estop) {
      long long elapsed = now_ms_mono() - st->last_cmd_ms;
      if (elapsed > st->watchdog_ms) {
        state_estop_all(st, "watchdog timeout");
      }
    }
    fd_set rf;
    FD_ZERO(&rf);
    FD_SET(cfd, &rf);
    struct timeval tv = { 0, 50000 }; /* 50 ms tick for watchdog checks */
    int sr = select(cfd + 1, &rf, NULL, NULL, &tv);
    if (sr < 0) {
      if (errno == EINTR) continue;
      break;
    }
    if (sr == 0) continue;
    if (len >= MAX_LINE_LEN) {
      SBuf errb; sb_init(&errb);
      resp_err(&errb, 0, "protocol", "request line exceeded 64 KiB cap");
      if (errb.data) (void)send_all(cfd, errb.data, errb.len);
      sb_free(&errb);
      break;
    }
    ssize_t r = recv(cfd, buf + len, MAX_LINE_LEN - len, 0);
    if (r <= 0) break;
    len += (size_t)r;
    buf[len] = '\0';
    for (;;) {
      char *nl = memchr(buf, '\n', len);
      if (!nl) break;
      *nl = '\0';
      if (nl > buf && nl[-1] == '\r') nl[-1] = '\0';
      if (buf[0] != '\0') {
        SBuf out;
        sb_init(&out);
        dispatch_rpc(st, buf, &out);
        if (out.data) (void)send_all(cfd, out.data, out.len);
        sb_free(&out);
      }
      size_t consumed = (size_t)(nl - buf) + 1;
      memmove(buf, nl + 1, len - consumed);
      len -= consumed;
      buf[len] = '\0';
    }
  }
  free(buf);
  if (st->watchdog_ms > 0) {
    state_estop_all(st, "client disconnected");
  }
  return 0;
}

static void usage(FILE *out) {
  fprintf(out,
    "usage: pooria-hw-bridge [options]\n"
    "  --host <ip>          bind address (default: 127.0.0.1)\n"
    "  --port <num>         TCP port (default: 8765, 0 = ephemeral)\n"
    "  --sim                enable hardware-independent virtual devices\n"
    "  --token <secret>     require matching bearer token on every RPC\n"
    "  --max-duty <0..1>    hard motor/PWM duty cap (default: 0.85)\n"
    "  --watchdog-ms <ms>   auto E-stop timeout (0 = disabled)\n"
    "  --gpiochip <path>    Linux gpiochip path (default: /dev/gpiochip0)\n"
    "  --pwmchip <path>     Linux sysfs pwmchip path (default: /sys/class/pwm/pwmchip0)\n"
    "  -h, --help           show help\n");
}

int main(int argc, char **argv) {
  const char *host = "127.0.0.1";
  int port = 8765;
  BridgeState st;
  state_init(&st);

  for (int i = 1; i < argc; i++) {
    long long iv = 0;
    double dv = 0.0;
    if (strcmp(argv[i], "--host") == 0 && i + 1 < argc) host = argv[++i];
    else if (strcmp(argv[i], "--port") == 0 && i + 1 < argc) {
      if (!parse_int_arg(argv[++i], 0, 65535, &iv)) { fprintf(stderr, "invalid --port\n"); return 2; }
      port = (int)iv;
    }
    else if (strcmp(argv[i], "--sim") == 0) st.sim_mode = true;
    else if (strcmp(argv[i], "--token") == 0 && i + 1 < argc) {
      const char *token = argv[++i];
      if (strlen(token) >= sizeof st.token) { fprintf(stderr, "token is too long\n"); return 2; }
      snprintf(st.token, sizeof st.token, "%s", token);
    }
    else if (strcmp(argv[i], "--max-duty") == 0 && i + 1 < argc) {
      if (!parse_num_arg(argv[++i], 0.0, 1.0, &dv)) { fprintf(stderr, "invalid --max-duty (expected 0..1)\n"); return 2; }
      st.max_duty = dv;
    }
    else if (strcmp(argv[i], "--watchdog-ms") == 0 && i + 1 < argc) {
      if (!parse_int_arg(argv[++i], 0, 3600000, &iv)) { fprintf(stderr, "invalid --watchdog-ms\n"); return 2; }
      st.watchdog_ms = iv;
    }
    else if (strcmp(argv[i], "--gpiochip") == 0 && i + 1 < argc) {
      const char *path = argv[++i];
      if (strlen(path) >= sizeof st.gpiochip) { fprintf(stderr, "gpiochip path is too long\n"); return 2; }
      snprintf(st.gpiochip, sizeof st.gpiochip, "%s", path);
    }
    else if (strcmp(argv[i], "--pwmchip") == 0 && i + 1 < argc) {
      const char *path = argv[++i];
      if (strlen(path) >= sizeof st.pwmchip) { fprintf(stderr, "pwmchip path is too long\n"); return 2; }
      snprintf(st.pwmchip, sizeof st.pwmchip, "%s", path);
    }
    else if (strcmp(argv[i], "-h") == 0 || strcmp(argv[i], "--help") == 0) { usage(stdout); return 0; }
    else { fprintf(stderr, "unknown or incomplete option: %s\n", argv[i]); usage(stderr); return 2; }
  }

  signal(SIGINT, handle_sig);
  signal(SIGTERM, handle_sig);
  signal(SIGPIPE, SIG_IGN);

  int sfd = socket(AF_INET, SOCK_STREAM, 0);
  if (sfd < 0) { perror("socket"); return 1; }
  int yes = 1;
  (void)setsockopt(sfd, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof yes);

  struct sockaddr_in addr;
  memset(&addr, 0, sizeof addr);
  addr.sin_family = AF_INET;
  addr.sin_port = htons((uint16_t)port);
  if (inet_pton(AF_INET, host, &addr.sin_addr) != 1) {
    fprintf(stderr, "invalid IPv4 bind host: %s\n", host);
    close(sfd);
    return 2;
  }
  if (bind(sfd, (struct sockaddr *)&addr, sizeof addr) < 0) {
    perror("bind"); close(sfd); return 1;
  }
  if (listen(sfd, 4) < 0) {
    perror("listen"); close(sfd); return 1;
  }
  socklen_t al = sizeof addr;
  (void)getsockname(sfd, (struct sockaddr *)&addr, &al);
  int actual_port = ntohs(addr.sin_port);
  printf("POORIA_BRIDGE_READY host=%s port=%d mode=%s max_duty=%.2f watchdog_ms=%lld\n",
         host, actual_port, st.sim_mode ? "sim" : "host-linux", st.max_duty, st.watchdog_ms);
  fflush(stdout);

  while (!g_stop) {
    fd_set rf;
    FD_ZERO(&rf);
    FD_SET(sfd, &rf);
    struct timeval tv = { 0, 200000 };
    int sr = select(sfd + 1, &rf, NULL, NULL, &tv);
    if (sr <= 0) continue;
    int cfd = accept(sfd, NULL, NULL);
    if (cfd < 0) continue;
    (void)serve_client(&st, cfd);
    close(cfd);
  }

  state_cleanup(&st);
  close(sfd);
  return 0;
}

#endif /* BRIDGE_NO_MAIN */
