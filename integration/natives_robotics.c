/*
 * Optional in-process native bindings for POORIA Robotics (custom runtime).
 * Included directly inside a patched copy of pooria-language/src/natives.c
 * by integration/build.sh. Uses pure POSIX headers; zero external deps.
 */
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <termios.h>
#include <unistd.h>

#define ROB_MAX_SERIAL 16
static int g_rob_serial_fds[ROB_MAX_SERIAL] = {
  -1, -1, -1, -1, -1, -1, -1, -1,
  -1, -1, -1, -1, -1, -1, -1, -1
};

void por_rob_close_all(void) {
  for (int i = 0; i < ROB_MAX_SERIAL; i++) {
    if (g_rob_serial_fds[i] >= 0) {
      close(g_rob_serial_fds[i]);
      g_rob_serial_fds[i] = -1;
    }
  }
}

static speed_t rob_baud_flag(int64_t baud) {
  switch (baud) {
    case 9600: return B9600;
    case 19200: return B19200;
    case 38400: return B38400;
    case 57600: return B57600;
    case 115200: return B115200;
    case 230400: return B230400;
    default: return 0;
  }
}

static int rob_path_safe(const char *path) {
  if (!path || path[0] == '\0' || strlen(path) > 128) return 0;
  if (strstr(path, "..") != NULL) return 0;
  return strncmp(path, "/dev/tty", 8) == 0 || strncmp(path, "/dev/pts/", 9) == 0;
}

static int rob_hex_val(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  return -1;
}

static Value n_rob_serial_open(VM *vm, Value *args, int argc) {
  (void)argc;
  if (!arg_is(args, argc, 0, OBJ_STR)) { bad_arg(vm, "rob_serial_open", 0, "Text"); return val_nil(); }
  if (args[1].tag != VAL_INT) { bad_arg(vm, "rob_serial_open", 1, "Int"); return val_nil(); }
  const char *path = ((Str *)args[0].o)->bytes;
  if (!rob_path_safe(path)) {
    vm_raise_msg(vm, "validation", "rob_serial_open: disallowed serial path \"%s\"", path);
    return val_nil();
  }
  speed_t sp = rob_baud_flag(args[1].i);
  if (sp == 0) {
    vm_raise_msg(vm, "validation", "rob_serial_open: unsupported baud %lld", (long long)args[1].i);
    return val_nil();
  }
  int slot = -1;
  for (int i = 0; i < ROB_MAX_SERIAL; i++) {
    if (g_rob_serial_fds[i] < 0) { slot = i; break; }
  }
  if (slot < 0) {
    vm_raise_msg(vm, "limit", "rob_serial_open: serial handle table full");
    return val_nil();
  }
  int fd = open(path, O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (fd < 0) {
    vm_raise_msg(vm, "io", "rob_serial_open: %s", strerror(errno));
    return val_nil();
  }
  struct termios tio;
  if (tcgetattr(fd, &tio) == 0) {
    tio.c_iflag &= (tcflag_t)~(IGNBRK | BRKINT | PARMRK | ISTRIP | INLCR | IGNCR | ICRNL | IXON | IXOFF | IXANY);
    tio.c_oflag &= (tcflag_t)~OPOST;
    tio.c_lflag &= (tcflag_t)~(ECHO | ECHONL | ICANON | ISIG | IEXTEN);
    tio.c_cflag &= (tcflag_t)~(CSIZE | PARENB | CSTOPB);
    tio.c_cflag |= (tcflag_t)(CS8 | CREAD | CLOCAL);
    tio.c_cc[VMIN] = 0;
    tio.c_cc[VTIME] = 0;
    cfsetispeed(&tio, sp);
    cfsetospeed(&tio, sp);
    (void)tcsetattr(fd, TCSANOW, &tio);
  }
  g_rob_serial_fds[slot] = fd;
  return val_int(slot);
}

static Value n_rob_serial_write(VM *vm, Value *args, int argc) {
  (void)argc;
  if (args[0].tag != VAL_INT || args[0].i < 0 || args[0].i >= ROB_MAX_SERIAL) {
    vm_raise_msg(vm, "fault", "rob_serial_write: invalid handle");
    return val_nil();
  }
  if (!arg_is(args, argc, 1, OBJ_STR)) { bad_arg(vm, "rob_serial_write", 1, "Text"); return val_nil(); }
  int fd = g_rob_serial_fds[args[0].i];
  if (fd < 0) {
    vm_raise_msg(vm, "io", "rob_serial_write: port is closed");
    return val_nil();
  }
  Str *s = (Str *)args[1].o;
  ssize_t w = write(fd, s->bytes, (size_t)s->len);
  if (w < 0) {
    vm_raise_msg(vm, "io", "rob_serial_write: %s", strerror(errno));
    return val_nil();
  }
  return val_int((int64_t)w);
}

static Value n_rob_serial_read(VM *vm, Value *args, int argc) {
  (void)argc;
  if (args[0].tag != VAL_INT || args[0].i < 0 || args[0].i >= ROB_MAX_SERIAL) {
    vm_raise_msg(vm, "fault", "rob_serial_read: invalid handle");
    return val_nil();
  }
  if (args[1].tag != VAL_INT || args[1].i < 1 || args[1].i > 65536) {
    bad_arg(vm, "rob_serial_read", 1, "Int in 1..65536");
    return val_nil();
  }
  if (args[2].tag != VAL_INT || args[2].i < 0) {
    bad_arg(vm, "rob_serial_read", 2, "Int >= 0");
    return val_nil();
  }
  int fd = g_rob_serial_fds[args[0].i];
  if (fd < 0) {
    vm_raise_msg(vm, "io", "rob_serial_read: port is closed");
    return val_nil();
  }
  fd_set rf;
  FD_ZERO(&rf);
  FD_SET(fd, &rf);
  struct timeval tv;
  tv.tv_sec = args[2].i / 1000;
  tv.tv_usec = (args[2].i % 1000) * 1000;
  int sr = select(fd + 1, &rf, NULL, NULL, &tv);
  if (sr <= 0) return val_obj(str_new(vm, "", 0));
  char *buf = (char *)malloc((size_t)args[1].i);
  if (!buf) {
    vm_raise_msg(vm, "fault", "rob_serial_read: out of memory");
    return val_nil();
  }
  ssize_t r = read(fd, buf, (size_t)args[1].i);
  if (r <= 0) {
    free(buf);
    return val_obj(str_new(vm, "", 0));
  }
  Str *out = str_new(vm, buf, (int)r);
  free(buf);
  return val_obj(out);
}

static Value n_rob_serial_close(VM *vm, Value *args, int argc) {
  (void)argc;
  if (args[0].tag != VAL_INT || args[0].i < 0 || args[0].i >= ROB_MAX_SERIAL) {
    vm_raise_msg(vm, "fault", "rob_serial_close: invalid handle");
    return val_nil();
  }
  int fd = g_rob_serial_fds[args[0].i];
  if (fd >= 0) {
    close(fd);
    g_rob_serial_fds[args[0].i] = -1;
  }
  return val_bool(1);
}

static Value n_rob_tcp_send_hex(VM *vm, Value *args, int argc) {
  (void)argc;
  if (args[0].tag != VAL_INT || args[0].i <= 0) {
    bad_arg(vm, "rob_tcp_send_hex", 0, "Int socket handle");
    return val_nil();
  }
  if (!arg_is(args, argc, 1, OBJ_STR)) { bad_arg(vm, "rob_tcp_send_hex", 1, "Text"); return val_nil(); }
  Str *hex = (Str *)args[1].o;
  if ((hex->len % 2) != 0) {
    vm_raise_msg(vm, "validation", "rob_tcp_send_hex: odd hex length");
    return val_nil();
  }
  size_t bn = (size_t)hex->len / 2;
  unsigned char *buf = (unsigned char *)malloc(bn ? bn : 1);
  if (!buf) { vm_raise_msg(vm, "fault", "out of memory"); return val_nil(); }
  for (size_t i = 0; i < bn; i++) {
    int hi = rob_hex_val(hex->bytes[i * 2]);
    int lo = rob_hex_val(hex->bytes[i * 2 + 1]);
    if (hi < 0 || lo < 0) {
      free(buf);
      vm_raise_msg(vm, "validation", "rob_tcp_send_hex: invalid hex char");
      return val_nil();
    }
    buf[i] = (unsigned char)((hi << 4) | lo);
  }
  ssize_t w = send((int)args[0].i, buf, bn, 0);
  free(buf);
  if (w < 0) {
    vm_raise_msg(vm, "net", "rob_tcp_send_hex: %s", strerror(errno));
    return val_nil();
  }
  return val_int((int64_t)w);
}

static Value n_rob_tcp_recv_hex(VM *vm, Value *args, int argc) {
  (void)argc;
  if (args[0].tag != VAL_INT || args[0].i <= 0) {
    bad_arg(vm, "rob_tcp_recv_hex", 0, "Int socket handle");
    return val_nil();
  }
  if (args[1].tag != VAL_INT || args[1].i < 1 || args[1].i > 65536) {
    bad_arg(vm, "rob_tcp_recv_hex", 1, "Int in 1..65536");
    return val_nil();
  }
  if (args[2].tag != VAL_INT || args[2].i < 0) {
    bad_arg(vm, "rob_tcp_recv_hex", 2, "Int >= 0");
    return val_nil();
  }
  int fd = (int)args[0].i;
  fd_set rf;
  FD_ZERO(&rf);
  FD_SET(fd, &rf);
  struct timeval tv;
  tv.tv_sec = args[2].i / 1000;
  tv.tv_usec = (args[2].i % 1000) * 1000;
  int sr = select(fd + 1, &rf, NULL, NULL, &tv);
  if (sr <= 0) return val_obj(str_new(vm, "", 0));
  unsigned char *buf = (unsigned char *)malloc((size_t)args[1].i);
  if (!buf) { vm_raise_msg(vm, "fault", "out of memory"); return val_nil(); }
  ssize_t r = recv(fd, buf, (size_t)args[1].i, 0);
  if (r <= 0) { free(buf); return val_obj(str_new(vm, "", 0)); }
  static const char *HEX = "0123456789abcdef";
  char *out = (char *)malloc((size_t)r * 2 + 1);
  if (!out) { free(buf); vm_raise_msg(vm, "fault", "out of memory"); return val_nil(); }
  for (ssize_t i = 0; i < r; i++) {
    out[i * 2] = HEX[(buf[i] >> 4) & 0x0F];
    out[i * 2 + 1] = HEX[buf[i] & 0x0F];
  }
  out[r * 2] = '\0';
  free(buf);
  Str *s = str_new(vm, out, (int)(r * 2));
  free(out);
  return val_obj(s);
}

static Value n_rob_discover_serial(VM *vm, Value *args, int argc) {
  (void)args; (void)argc;
  List *out = list_new(vm, 0);
  vm_push(vm, val_obj(out));
  DIR *d = opendir("/dev");
  if (d) {
    struct dirent *e;
    while ((e = readdir(d)) != NULL) {
      if (strncmp(e->d_name, "ttyUSB", 6) == 0 ||
          strncmp(e->d_name, "ttyACM", 6) == 0) {
        char full[300];
        snprintf(full, sizeof full, "/dev/%s", e->d_name);
        Str *s = str_new(vm, full, (int)strlen(full));
        list_push_value(vm, out, val_obj(s));
      }
    }
    closedir(d);
  }
  vm_pop(vm);
  return val_obj(out);
}
