/*
 * Unit tests for pooria_hw_bridge core logic (JSON parser/serializer, hex
 * codec, constant-time token check, path validation, safety clamps, RPC).
 * Compiled with -DBRIDGE_NO_MAIN and tested under ASan + UBSan in CI.
 */
#define BRIDGE_NO_MAIN
#include "../native/pooria_hw_bridge.c"

#include <assert.h>

int main(void) {
  /* Constant-time token comparison */
  assert(ct_token_eq("", NULL) == true);
  assert(ct_token_eq("secret123", "secret123") == true);
  assert(ct_token_eq("secret123", "secret124") == false);
  assert(ct_token_eq("secret123", "secret") == false);
  assert(ct_token_eq("secret123", NULL) == false);

  /* Strict command-line numeric parsing (also keeps this include-based unit
   * test honest when BRIDGE_NO_MAIN removes main()). */
  long long iv = 0;
  double dv = 0.0;
  assert(parse_int_arg("8765", 0, 65535, &iv) && iv == 8765);
  assert(!parse_int_arg("12x", 0, 65535, &iv));
  assert(!parse_int_arg("-1", 0, 65535, &iv));
  assert(parse_num_arg("0.75", 0.0, 1.0, &dv) && fabs(dv - 0.75) < 1e-9);
  assert(!parse_num_arg("nan", 0.0, 1.0, &dv));
  assert(!parse_num_arg("1.1", 0.0, 1.0, &dv));

  /* Device path allowlist & traversal rejection */
  assert(validate_dev_path("/dev/ttyUSB0", "uart") == true);
  assert(validate_dev_path("/dev/ttyACM0", "uart") == true);
  assert(validate_dev_path("/dev/pts/4", "uart") == true);
  assert(validate_dev_path("/dev/../etc/passwd", "uart") == false);
  assert(validate_dev_path("/etc/shadow", "uart") == false);
  assert(validate_dev_path("/dev/ttyUSB0;ls", "uart") == false);
  assert(validate_dev_path("/dev/i2c-1", "i2c") == true);
  assert(validate_dev_path("/dev/i2c-1/../x", "i2c") == false);
  assert(validate_dev_path("/dev/spidev0.0", "spi") == true);
  assert(validate_dev_path("/dev/gpiochip0", "gpio") == true);

  /* PWM duty safety clamping */
  assert(fabs(clamp_duty_safe(1.0, 0.85, false) - 0.85) < 1e-9);
  assert(fabs(clamp_duty_safe(-0.5, 0.85, false) - 0.0) < 1e-9);
  assert(fabs(clamp_duty_safe(0.5, 0.85, true) - 0.0) < 1e-9);
  assert(fabs(clamp_duty_safe(NAN, 0.85, false) - 0.0) < 1e-9);
  assert(fabs(clamp_duty_safe(INFINITY, 0.85, false) - 0.0) < 1e-9);

  /* Hex encode/decode round-trip + invalid hex rejection */
  const unsigned char raw[] = { 0x10, 0x00, 0xFE, 0x80, 0xAA, 0x55 };
  char *hx = hex_encode_bytes(raw, sizeof raw);
  assert(hx && strcmp(hx, "1000fe80aa55") == 0);
  size_t blen = 0;
  unsigned char *dec = hex_decode_bytes(hx, &blen);
  assert(dec && blen == sizeof raw && memcmp(dec, raw, sizeof raw) == 0);
  free(hx);
  free(dec);
  assert(hex_decode_bytes("abc", &blen) == NULL);
  assert(hex_decode_bytes("zzzz", &blen) == NULL);

  /* Strict JSON parser + RPC dispatch */
  JVal *jv = j_parse("{\"a\":1,\"b\":[true,false,null,\"hi\\n\"]}");
  assert(jv != NULL);
  j_free(jv);
  assert(j_parse("{bad}") == NULL);
  assert(j_parse("{\"a\":1} trailing") == NULL);
  assert(j_parse("\"a\\u0000b\"") == NULL); /* embedded NUL rejected */

  BridgeState st;
  state_init(&st);
  st.sim_mode = true;
  st.max_duty = 0.70;
  snprintf(st.token, sizeof st.token, "tok-42");

  SBuf out;
  sb_init(&out);
  dispatch_rpc(&st, "{\"id\":1,\"op\":\"ping\"}", &out);
  assert(out.data && strstr(out.data, "\"unauthorized token\"") != NULL);
  sb_free(&out);

  sb_init(&out);
  dispatch_rpc(&st, "{\"id\":2,\"op\":\"pwm.duty\",\"token\":\"tok-42\",\"params\":{\"pin\":12,\"duty\":0.99}}", &out);
  assert(out.data && strstr(out.data, "\"result\":0.700000") != NULL);
  sb_free(&out);

  sb_init(&out);
  dispatch_rpc(&st, "{\"id\":3,\"op\":\"estop\",\"token\":\"tok-42\",\"params\":{\"reason\":\"unit\"}}", &out);
  assert(st.estop == true);
  assert(st.sim_pwm[12] == 0.0);
  sb_free(&out);

  sb_init(&out);
  dispatch_rpc(&st, "{\"id\":4,\"op\":\"gpio.write\",\"token\":\"tok-42\",\"params\":{\"pin\":18,\"value\":true}}", &out);
  assert(out.data && strstr(out.data, "\"category\":\"estop\"") != NULL);
  sb_free(&out);

  sb_init(&out);
  dispatch_rpc(&st, "{\"id\":5,\"op\":\"estop.reset\",\"token\":\"tok-42\",\"params\":{\"confirm\":false}}", &out);
  assert(out.data && strstr(out.data, "\"ok\":false") != NULL);
  sb_free(&out);

  sb_init(&out);
  dispatch_rpc(&st, "{\"id\":6,\"op\":\"estop.reset\",\"token\":\"tok-42\",\"params\":{\"confirm\":true}}", &out);
  assert(st.estop == false);
  sb_free(&out);

  state_cleanup(&st);
  printf("test_bridge_unit: PASS\n");
  return 0;
}
