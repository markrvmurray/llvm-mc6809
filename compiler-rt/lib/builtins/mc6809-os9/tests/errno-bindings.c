/* Test the real standalone runtime adapters against errno-free native calls. */
#include <assert.h>
#undef errno
extern int os9_test_errno;
#define errno os9_test_errno
#include <stdlib.h>
int _read(int, void *, int);
int _write(int, const void *, int);
void *__os9_fp_module;
static int fail, calls;
int _os_read(int path, void *buffer, int *count) {
  (void)path; (void)buffer; calls++;
  if (fail) return 201;
  *count = 3;
  return 0;
}
int _os_write(int path, const void *buffer, int *count) {
  (void)path; (void)buffer; calls++;
  if (fail) return 201;
  *count = 3;
  return 0;
}
int n9_unlink(void *p) { (void)p; return 0; }
void n9_exit(int status) { (void)status; abort(); }
int main(void) {
  char buffer[8];
  fail = 1; calls = 0; errno = 17;
  assert(_read(255, buffer, 8) == -1 && errno == 201 && calls == 1);
  calls = 0; errno = 17;
  assert(_write(255, buffer, 8) == -1 && errno == 201 && calls == 1);
  fail = 0; calls = 0; errno = 17;
  assert(_read(0, buffer, 8) == 3 && errno == 17 && calls == 1);
  calls = 0; errno = 17;
  assert(_write(1, buffer, 8) == 3 && errno == 17 && calls == 1);
  return 0;
}
