// REQUIRES: mc6809-os9-runtime
// RUN: %run_os9_case %s OS9
// CFLAGS: -Os
// OS9: NATIVE_ARCHIVE_PASS
// Exercise native assembly and the real standalone adapters from the archive.
#include <os9.h>

#define CHECK(condition) do { if (!(condition)) return __LINE__; } while (0)

int main(void) {
  int path, count, pid, uid;
  char data[3];
  struct n9_xu position;
  static const char filename[] = "native-archive.tmp";
  static const char passed[] = "NATIVE_ARCHIVE_PASS\r";
  errno = 17;
  CHECK(_os_close(255) == 201 && errno == 17);
  CHECK(_read(255, data, 1) == -1 && errno == 201);
  errno = 17;
  CHECK(_write(255, data, 1) == -1 && errno == 201);
  errno = 17;
  CHECK(n9_id(&pid, &uid) == 0 && pid > 0 && errno == 17);
  CHECK(n9_create(filename, OS9_READ | OS9_WRITE, 3, &path) == 0);
  count = 3;
  CHECK(_os_write(path, "abc", &count) == 0 && count == 3 && errno == 17);
  position.path = path;
  position.fn = OS9_SS_POS;
  position.pos = 0;
  CHECK(n9_seek(&position) == 0);
  count = 3;
  CHECK(_os_read(path, data, &count) == 0 && count == 3 && errno == 17);
  CHECK(data[0] == 'a' && data[1] == 'b' && data[2] == 'c');
  CHECK(_os_close(path) == 0 && n9_delete(filename) == 0);
  CHECK(_write(1, passed, sizeof passed - 1) == sizeof passed - 1);
  CHECK(errno == 17);
  return 0;
}
