#include <assert.h>
#include <stdarg.h>
#include <stdio.h>
#include <sys/wait.h>
#include "modbus.h"
#include "sig.h"
#include "m3sen_bcm2838_gpio.h"

static int in_log, gpio_calls, fail_fork, fail_exec;

void logw(int level, char *fmt, ...) {
    (void)level;
    (void)fmt;
    assert(!in_log);
    in_log = 1;
    raise(SIGCHLD);
    raise(SIGALRM);
    in_log = 0;
}

void tty_sighup(void) {}

bool ReadPin(uint8_t pin) {
    (void)pin;
    assert(!in_log);
    return false;
}

bool WritePin(uint8_t pin, bool value) {
    (void)pin;
    (void)value;
    assert(!in_log);
    gpio_calls++;
    return true;
}

bool Toogle(uint8_t pin) {
    return WritePin(pin, true);
}

pid_t __real_fork(void);
pid_t __wrap_fork(void) {
    assert(!in_log);
    if (fail_fork) {
        errno = EAGAIN;
        return -1;
    }
    return __real_fork();
}

int __real_execv(const char *path, char *const argv[]);
int __wrap_execv(const char *path, char *const argv[]) {
    assert(strcmp(path, MBUSD_MELODY_PLAYER) == 0);
    assert(strcmp(argv[0], MBUSD_MELODY_PLAYER) == 0);
    assert(strcmp(argv[1], "/home/pi/work/song/HBD3.mp3") == 0);
    if (fail_exec) {
        errno = ENOENT;
        return -1;
    }
    char *args[] = {"true", NULL};
    return __real_execv("/bin/true", args);
}

static void finish_melody(void) {
    for (int i = 0; i < 2000 && gstCoils.bits.b22_BZ_ON; i++) {
        usleep(1000);
        ModbusProcessEvents();
    }
    assert(!gstCoils.bits.b22_BZ_ON);
    assert(!gstPrevCoils.bits.b22_BZ_ON);
    errno = 0;
    assert(waitpid(-1, NULL, WNOHANG) == -1 && errno == ECHILD);
}

int main(void) {
    alarm(15);
    sig_init();
    gstCoils.bits.b18_G_ON = true;
    for (int i = 0; i < 10000; i++) logw(2, "test");
    assert(gpio_calls == 0);
    ModbusProcessEvents();
    assert(gpio_calls > 0);
    int calls = gpio_calls;
    ModbusProcessEvents();
    assert(gpio_calls == calls);

    gstCoils.bits.b22_BZ_ON = true;
    pid_t unrelated = __real_fork();
    assert(unrelated >= 0);
    if (unrelated == 0) _exit(0);
    usleep(30000);
    raise(SIGCHLD);
    ModbusProcessEvents();
    assert(gstCoils.bits.b22_BZ_ON);
    assert(!gstPrevCoils.bits.b22_BZ_ON);

    for (int failure = 0; failure < 2; failure++) {
        fail_exec = failure;
        for (int i = 0; i < 30; i++) {
            gstCoils.bits.b22_BZ_ON = true;
            raise(SIGALRM);
            assert(!gstPrevCoils.bits.b22_BZ_ON);
            ModbusProcessEvents();
            finish_melody();
        }
    }
    fail_fork = 1;
    gstCoils.bits.b22_BZ_ON = true;
    raise(SIGALRM);
    ModbusProcessEvents();
    finish_melody();

    uint32_t before = HAL_GetTick();
    usleep(30000);
    uint32_t elapsed = HAL_GetTick() - before;
    assert(elapsed >= 20 && elapsed < 1000);
    puts("PASS: deferred signals, melody exit/failure/reaping, monotonic tick");
    return 0;
}
