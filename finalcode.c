/* final_controller.c - bench prototype only. NEVER connect to a person.
 * Pump power (software PWM on GPIO18) follows measured BMP280 pressure.
 * Valve through relay on GPIO23. Single file, QNX, run as root.
 */
#include <devctl.h>
#include <fcntl.h>
#include <hw/i2c.h>
#include <pthread.h>
#include <signal.h>
#include <stdatomic.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>

#define PUMP_PIN  18
#define VALVE_PIN 23
#define PWM_NS    20000000LL   /* 50 Hz */
#define CTRL_NS   20000000LL
#define STALE_NS  100000000LL  /* pump off if control loop stalls */
#define MIN_RISE  1.0          /* hPa that proves air really moved */
#define EXP_BAND  0.15         /* hPa: back to baseline = exhaled */
#define VENT_MAX  3.0          /* hPa still allowed after venting */

static volatile uint32_t *gpio;
static atomic_int duty_pm;            /* pump power, 0..1000 */
static atomic_llong last_update;
static atomic_int running = 1;
static volatile sig_atomic_t stop_req;
static int diag;
static double compliance;   /* mL per hPa, from calibration */
static int fd, addr = 0x76, valve_no = 1, active_high = 1;

static void on_signal(int s) { (void)s; stop_req = 1; }

static int64_t now_ns(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec * 1000000000LL + t.tv_nsec;
}
static void sleep_until(int64_t ns)
{
    struct timespec t = { ns / 1000000000LL, ns % 1000000000LL };
    clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &t, NULL);
}

/* ---------- GPIO ---------- */
static void pin_write(int pin, int v) { gpio[v ? 7 : 10] = 1u << pin; }
static void pin_output(int pin)
{
    int r = pin / 10, s = (pin % 10) * 3;
    gpio[r] = (gpio[r] & ~(7u << s)) | (1u << s);
}
static void valve_set(int open)
{
    int energise = valve_no ? !open : open;
    pin_write(VALVE_PIN, active_high ? energise : !energise);
}

/* ---------- PWM thread ---------- */
static void *pwm_thread(void *arg)
{
    int64_t start = now_ns();
    (void)arg;
    while (atomic_load(&running)) {
        int d = atomic_load(&duty_pm);
        if (now_ns() - atomic_load(&last_update) > STALE_NS) d = 0;
        if (d > 0) pin_write(PUMP_PIN, 1);
        if (d < 1000) {
            if (d > 0) sleep_until(start + PWM_NS * d / 1000);
            pin_write(PUMP_PIN, 0);
        }
        start += PWM_NS;
        sleep_until(start);
    }
    pin_write(PUMP_PIN, 0);
    return NULL;
}

/* ---------- BMP280 ---------- */
static int reg_read(uint8_t reg, uint8_t *out, int n)
{
    struct { i2c_sendrecv_t h; uint8_t b[32]; } m;
    memset(&m, 0, sizeof m);
    m.h.slave.addr = addr;
    m.h.slave.fmt = I2C_ADDRFMT_7BIT;
    m.h.send_len = 1;
    m.h.recv_len = n;
    m.h.stop = 1;
    m.b[0] = reg;
    if (devctl(fd, DCMD_I2C_SENDRECV, &m, sizeof m.h + n, NULL) != 0) return -1;
    memcpy(out, m.b, n);
    return 0;
}
static int reg_write(uint8_t reg, uint8_t val)
{
    struct { i2c_send_t h; uint8_t b[2]; } m;
    memset(&m, 0, sizeof m);
    m.h.slave.addr = addr;
    m.h.slave.fmt = I2C_ADDRFMT_7BIT;
    m.h.len = 2;
    m.h.stop = 1;
    m.b[0] = reg;
    m.b[1] = val;
    return devctl(fd, DCMD_I2C_SEND, &m, sizeof m, NULL) == 0 ? 0 : -1;
}

static double T[3], P[9];
static int bmp_init(void)
{
    uint8_t id, c[24];
    int i;
    if (reg_read(0xD0, &id, 1) || id != 0x58) return -1;
    if (reg_read(0x88, c, 24)) return -1;
    for (i = 0; i < 12; i++) {
        uint16_t u = (uint16_t)(c[2*i] | (c[2*i+1] << 8));
        double v = (i == 0 || i == 3) ? (double)u : (double)(int16_t)u;
        if (i < 3) T[i] = v; else P[i-3] = v;
    }
    if (reg_write(0xF5, 0x08) || reg_write(0xF4, 0x2F)) return -1;
    usleep(100000);
    return 0;
}
static int bmp_read(double *hpa)
{
    uint8_t d[6];
    if (reg_read(0xF7, d, 6)) return -1;
    double ap = (d[0] << 12) | (d[1] << 4) | (d[2] >> 4);
    double at = (d[3] << 12) | (d[4] << 4) | (d[5] >> 4);
    double a = (at / 16384.0 - T[0] / 1024.0) * T[1];
    double b = at / 131072.0 - T[0] / 8192.0;
    double tf = a + b * b * T[2];
    double v1 = tf / 2.0 - 64000.0;
    double v2 = v1 * v1 * P[5] / 32768.0 + v1 * P[4] * 2.0;
    v2 = v2 / 4.0 + P[3] * 65536.0;
    v1 = (P[2] * v1 * v1 / 524288.0 + P[1] * v1) / 524288.0;
    v1 = (1.0 + v1 / 32768.0) * P[0];
    if (v1 == 0.0) return -1;
    double p = (1048576.0 - ap - v2 / 4096.0) * 6250.0 / v1;
    p += (P[8] * p * p / 2147483648.0 + p * P[7] / 32768.0 + P[6]) / 16.0;
    *hpa = p / 100.0;
    return 0;
}

static void set_priority(pthread_t th, int prio)
{
    struct sched_param sp = { .sched_priority = prio };
    if (pthread_setschedparam(th, SCHED_FIFO, &sp))
        fprintf(stderr, "warning: real-time priority not set\n");
}

int main(int argc, char **argv)
{
    double peak = 40, limit = 60, rate = 15, ie = 1.5, trig = 0.3;
    const char *dev = "/dev/i2c1";
    uint64_t base_addr = 0xFE200000;   /* Pi 4; Pi 3: 0x3F200000 */
    int i;

    for (i = 1; i + 1 < argc; i += 2) {
        const char *k = argv[i], *v = argv[i+1];
        if (!strcmp(k, "--peak")) peak = atof(v);
        else if (!strcmp(k, "--limit")) limit = atof(v);
        else if (!strcmp(k, "--rate")) rate = atof(v);
        else if (!strcmp(k, "--ie")) ie = atof(v);
        else if (!strcmp(k, "--trigger")) trig = atof(v);
        else if (!strcmp(k, "--compliance")) compliance = atof(v);
        else if (!strcmp(k, "--diag")) diag = atoi(v);
        else if (!strcmp(k, "--dev")) dev = v;
        else if (!strcmp(k, "--addr")) addr = (int)strtol(v, NULL, 0);
        else if (!strcmp(k, "--base")) base_addr = strtoull(v, NULL, 0);
        else if (!strcmp(k, "--valve-type")) valve_no = strcmp(v, "nc") != 0;
        else if (!strcmp(k, "--active")) active_high = strcmp(v, "low") != 0;
        else { fprintf(stderr, "unknown option %s\n", k); return 2; }
    }
    if (peak <= 0 || limit <= peak || rate < 6 || rate > 40 || ie < 1 ||
        trig <= 0 || limit > 80) {
        fprintf(stderr, "bad settings\n");
        return 2;
    }

    fd = open(dev, O_RDWR);
    if (fd < 0) { perror("open I2C"); return 1; }
    if (bmp_init()) { fprintf(stderr, "BMP280 not found\n"); return 1; }

    void *map = mmap_device_memory(NULL, 4096,
                    PROT_READ | PROT_WRITE | PROT_NOCACHE, 0, base_addr);
    if (map == MAP_FAILED) { perror("map GPIO"); return 1; }
    gpio = map;
    pin_write(PUMP_PIN, 0);
    valve_set(1);
    pin_output(PUMP_PIN);
    pin_output(VALVE_PIN);
    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);

    /* learn resting pressure with valve open */
    double zero = 0, p;
    sleep(1);
    for (i = 0; i < 64; i++) {
        if (bmp_read(&p)) { fprintf(stderr, "sensor error\n"); return 1; }
        zero += p;
        usleep(20000);
    }
    zero /= 64;

    pthread_t th;
    atomic_store(&last_update, now_ns());
    set_priority(pthread_self(), 40);
    if (pthread_create(&th, NULL, pwm_thread, NULL)) return 1;
    set_priority(th, 50);

    /* self-test: print readings only if the sensor sees the pump and valve work */
    double seen = 0;
    int ok = 1;
    valve_set(0);
    for (i = 0; i < 100 && !stop_req && seen < MIN_RISE; i++) {
        atomic_store(&duty_pm, 1000);
        atomic_store(&last_update, now_ns());
        usleep(20000);
        if (bmp_read(&p)) { ok = 0; break; }
        seen = p - zero;
        if (diag && i % 5 == 0)
            printf("  self-test %.1fs  rise %.3f hPa\n", i * 0.02, seen);
    }
    atomic_store(&duty_pm, 0);
    valve_set(1);
    if (!ok || seen < MIN_RISE) {
        fprintf(stderr, "STOP: pump gave no pressure rise (%.2f hPa). "
                "Check 12V, pump wiring, valve type, tubes.\n", seen);
        stop_req = 1;
    } else {
        sleep(2);
        if (bmp_read(&p) || p - zero >= VENT_MAX) {
            fprintf(stderr, "STOP: air did not vent. Check valve and relay.\n");
            stop_req = 1;
        } else {
            printf("circuit verified: baseline %.3f hPa, test rise %.2f hPa\n",
                   zero, seen);
        }
    }

    double period = 60.0 / rate, ti = period / (1 + ie);
    double sum_duty = 0, top = 0, insp_t = 0, exp_t = -1;
    int64_t t_vent = 0;
    int insp = 1, n = 0, breath = 1, tick = 0;
    int64_t start = now_ns(), next = start;
    valve_set(0);

    while (!stop_req) {
        next += CTRL_NS;
        sleep_until(next);
        if (bmp_read(&p)) { fprintf(stderr, "sensor error, stopping\n"); break; }
        double rise = p - zero, t = (now_ns() - start) / 1e9, duty = 0;
        if (rise >= limit) { fprintf(stderr, "PRESSURE LIMIT %.2f\n", rise); break; }

        if (insp) {
            /* short soft start, full power, then reduce near the target */
            duty = t < 0.2 ? 0.6 + 2.0 * t : 1.0;
            if (rise >= peak) duty = 0;
            else if (rise > 0.8 * peak)
                duty *= 1.0 - 0.5 * (rise - 0.8 * peak) / (0.2 * peak);
            sum_duty += duty;
            n++;
            if (rise > top) top = rise;
        }

        atomic_store(&duty_pm, (int)(duty * 1000));
        atomic_store(&last_update, now_ns());
        if (++tick % 5 == 0 && (!insp || top >= MIN_RISE))
            printf("  %s  rise %6.2f hPa  pump %3.0f%%\n",
                   insp ? "INSP" : "EXP ", rise, duty * 100);

        if (insp && t >= ti) {
            atomic_store(&duty_pm, 0);
            insp = 0;
            insp_t = t;
            exp_t = -1;
            t_vent = now_ns();
            valve_set(1);
            if (top < MIN_RISE) {
                fprintf(stderr, "STOP: no pressure rise in breath %d\n", breath);
                break;
            }
            printf("breath %d: peak %.2f hPa, avg pump %.0f%%\n",
                   breath, top, n ? 100 * sum_duty / n : 0);
        } else if (!insp) {
            int effort = t > ti + 0.5 && rise < -trig;
            if (exp_t < 0 && rise <= EXP_BAND)
                exp_t = (now_ns() - t_vent) / 1e9;
            if (effort || t >= period) {
                double cyc = t;
                printf("new breath (%s)\n", effort ? "triggered" : "timed");
                printf("  inspiration time : %.2f s\n", insp_t);
                if (exp_t >= 0) {
                    printf("  expiration time  : %.2f s\n", exp_t);
                    printf("  I:E ratio        : 1:%.2f\n", exp_t / insp_t);
                } else {
                    printf("  expiration time  : not back to baseline\n");
                }
                printf("  breath rate      : %.1f /min\n", 60.0 / cyc);
                printf("  peak pressure    : %.2f hPa\n", top);
                if (compliance > 0)
                    printf("  tidal volume     : %.0f mL (estimated)\n",
                           compliance * top);
                else
                    printf("  tidal volume     : n/a (give --compliance mL/hPa)\n");
                if (rise >= VENT_MAX) {
                    fprintf(stderr, "STOP: pressure still high, valve not venting\n");
                    break;
                }
                insp = 1;
                
                breath++;
                sum_duty = top = 0;
                n = 0;
                start = now_ns();
                valve_set(0);
            }
        }
    }

    atomic_store(&duty_pm, 0);
    atomic_store(&running, 0);
    pthread_join(th, NULL);
    pin_write(PUMP_PIN, 0);
    valve_set(1);
    printf("pump OFF, valve open.\n");
    return 0;
}