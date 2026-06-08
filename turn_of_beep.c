#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <ctype.h>
#include <unistd.h>
#include <fcntl.h>
#include <errno.h>
#include <termios.h>
#include <time.h>
#include <sys/ioctl.h>

#define DEFAULT_PORT "/dev/ttyUSB0"

static const int BAUD_RATES[] = {115200, 38400, 9600, 57600, 19200, 230400, 500000};
static const int N_BAUD = (int)(sizeof(BAUD_RATES) / sizeof(BAUD_RATES[0]));

static double now_sec(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec + (double)ts.tv_nsec / 1e9;
}

static void sleep_sec(double s) {
    if (s <= 0) return;
    struct timespec ts;
    ts.tv_sec = (time_t)s;
    ts.tv_nsec = (long)((s - (double)ts.tv_sec) * 1e9);
    nanosleep(&ts, NULL);
}

static int bytes_available(int fd) {
    int n = 0;
    if (ioctl(fd, FIONREAD, &n) < 0) return 0;
    return n;
}

static speed_t baud_to_speed(int baud) {
    switch (baud) {
        case 9600:   return B9600;
        case 19200:  return B19200;
        case 38400:  return B38400;
        case 57600:  return B57600;
        case 115200: return B115200;
        case 230400: return B230400;
        case 500000: return B500000;
        default:     return B0;
    }
}

static int open_serial(const char *port, int baud) {
    int fd = open(port, O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd < 0) return -1;
    struct termios tio;
    if (tcgetattr(fd, &tio) != 0) { close(fd); return -1; }
    cfmakeraw(&tio);
    speed_t spd = baud_to_speed(baud);
    if (spd == B0) { close(fd); errno = EINVAL; return -1; }
    cfsetispeed(&tio, spd);
    cfsetospeed(&tio, spd);
    tio.c_cflag |= (CLOCAL | CREAD);
    tio.c_cflag &= ~CRTSCTS;
    tio.c_cc[VMIN] = 0;
    tio.c_cc[VTIME] = 0;
    if (tcsetattr(fd, TCSANOW, &tio) != 0) { close(fd); return -1; }
    return fd;
}

static size_t drain(int fd, double seconds) {
    double end = now_sec() + seconds;
    size_t total = 0;
    unsigned char buf[512];
    while (now_sec() < end) {
        int n = bytes_available(fd);
        if (n > 0) {
            int toread = n > (int)sizeof(buf) ? (int)sizeof(buf) : n;
            ssize_t r = read(fd, buf, (size_t)toread);
            if (r > 0) total += (size_t)r;
        } else {
            sleep_sec(0.05);
        }
    }
    return total;
}

static void to_upper(char *s) {
    for (; *s; s++) *s = (char)toupper((unsigned char)*s);
}

static void send_cmd(int fd, const char *cmd, double wait,
                     char *text, size_t text_cap,
                     unsigned char *raw, size_t raw_cap, size_t *raw_len) {
    drain(fd, 0.2);

    char wbuf[256];
    int wl = snprintf(wbuf, sizeof(wbuf), "%s\r", cmd);
    if (wl > 0) {
        ssize_t off = 0;
        while (off < wl) {
            ssize_t w = write(fd, wbuf + off, (size_t)(wl - off));
            if (w <= 0) break;
            off += w;
        }
    }
    tcdrain(fd);

    unsigned char resp[8192];
    size_t rlen = 0;
    unsigned char buf[512];
    double deadline = now_sec() + wait + 2.0;
    while (now_sec() < deadline) {
        int n = bytes_available(fd);
        if (n > 0) {
            int toread = n > (int)sizeof(buf) ? (int)sizeof(buf) : n;
            ssize_t r = read(fd, buf, (size_t)toread);
            if (r > 0) {
                size_t cpy = (size_t)r;
                if (rlen + cpy > sizeof(resp)) cpy = sizeof(resp) - rlen;
                memcpy(resp + rlen, buf, cpy);
                rlen += cpy;
                if (memchr(resp, '>', rlen)) {
                    sleep_sec(0.1);
                    int n2 = bytes_available(fd);
                    if (n2 > 0) {
                        int t2 = n2 > (int)sizeof(buf) ? (int)sizeof(buf) : n2;
                        ssize_t r2 = read(fd, buf, (size_t)t2);
                        if (r2 > 0) {
                            size_t c2 = (size_t)r2;
                            if (rlen + c2 > sizeof(resp)) c2 = sizeof(resp) - rlen;
                            memcpy(resp + rlen, buf, c2);
                            rlen += c2;
                        }
                    }
                    break;
                }
            }
        } else {
            sleep_sec(0.05);
        }
    }

    if (raw && raw_len) {
        size_t cpy = rlen < raw_cap ? rlen : raw_cap;
        memcpy(raw, resp, cpy);
        *raw_len = cpy;
    }

    char work[8192];
    size_t wn = rlen < sizeof(work) - 1 ? rlen : sizeof(work) - 1;
    for (size_t i = 0; i < wn; i++) {
        char c = (char)resp[i];
        work[i] = (c == '\r') ? '\n' : c;
    }
    work[wn] = '\0';

    char cmd_up[256];
    snprintf(cmd_up, sizeof(cmd_up), "%s", cmd);
    to_upper(cmd_up);

    if (text_cap) text[0] = '\0';
    size_t tlen = 0;
    int first = 1;
    char *save = NULL;
    for (char *line = strtok_r(work, "\n", &save); line; line = strtok_r(NULL, "\n", &save)) {
        char *s = line;
        while (*s && isspace((unsigned char)*s)) s++;
        char *e = s + strlen(s);
        while (e > s && isspace((unsigned char)*(e - 1))) e--;
        *e = '\0';
        if (*s == '\0') continue;
        if (strcmp(s, ">") == 0) continue;
        char line_up[512];
        snprintf(line_up, sizeof(line_up), "%s", s);
        to_upper(line_up);
        if (strcmp(line_up, cmd_up) == 0) continue;
        if (!first && tlen + 3 < text_cap) {
            memcpy(text + tlen, " | ", 3);
            tlen += 3;
        }
        size_t sl = strlen(s);
        if (tlen + sl < text_cap) {
            memcpy(text + tlen, s, sl);
            tlen += sl;
            text[tlen] = '\0';
        }
        first = 0;
    }
}

static int is_clean_ascii(const unsigned char *data, size_t len) {
    if (len == 0) return 0;
    size_t printable = 0;
    for (size_t i = 0; i < len; i++) {
        unsigned char b = data[i];
        if ((b >= 32 && b < 127) || b == 10 || b == 13) printable++;
    }
    return ((double)printable / (double)len) > 0.85;
}

static void print_repr(const unsigned char *data, size_t len, size_t maxn) {
    size_t n = len < maxn ? len : maxn;
    printf("b'");
    for (size_t i = 0; i < n; i++) {
        unsigned char c = data[i];
        if (c == '\r') printf("\\r");
        else if (c == '\n') printf("\\n");
        else if (c == '\t') printf("\\t");
        else if (c == '\\') printf("\\\\");
        else if (c == '\'') printf("\\'");
        else if (c >= 32 && c < 127) putchar((int)c);
        else printf("\\x%02x", c);
    }
    printf("'");
}

static int find_baud(const char *port) {
    printf("Probing %s for correct baud rate...\n", port);
    for (int i = 0; i < N_BAUD; i++) {
        int baud = BAUD_RATES[i];
        printf("  %7d... ", baud);
        fflush(stdout);
        int fd = open_serial(port, baud);
        if (fd < 0) {
            printf("error: %s\n", strerror(errno));
            return -1;
        }
        sleep_sec(0.5);
        if (write(fd, "\r\r", 2)) {}
        tcdrain(fd);
        sleep_sec(0.3);
        drain(fd, 0.3);

        char text[8192];
        unsigned char raw[8192];
        size_t raw_len = 0;
        send_cmd(fd, "ATZ", 2.5, text, sizeof(text), raw, sizeof(raw), &raw_len);
        close(fd);

        char text_up[8192];
        snprintf(text_up, sizeof(text_up), "%s", text);
        to_upper(text_up);

        if (is_clean_ascii(raw, raw_len) &&
            (strstr(text_up, "ELM") || strstr(text_up, "OK") || strlen(text) > 3)) {
            printf("OK  ->  '%s'\n", text);
            return baud;
        }
        printf("no  (raw=");
        print_repr(raw, raw_len, 30);
        printf(")\n");
    }
    return -1;
}

static void init_adapter(int fd) {
    struct { const char *cmd; const char *label; double w; } cmds[] = {
        {"ATZ",     "Reset",                  2.5},
        {"ATE0",    "Echo off",               0.5},
        {"ATL0",    "Linefeeds off",          0.3},
        {"ATH1",    "Headers on",             0.3},
        {"ATSP6",   "Protocol CAN 11/500",    0.5},
        {"ATCAF1",  "Auto formatting on",     0.3},
        {"ATSH 7C0","Target combo meter ECU", 0.3},
    };
    int n = (int)(sizeof(cmds) / sizeof(cmds[0]));
    for (int i = 0; i < n; i++) {
        char text[8192];
        send_cmd(fd, cmds[i].cmd, cmds[i].w, text, sizeof(text), NULL, 0, NULL);
        printf("  %-12s  [%s]  ->  %s\n", cmds[i].cmd, cmds[i].label, text);
    }
}

static int is_hex2(const char *t) {
    if (strlen(t) != 2) return 0;
    for (int i = 0; i < 2; i++)
        if (!isxdigit((unsigned char)t[i])) return 0;
    return 1;
}

static int parse_state(const char *response, char *out, size_t outcap) {
    char work[8192];
    snprintf(work, sizeof(work), "%s", response);
    for (char *p = work; *p; p++) if (*p == '|') *p = ' ';

    char *tokens[1024];
    int ntok = 0;
    char *save = NULL;
    for (char *t = strtok_r(work, " \t\n", &save); t && ntok < 1024;
         t = strtok_r(NULL, " \t\n", &save)) {
        tokens[ntok++] = t;
    }

    for (int i = 0; i < ntok - 2; i++) {
        if (strcasecmp(tokens[i], "61") == 0 && strcasecmp(tokens[i + 1], "AC") == 0) {
            snprintf(out, outcap, "%s", tokens[i + 2]);
            to_upper(out);
            return 1;
        }
    }

    int last = -1;
    for (int i = 0; i < ntok; i++)
        if (is_hex2(tokens[i])) last = i;
    if (last >= 0) {
        snprintf(out, outcap, "%s", tokens[last]);
        to_upper(out);
        return 1;
    }
    return 0;
}

static const char *describe_state(const char *state, int have) {
    static char buf[64];
    if (have && strcmp(state, "00") == 0) return "CONTINUOUS BEEP (factory default)";
    if (have && strcmp(state, "40") == 0) return "SINGLE BEEP";
    snprintf(buf, sizeof(buf), "unknown (%s)", have ? state : "None");
    return buf;
}

int main(int argc, char **argv) {
    const char *port = DEFAULT_PORT;
    int baud = 0;
    int restore = 0, query = 0;

    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--port") == 0 && i + 1 < argc) port = argv[++i];
        else if (strncmp(argv[i], "--port=", 7) == 0) port = argv[i] + 7;
        else if (strcmp(argv[i], "--baud") == 0 && i + 1 < argc) baud = atoi(argv[++i]);
        else if (strncmp(argv[i], "--baud=", 7) == 0) baud = atoi(argv[i] + 7);
        else if (strcmp(argv[i], "--restore") == 0) restore = 1;
        else if (strcmp(argv[i], "--query") == 0) query = 1;
        else { fprintf(stderr, "Unknown argument: %s\n", argv[i]); return 1; }
    }

    if (access(port, F_OK) != 0) {
        printf("ERROR: %s not found.\n", port);
        return 1;
    }

    if (baud == 0) baud = find_baud(port);
    if (baud <= 0) {
        printf("\nERROR: Could not get clean response at any baud rate.\n");
        printf("The vLinker FS is designed for Ford/Mazda, not Toyota.\n");
        printf("Recommend a generic ELM327 or vLinker MC+/MS for this task.\n");
        return 1;
    }

    printf("\nConnecting at %d baud...\n", baud);
    int fd = open_serial(port, baud);
    if (fd < 0) {
        printf("ERROR: could not open %s: %s\n", port, strerror(errno));
        return 1;
    }

    sleep_sec(0.5);
    if (write(fd, "\r\r", 2)) {}
    tcdrain(fd);
    sleep_sec(0.3);
    drain(fd, 0.5);

    printf("\nInitializing adapter:\n");
    init_adapter(fd);

    printf("\nQuerying current reverse beep state (21 AC)...\n");
    char text[8192];
    send_cmd(fd, "21 AC", 1.0, text, sizeof(text), NULL, 0, NULL);
    printf("  Response: %s\n", text);

    char state[64];
    int have_state = parse_state(text, state, sizeof(state));
    printf("  Current state: %s\n", describe_state(state, have_state));

    if (query) { close(fd); return 0; }

    const char *target_cmd, *target_state, *action;
    if (restore) {
        target_cmd = "3B AC 00"; target_state = "00"; action = "Restoring continuous beep";
    } else {
        target_cmd = "3B AC 40"; target_state = "40"; action = "Setting single-beep mode";
    }

    if (have_state && strcmp(state, target_state) == 0) {
        printf("\nAlready in target state. Nothing to do.\n");
        close(fd);
        return 0;
    }

    printf("\n%s (%s)...\n", action, target_cmd);
    send_cmd(fd, target_cmd, 1.5, text, sizeof(text), NULL, 0, NULL);
    printf("  Response: %s\n", text);

    printf("\nVerifying...\n");
    send_cmd(fd, "21 AC", 1.0, text, sizeof(text), NULL, 0, NULL);
    char newstate[64];
    int have_new = parse_state(text, newstate, sizeof(newstate));
    printf("  Response: %s\n", text);
    printf("  New state: %s\n", describe_state(newstate, have_new));

    if (have_new && strcmp(newstate, target_state) == 0)
        printf("\nSUCCESS. Shift into reverse to test.\n");
    else
        printf("\nWrite did not take.\n");

    close(fd);
    return 0;
}