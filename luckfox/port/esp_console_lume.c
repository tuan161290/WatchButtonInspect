/*
 * The console of the boards (esp_console REPL, components/app_core/app_console.c) on the Lume.
 *
 * Input: stdin when it is a terminal (ehmi started by hand over SSH), else the FIFO
 * /run/ehmi.cmd, one command per line (luckfox/rootfs/ehmi-cmd writes it). Output: stdout, which
 * the init script sends to /var/log/ehmi.log together with the log, as on the boards' console.
 */

#define _GNU_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>
#include "esp_console.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "lume_port.h"

static const char *TAG = "console";

#define MAX_CMDS 64
#define MAX_ARGS 16
#define FIFO_PATH "/run/ehmi.cmd"

struct esp_console_repl_s {
    char prompt[32];
    size_t max_line;
    uint32_t stack;
    int core;
};

static esp_console_cmd_t s_cmds[MAX_CMDS];
static int s_n_cmds;

esp_err_t esp_console_cmd_register(const esp_console_cmd_t *cmd)
{
    if (cmd == NULL || cmd->command == NULL || cmd->func == NULL || strchr(cmd->command, ' ')) {
        return ESP_ERR_INVALID_ARG;
    }
    if (s_n_cmds == MAX_CMDS) {
        return ESP_ERR_NO_MEM;
    }
    s_cmds[s_n_cmds++] = *cmd;
    return ESP_OK;
}

static int cmd_help(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    for (int i = 0; i < s_n_cmds; i++) {
        printf("%s %s\n  %s\n\n", s_cmds[i].command, s_cmds[i].hint ? s_cmds[i].hint : "",
               s_cmds[i].help ? s_cmds[i].help : "");
    }
    return 0;
}

esp_err_t esp_console_register_help_command(void)
{
    const esp_console_cmd_t help = {.command = "help", .help = "Print the list of commands", .func = cmd_help};
    return esp_console_cmd_register(&help);
}

/* Split like esp_console: spaces separate, "..." and '...' group, backslash escapes. */
static int split(char *line, char **argv, int max)
{
    int argc = 0;
    char *src = line, *dst = line;
    while (*src && argc < max) {
        while (*src == ' ' || *src == '\t') {
            src++;
        }
        if (*src == 0) {
            break;
        }
        argv[argc++] = dst;
        char quote = 0;
        while (*src && (quote || (*src != ' ' && *src != '\t'))) {
            if (*src == '\\' && src[1]) {
                *dst++ = src[1];
                src += 2;
            } else if (quote && *src == quote) {
                quote = 0;
                src++;
            } else if (!quote && (*src == '"' || *src == '\'')) {
                quote = *src++;
            } else {
                *dst++ = *src++;
            }
        }
        if (*src) {
            src++;
        }
        *dst++ = 0;
    }
    return argc;
}

esp_err_t esp_console_run(const char *cmdline, int *ret)
{
    char buf[512];
    snprintf(buf, sizeof(buf), "%s", cmdline);
    char *argv[MAX_ARGS];
    const int argc = split(buf, argv, MAX_ARGS);
    if (argc == 0) {
        return ESP_ERR_INVALID_ARG;
    }
    for (int i = 0; i < s_n_cmds; i++) {
        if (strcmp(argv[0], s_cmds[i].command) == 0) {
            *ret = s_cmds[i].func(argc, argv);
            return ESP_OK;
        }
    }
    return ESP_ERR_NOT_FOUND;
}

static void run_line(char *line)
{
    line[strcspn(line, "\r\n")] = 0;
    int ret = 0;
    esp_err_t err = esp_console_run(line, &ret);
    if (err == ESP_ERR_NOT_FOUND) {
        printf("Unrecognized command\n");
    } else if (err == ESP_OK && ret != 0) {
        printf("Command returned non-zero error code: 0x%x (%s)\n", ret, esp_err_to_name(ret));
    }
    fflush(stdout);
}

static void repl_task(void *arg)
{
    esp_console_repl_t *repl = arg;
    char *line = malloc(repl->max_line + 2);
    if (line == NULL) {
        vTaskDelete(NULL);
    }
    if (isatty(STDIN_FILENO)) {
        for (;;) {
            printf("%s ", repl->prompt);
            fflush(stdout);
            if (fgets(line, (int)repl->max_line + 1, stdin) == NULL) {
                ESP_LOGW(TAG, "stdin closed: console ends");
                break;
            }
            run_line(line);
        }
    } else {
        unlink(FIFO_PATH);
        if (mkfifo(FIFO_PATH, 0600) != 0) {
            ESP_LOGE(TAG, "%s: %s: no console", FIFO_PATH, strerror(errno));
        } else {
            ESP_LOGI(TAG, "commands: write a line to %s (ehmi-cmd <command>)", FIFO_PATH);
            for (;;) {
                FILE *f = fopen(FIFO_PATH, "r"); /* blocks until a writer opens it */
                if (f == NULL) {
                    vTaskDelay(pdMS_TO_TICKS(1000));
                    continue;
                }
                while (fgets(line, (int)repl->max_line + 1, f) != NULL) {
                    static const char secret[] = "vnc password"; /* not into the log */
                    printf("%s %s", repl->prompt, strncmp(line, secret, sizeof(secret) - 1) ? line : "vnc password ...\n");
                    run_line(line);
                }
                fclose(f);
            }
        }
    }
    free(line);
    vTaskDelete(NULL);
}

esp_err_t esp_console_new_repl_usb_serial_jtag(const esp_console_dev_usb_serial_jtag_config_t *dev,
                                               const esp_console_repl_config_t *cfg, esp_console_repl_t **out)
{
    (void)dev;
    esp_console_repl_t *r = calloc(1, sizeof(*r));
    if (r == NULL) {
        return ESP_ERR_NO_MEM;
    }
    snprintf(r->prompt, sizeof(r->prompt), "%s", cfg->prompt ? cfg->prompt : ">");
    r->max_line = cfg->max_cmdline_length ? cfg->max_cmdline_length : 256;
    r->stack = cfg->task_stack_size;
    r->core = cfg->task_core_id;
    *out = r;
    return ESP_OK;
}

esp_err_t esp_console_start_repl(esp_console_repl_t *repl)
{
    return xTaskCreatePinnedToCore(repl_task, "console", repl->stack, repl, 2, NULL, repl->core) == pdPASS
               ? ESP_OK
               : ESP_FAIL;
}
