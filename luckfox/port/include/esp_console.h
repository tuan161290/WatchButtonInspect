/* esp_console's REPL on the Lume (luckfox/port/esp_console_lume.c): commands are read from stdin
 * when it is a terminal (ehmi run by hand over SSH), else from the FIFO /run/ehmi.cmd, which
 * 'ehmi-cmd <command>' writes. Output goes to stdout (the log). */
#pragma once

#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef int (*esp_console_cmd_func_t)(int argc, char **argv);

typedef struct {
    const char *command;
    const char *help;
    const char *hint;
    esp_console_cmd_func_t func;
    void *argtable;
} esp_console_cmd_t;

typedef struct esp_console_repl_s esp_console_repl_t;

typedef struct {
    uint32_t max_history_len;
    const char *history_save_path;
    uint32_t task_stack_size;
    uint32_t task_priority;
    int task_core_id;
    const char *prompt;
    size_t max_cmdline_length;
} esp_console_repl_config_t;

typedef struct {
    int unused;
} esp_console_dev_usb_serial_jtag_config_t;

#define ESP_CONSOLE_REPL_CONFIG_DEFAULT()                                                                \
    {                                                                                                    \
        .max_history_len = 32, .history_save_path = NULL, .task_stack_size = 4096, .task_priority = 2,   \
        .task_core_id = 0, .prompt = NULL, .max_cmdline_length = 0,                                       \
    }
#define ESP_CONSOLE_DEV_USB_SERIAL_JTAG_CONFIG_DEFAULT() {0}

esp_err_t esp_console_new_repl_usb_serial_jtag(const esp_console_dev_usb_serial_jtag_config_t *dev,
                                               const esp_console_repl_config_t *cfg, esp_console_repl_t **out);
esp_err_t esp_console_register_help_command(void);
esp_err_t esp_console_cmd_register(const esp_console_cmd_t *cmd);
esp_err_t esp_console_start_repl(esp_console_repl_t *repl);
/** Run one command line; *ret is the command's return value. */
esp_err_t esp_console_run(const char *cmdline, int *ret);

#ifdef __cplusplus
}
#endif
